// Copyright 2020 F1TENTH Foundation
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//   * Neither the name of the {copyright_holder} nor the names of its
//     contributors may be used to endorse or promote products derived from
//     this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// -*- mode:c++; fill-column: 100; -*-

#include "vesc_driver/vesc_interface.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "vesc_driver/vesc_packet_factory.hpp"

namespace vesc_driver
{

namespace
{

/**
 * Raw 115200 8N1 serial port with hardware flow control.
 *
 * One thread may read while others write. Close the port only after the reading thread ended.
 */
class SerialPort
{
public:
  SerialPort() = default;
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;
  ~SerialPort() {close();}

  void open(const std::string & port)
  {
    const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(), "open");
    }
    // One program at a time: a second one would take some of the answers. flock() also stops
    // root, which can open a port in exclusive mode.
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0 || ::ioctl(fd, TIOCEXCL) != 0) {
      const int error = errno == EWOULDBLOCK ? EBUSY : errno;
      ::close(fd);
      throw std::system_error(error, std::generic_category(), "lock");
    }
    termios options{};
    bool configured = ::tcgetattr(fd, &options) == 0;
    if (configured) {
      ::cfmakeraw(&options);
      options.c_cflag &= ~(CSTOPB | PARENB);
      options.c_cflag |= CLOCAL | CREAD | CRTSCTS;
      options.c_cc[VMIN] = 0;
      options.c_cc[VTIME] = 0;
      configured = ::cfsetspeed(&options, B115200) == 0 &&
        ::tcsetattr(fd, TCSANOW, &options) == 0 && ::tcflush(fd, TCIOFLUSH) == 0;
    }
    if (!configured) {
      const int error = errno;
      ::close(fd);
      throw std::system_error(error, std::generic_category(), "configure");
    }
    std::lock_guard<std::mutex> lock(write_mutex_);
    fd_ = fd;
    connected_ = true;
  }

  void close()
  {
    std::lock_guard<std::mutex> lock(write_mutex_);
    connected_ = false;
    if (fd_ >= 0) {
      ::ioctl(fd_, TIOCNXCL);  // The mode stays while another program holds the port open.
      ::close(fd_);
      fd_ = -1;
    }
  }

  /// False when closed, and after the device disappeared.
  bool isConnected() const {return connected_;}

  /**
   * Waits up to 100 ms for data. Returns the number of bytes read, 0 on timeout.
   *
   * @throw std::system_error when the device failed; the port is then no longer connected.
   */
  size_t read(std::vector<uint8_t> & buffer)
  {
    if (!waitFor(POLLIN)) {
      return 0;
    }
    const ssize_t count = ::read(fd_, buffer.data(), buffer.size());
    if (count > 0) {
      return static_cast<size_t>(count);
    }
    if (count < 0 && (errno == EAGAIN || errno == EINTR)) {
      return 0;
    }
    // A readable port without data means that the device hung up.
    fail(count < 0 ? errno : EIO, "read");
  }

  /**
   * Writes all the data.
   *
   * @throw std::system_error when the device failed or took no data for 100 ms.
   */
  void write(const std::vector<uint8_t> & data)
  {
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (!connected_) {
      throw std::system_error(ENOTCONN, std::generic_category(), "write");
    }
    size_t written = 0;
    while (written < data.size()) {
      if (!waitFor(POLLOUT)) {
        throw std::system_error(ETIMEDOUT, std::generic_category(), "write");
      }
      const ssize_t count = ::write(fd_, data.data() + written, data.size() - written);
      if (count >= 0) {
        written += static_cast<size_t>(count);
      } else if (errno != EAGAIN && errno != EINTR) {
        fail(errno, "write");
      }
    }
  }

private:
  static constexpr int TIMEOUT_MS = 100;

  bool waitFor(int16_t events)
  {
    pollfd descriptor{fd_, events, 0};
    const int ready = ::poll(&descriptor, 1, TIMEOUT_MS);
    if (ready < 0 && errno != EINTR) {
      fail(errno, "poll");
    }
    return ready > 0;
  }

  [[noreturn]] void fail(int error, const char * operation)
  {
    connected_ = false;
    throw std::system_error(error, std::generic_category(), operation);
  }

  int fd_{-1};
  std::atomic<bool> connected_{false};
  std::mutex write_mutex_;
};

}  // namespace

class VescInterface::Impl
{
public:
  void packet_creation_thread();

  std::atomic<bool> packet_thread_run_{false};
  std::unique_ptr<std::thread> packet_thread_;
  PacketHandlerFunction packet_handler_;
  ErrorHandlerFunction error_handler_;
  SerialPort port_;

private:
  std::vector<uint8_t> buffer_;
};

void VescInterface::Impl::packet_creation_thread()
{
  std::vector<uint8_t> temp_buffer(2048, 0);
  while (packet_thread_run_) {
    size_t bytes_read = 0;
    try {
      bytes_read = port_.read(temp_buffer);
    } catch (const std::system_error & e) {
      error_handler_(std::string("Lost the serial port: ") + e.what());
      return;
    }
    buffer_.reserve(buffer_.size() + temp_buffer.size());
    buffer_.insert(buffer_.end(), temp_buffer.begin(), temp_buffer.begin() + bytes_read);
    int bytes_needed = VescFrame::VESC_MIN_FRAME_SIZE;
    if (!buffer_.empty()) {
      // search buffer for valid packet(s)
      auto iter = buffer_.begin();
      auto iter_begin = buffer_.begin();
      while (iter != buffer_.end()) {
        // check if valid start-of-frame character
        if (VescFrame::VESC_SOF_VAL_SMALL_FRAME == *iter ||
          VescFrame::VESC_SOF_VAL_LARGE_FRAME == *iter)
        {
          // good start, now attempt to create packet
          std::string error;
          VescPacketConstPtr packet =
            VescPacketFactory::createPacket(iter, buffer_.end(), &bytes_needed, &error);
          if (packet) {
            // good packet, check if we skipped any data
            if (std::distance(iter_begin, iter) > 0) {
              std::ostringstream ss;
              ss << "Out-of-sync with VESC, unknown data leading valid frame. Discarding " <<
                std::distance(iter_begin, iter) << " bytes.";
              error_handler_(ss.str());
            }
            // call packet handler
            packet_handler_(packet);
            // update state
            iter = iter + packet->frame().size();
            iter_begin = iter;
            // continue to look for another frame in buffer
            continue;
          } else if (bytes_needed > 0) {
            // need more data, break out of while loop
            break;  // for (iter_sof...
          } else {
            // else, this was not a packet, move on to next byte
            error_handler_(error);
          }
        }

        iter++;
      }

      // if iter is at the end of the buffer, more bytes are needed
      if (iter == buffer_.end()) {
        bytes_needed = VescFrame::VESC_MIN_FRAME_SIZE;
      }

      // erase "used" buffer
      if (std::distance(iter_begin, iter) > 0) {
        std::ostringstream ss;
        ss << "Out-of-sync with VESC, discarding " << std::distance(iter_begin, iter) << " bytes.";
        error_handler_(ss.str());
      }
      buffer_.erase(buffer_.begin(), iter);
    }
    // Only attempt to read every 5 ms
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

VescInterface::VescInterface(
  const std::string & port,
  const PacketHandlerFunction & packet_handler,
  const ErrorHandlerFunction & error_handler)
: impl_(new Impl())
{
  setPacketHandler(packet_handler);
  setErrorHandler(error_handler);
  // attempt to conect if the port is specified
  if (!port.empty()) {
    connect(port);
  }
}

VescInterface::~VescInterface()
{
  disconnect();
}

void VescInterface::setPacketHandler(const PacketHandlerFunction & handler)
{
  // todo - definately need mutex
  impl_->packet_handler_ = handler;
}

void VescInterface::setErrorHandler(const ErrorHandlerFunction & handler)
{
  // todo - definately need mutex
  impl_->error_handler_ = handler;
}

void VescInterface::connect(const std::string & port)
{
  // todo - mutex?

  if (isConnected()) {
    throw SerialException("Already connected to serial port.");
  }

  // connect to serial port
  try {
    impl_->port_.open(port);
  } catch (const std::exception & e) {
    std::stringstream ss;
    ss << "Failed to open the serial port " << port << " to the VESC. " << e.what();
    throw SerialException(ss.str().c_str());
  }

  // start up a monitoring thread
  impl_->packet_thread_run_ = true;
  impl_->packet_thread_ = std::unique_ptr<std::thread>(
    new std::thread(
      &VescInterface::Impl::packet_creation_thread, impl_.get()));
}

void VescInterface::disconnect()
{
  // todo - mutex?

  // The thread also needs a join when the device disappeared.
  if (impl_->packet_thread_) {
    impl_->packet_thread_run_ = false;
    impl_->packet_thread_->join();
    impl_->packet_thread_.reset();
  }
  impl_->port_.close();
}

bool VescInterface::isConnected() const
{
  return impl_->port_.isConnected();
}

void VescInterface::send(const VescPacket & packet)
{
  try {
    impl_->port_.write(packet.frame());
  } catch (const std::system_error & e) {
    impl_->error_handler_(std::string("Failed to send to the VESC: ") + e.what());
  }
}

void VescInterface::requestFWVersion()
{
  send(VescPacketRequestFWVersion());
}

void VescInterface::requestState()
{
  send(VescPacketRequestValues());
}

void VescInterface::setDutyCycle(double duty_cycle)
{
  send(VescPacketSetDuty(duty_cycle));
}

void VescInterface::setCurrent(double current)
{
  send(VescPacketSetCurrent(current));
}

void VescInterface::setBrake(double brake)
{
  send(VescPacketSetCurrentBrake(brake));
}

void VescInterface::setSpeed(double speed)
{
  send(VescPacketSetRPM(speed));
}

void VescInterface::setPosition(double position)
{
  send(VescPacketSetPos(position));
}

void VescInterface::setServo(double servo)
{
  send(VescPacketSetServoPos(servo));
}

void VescInterface::requestImuData()
{
  send(VescPacketRequestImu());
}

}  // namespace vesc_driver
