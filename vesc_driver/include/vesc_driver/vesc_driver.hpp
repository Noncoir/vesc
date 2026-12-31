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

#ifndef VESC_DRIVER__VESC_DRIVER_HPP_
#define VESC_DRIVER__VESC_DRIVER_HPP_

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <vesc_msgs/msg/vesc_state.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>
#include <vesc_msgs/msg/vesc_imu.hpp>
#include <vesc_msgs/msg/vesc_imu_stamped.hpp>
#include <chrono>
#include <experimental/optional>
#include <memory>
#include <mutex>
#include <string>

#include "vesc_driver/vesc_interface.hpp"
#include "vesc_driver/vesc_packet.hpp"

namespace vesc_driver
{

using std_msgs::msg::Float64;
using vesc_msgs::msg::VescState;
using vesc_msgs::msg::VescStateStamped;
using vesc_msgs::msg::VescImuStamped;
using sensor_msgs::msg::Imu;

class VescDriver
  : public rclcpp::Node
{
public:
  /**
   * Connects to the VESC.
   *
   * @throw SerialException when the port cannot be opened. While the node spins, its timer throws
   * std::runtime_error when the port is lost.
   */
  explicit VescDriver(const rclcpp::NodeOptions & options);

  /** Stops the motor if a motor command is still active. */
  ~VescDriver() override;

private:
  void vescPacketCallback(const std::shared_ptr<VescPacket const> & packet);
  void vescErrorCallback(const std::string & error);

  // limits on VESC commands
  struct CommandLimit
  {
    CommandLimit(
      rclcpp::Node * node_ptr,
      const std::string & str,
      const std::experimental::optional<double> & min_lower = std::experimental::optional<double>(),
      const std::experimental::optional<double> & max_upper =
      std::experimental::optional<double>());
    double clip(double value);
    rclcpp::Node * node_ptr;
    rclcpp::Logger logger;
    std::string name;
    std::experimental::optional<double> lower;
    std::experimental::optional<double> upper;
  };

  CommandLimit duty_cycle_limit_;
  CommandLimit current_limit_;
  CommandLimit brake_limit_;
  CommandLimit speed_limit_;
  CommandLimit position_limit_;
  CommandLimit servo_limit_;

  /** Returns false, and logs an error, for NaN and infinity. Clipping lets NaN through. */
  bool isFinite(const char * name, double value);

  // ROS services
  rclcpp::Publisher<VescStateStamped>::SharedPtr state_pub_;
  rclcpp::Publisher<VescImuStamped>::SharedPtr imu_pub_;
  rclcpp::Publisher<Imu>::SharedPtr imu_std_pub_;
  std::string imu_frame_;

  rclcpp::Publisher<Float64>::SharedPtr servo_sensor_pub_;
  rclcpp::SubscriptionBase::SharedPtr duty_cycle_sub_;
  rclcpp::SubscriptionBase::SharedPtr current_sub_;
  rclcpp::SubscriptionBase::SharedPtr brake_sub_;
  rclcpp::SubscriptionBase::SharedPtr speed_sub_;
  rclcpp::SubscriptionBase::SharedPtr position_sub_;
  rclcpp::SubscriptionBase::SharedPtr servo_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // diagnostics
  diagnostic_updater::Updater updater_{this};
  std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
  std::mutex telemetry_mutex_;          ///< for the next two, which the reading thread writes
  std::shared_ptr<VescPacketValues const> last_values_;
  std::chrono::steady_clock::time_point last_values_time_;
  int fault_{0};                        ///< fault code in the last telemetry
  int last_fault_{0};                   ///< last fault code other than 0
  std::chrono::steady_clock::time_point last_fault_time_;
  void checkFault();
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & status);

  // driver modes (possible states)
  typedef enum
  {
    MODE_INITIALIZING,
    MODE_OPERATING
  }
  driver_mode_t;

  // other variables
  driver_mode_t driver_mode_;           ///< driver state machine mode (state)
  int fw_version_major_;                ///< firmware major version reported by vesc
  int fw_version_minor_;                ///< firmware minor version reported by vesc

  // stop when the motor commands stop
  double command_timeout_;              ///< in s, 0 is off
  bool motor_active_{false};            ///< a motor command was sent, and no stop after it
  /** Unlike the node's clock, it does not jump or follow simulation time. */
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Time last_motor_command_{0, 0, RCL_STEADY_TIME};
  void motorCommanded();
  /** Brakes with the speed controller. Below its minimum speed the VESC releases the motor. */
  void stopMotor();

  // ROS callbacks
  void brakeCallback(const Float64::SharedPtr brake);
  void currentCallback(const Float64::SharedPtr current);
  void dutyCycleCallback(const Float64::SharedPtr duty_cycle);
  void positionCallback(const Float64::SharedPtr position);
  void servoCallback(const Float64::SharedPtr servo);
  void speedCallback(const Float64::SharedPtr speed);
  void timerCallback();

  // Interface to the VESC. The last member: its thread calls vescPacketCallback, so it must end
  // before the publishers are destroyed.
  VescInterface vesc_;
};

}  // namespace vesc_driver

#endif  // VESC_DRIVER__VESC_DRIVER_HPP_
