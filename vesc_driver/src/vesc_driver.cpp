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

#include "vesc_driver/vesc_driver.hpp"

#include <vesc_msgs/msg/vesc_state.hpp>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>

#include <cassert>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include "vesc_driver/fault_names.hpp"

namespace vesc_driver
{

using namespace std::chrono_literals;
using std::placeholders::_1;
using std_msgs::msg::Float64;
using vesc_msgs::msg::VescStateStamped;
using sensor_msgs::msg::Imu;

constexpr double STANDARD_GRAVITY = 9.80665;  // m/s^2

VescDriver::VescDriver(const rclcpp::NodeOptions & options)
: rclcpp::Node("vesc_driver", options),
  duty_cycle_limit_(this, "duty_cycle", -1.0, 1.0),
  current_limit_(this, "current"),
  brake_limit_(this, "brake"),
  speed_limit_(this, "speed"),
  position_limit_(this, "position"),
  servo_limit_(this, "servo", 0.0, 1.0),
  driver_mode_(MODE_INITIALIZING),
  fw_version_major_(-1),
  fw_version_minor_(-1),
  vesc_(
    std::string(),
    std::bind(&VescDriver::vescPacketCallback, this, _1),
    std::bind(&VescDriver::vescErrorCallback, this, _1))
{
  command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
  if (!std::isfinite(command_timeout_) || command_timeout_ < 0.0) {
    throw std::invalid_argument("Parameter command_timeout must be 0 (off) or above.");
  }

  // get vesc serial port address
  std::string port = declare_parameter<std::string>("port", "");

  // create vesc state (telemetry) publisher
  state_pub_ = create_publisher<VescStateStamped>("sensors/core", rclcpp::QoS{10});
  imu_pub_ = create_publisher<VescImuStamped>("sensors/imu", rclcpp::QoS{10});
  imu_std_pub_ = create_publisher<Imu>("sensors/imu/raw", rclcpp::QoS{10});
  // frame of the VESC's axes, for both IMU messages
  imu_frame_ = declare_parameter<std::string>("imu_frame", "vesc_imu");

  // since vesc state does not include the servo position, publish the commanded
  // servo position as a "sensor"
  servo_sensor_pub_ = create_publisher<Float64>(
    "sensors/servo_position_command", rclcpp::QoS{10});

  // Connect after creating the publishers: the first packet can arrive at once. Throws a
  // SerialException on failure.
  vesc_.connect(port);

  // subscribe to motor and servo command topics
  duty_cycle_sub_ = create_subscription<Float64>(
    "commands/motor/duty_cycle", rclcpp::QoS{10}, std::bind(
      &VescDriver::dutyCycleCallback, this,
      _1));
  current_sub_ = create_subscription<Float64>(
    "commands/motor/current", rclcpp::QoS{10}, std::bind(&VescDriver::currentCallback, this, _1));
  brake_sub_ = create_subscription<Float64>(
    "commands/motor/brake", rclcpp::QoS{10}, std::bind(&VescDriver::brakeCallback, this, _1));
  speed_sub_ = create_subscription<Float64>(
    "commands/motor/speed", rclcpp::QoS{10}, std::bind(&VescDriver::speedCallback, this, _1));
  position_sub_ = create_subscription<Float64>(
    "commands/motor/position", rclcpp::QoS{10}, std::bind(&VescDriver::positionCallback, this, _1));
  servo_sub_ = create_subscription<Float64>(
    "commands/servo/position", rclcpp::QoS{10}, std::bind(&VescDriver::servoCallback, this, _1));

  updater_.setHardwareID(port);
  updater_.add("VESC", this, &VescDriver::diagnose);

  // create a 50Hz timer, used for state machine & polling VESC telemetry
  timer_ = create_wall_timer(20ms, std::bind(&VescDriver::timerCallback, this));
}

VescDriver::~VescDriver()
{
  if (motor_active_) {
    stopMotor();
  }
}

/* TODO or TO-THINKABOUT LIST
  - what should we do on startup? send brake or zero command?
  - what to do if the vesc interface gives an error?
  - check version number against know compatable?
  - should we wait until we receive telemetry before sending commands?
  - should we track the last motor command
  - what to do if no servo command received recently?
  - what is the motor safe off state (0 current?)
  - what to do if a command parameter is out of range, ignore?
  - try to predict vesc bounds (from vesc config) and command detect bounds errors
*/

void VescDriver::timerCallback()
{
  // VESC interface should not unexpectedly disconnect, but test for it anyway
  if (!vesc_.isConnected()) {
    throw std::runtime_error("Unexpectedly disconnected from the serial port.");
  }

  /*
   * Driver state machine, modes:
   *  INITIALIZING - request and wait for vesc version
   *  OPERATING - receiving commands from subscriber topics
   */
  if (driver_mode_ == MODE_INITIALIZING) {
    // request version number, return packet will update the internal version numbers
    vesc_.requestFWVersion();
    if (std::chrono::steady_clock::now() - start_time_ > 1s) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "The VESC does not answer. Commands are ignored until it does.");
    }
    if (fw_version_major_ >= 0 && fw_version_minor_ >= 0) {
      RCLCPP_INFO(
        get_logger(), "Connected to VESC with firmware version %d.%d",
        fw_version_major_, fw_version_minor_);
      driver_mode_ = MODE_OPERATING;
    }
  } else if (driver_mode_ == MODE_OPERATING) {
    const double age = (steady_clock_.now() - last_motor_command_).seconds();
    if (motor_active_ && command_timeout_ > 0.0 && age > command_timeout_) {
      RCLCPP_WARN(get_logger(), "No motor command for %.2f s, stopping the motor.", age);
      stopMotor();
    }
    // poll for vesc state (telemetry)
    vesc_.requestState();
    // poll for vesc imu
    vesc_.requestImuData();
    checkFault();
  } else {
    // unknown mode, how did that happen?
    assert(false && "unknown driver mode");
  }
}

void VescDriver::motorCommanded()
{
  motor_active_ = true;
  last_motor_command_ = steady_clock_.now();
}

void VescDriver::stopMotor()
{
  motor_active_ = false;
  vesc_.setSpeed(0.0);
}

void VescDriver::vescPacketCallback(const std::shared_ptr<VescPacket const> & packet)
{
  if (packet->name() == "Values") {
    std::shared_ptr<VescPacketValues const> values =
      std::dynamic_pointer_cast<VescPacketValues const>(packet);

    auto state_msg = VescStateStamped();
    state_msg.header.stamp = now();

    state_msg.state.temp_fet = values->temp_fet();
    state_msg.state.temp_motor = values->temp_motor();
    state_msg.state.voltage_input = values->v_in();
    state_msg.state.current_motor = values->avg_motor_current();
    state_msg.state.current_input = values->avg_input_current();
    state_msg.state.avg_id = values->avg_id();
    state_msg.state.avg_iq = values->avg_iq();
    state_msg.state.duty_cycle = values->duty_cycle_now();
    state_msg.state.speed = values->rpm();

    state_msg.state.charge_drawn = values->amp_hours();
    state_msg.state.charge_regen = values->amp_hours_charged();
    state_msg.state.energy_drawn = values->watt_hours();
    state_msg.state.energy_regen = values->watt_hours_charged();
    state_msg.state.displacement = values->tachometer();
    state_msg.state.distance_traveled = values->tachometer_abs();
    state_msg.state.fault_code = values->fault_code();

    state_msg.state.pid_pos_now = values->pid_pos_now();
    state_msg.state.controller_id = values->controller_id();

    state_msg.state.ntc_temp_mos1 = values->temp_mos1();
    state_msg.state.ntc_temp_mos2 = values->temp_mos2();
    state_msg.state.ntc_temp_mos3 = values->temp_mos3();
    state_msg.state.avg_vd = values->avg_vd();
    state_msg.state.avg_vq = values->avg_vq();

    state_pub_->publish(state_msg);

    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    last_values_ = values;
    last_values_time_ = std::chrono::steady_clock::now();
  } else if (packet->name() == "FWVersion") {
    std::shared_ptr<VescPacketFWVersion const> fw_version =
      std::dynamic_pointer_cast<VescPacketFWVersion const>(packet);
    // todo: might need lock here
    fw_version_major_ = fw_version->fwMajor();
    fw_version_minor_ = fw_version->fwMinor();
    RCLCPP_INFO(
      get_logger(),
      "-=%s=- hardware paired %d",
      fw_version->hwname().c_str(),
      fw_version->paired()
    );
  } else if (packet->name() == "ImuData") {
    std::shared_ptr<VescPacketImu const> imuData =
      std::dynamic_pointer_cast<VescPacketImu const>(packet);

    auto imu_msg = VescImuStamped();
    auto std_imu_msg = Imu();
    imu_msg.header.stamp = now();
    imu_msg.header.frame_id = imu_frame_;
    std_imu_msg.header = imu_msg.header;

    imu_msg.imu.ypr.x = imuData->roll();
    imu_msg.imu.ypr.y = imuData->pitch();
    imu_msg.imu.ypr.z = imuData->yaw();

    imu_msg.imu.linear_acceleration.x = imuData->acc_x();
    imu_msg.imu.linear_acceleration.y = imuData->acc_y();
    imu_msg.imu.linear_acceleration.z = imuData->acc_z();

    imu_msg.imu.angular_velocity.x = imuData->gyr_x();
    imu_msg.imu.angular_velocity.y = imuData->gyr_y();
    imu_msg.imu.angular_velocity.z = imuData->gyr_z();

    imu_msg.imu.compass.x = imuData->mag_x();
    imu_msg.imu.compass.y = imuData->mag_y();
    imu_msg.imu.compass.z = imuData->mag_z();

    imu_msg.imu.orientation.w = imuData->q_w();
    imu_msg.imu.orientation.x = imuData->q_x();
    imu_msg.imu.orientation.y = imuData->q_y();
    imu_msg.imu.orientation.z = imuData->q_z();

    // sensor_msgs/Imu is in m/s^2 and rad/s; the VESC reports g and deg/s
    std_imu_msg.linear_acceleration.x = imuData->acc_x() * STANDARD_GRAVITY;
    std_imu_msg.linear_acceleration.y = imuData->acc_y() * STANDARD_GRAVITY;
    std_imu_msg.linear_acceleration.z = imuData->acc_z() * STANDARD_GRAVITY;

    std_imu_msg.angular_velocity.x = imuData->gyr_x() * M_PI / 180.0;
    std_imu_msg.angular_velocity.y = imuData->gyr_y() * M_PI / 180.0;
    std_imu_msg.angular_velocity.z = imuData->gyr_z() * M_PI / 180.0;

    std_imu_msg.orientation.w = imuData->q_w();
    std_imu_msg.orientation.x = imuData->q_x();
    std_imu_msg.orientation.y = imuData->q_y();
    std_imu_msg.orientation.z = imuData->q_z();


    imu_pub_->publish(imu_msg);
    imu_std_pub_->publish(std_imu_msg);
  }
  auto & clk = *this->get_clock();
  RCLCPP_DEBUG_THROTTLE(
    get_logger(),
    clk,
    5000,
    "%s packet received",
    packet->name().c_str()
  );
}

void VescDriver::checkFault()
{
  int fault = 0;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    if (last_values_) {
      fault = last_values_->fault_code();
    }
  }
  const bool changed = fault != fault_;
  if (changed && fault != 0) {
    RCLCPP_ERROR(get_logger(), "VESC fault: %s", faultName(fault).c_str());
  } else if (changed) {
    RCLCPP_INFO(get_logger(), "The VESC fault %s is over.", faultName(fault_).c_str());
  }
  fault_ = fault;
  if (fault != 0) {
    last_fault_ = fault;
    last_fault_time_ = std::chrono::steady_clock::now();
    if (changed) {
      updater_.force_update();
    }
  }
}

void VescDriver::diagnose(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  // Without telemetry for this long, the VESC counts as silent.
  constexpr auto TELEMETRY_TIMEOUT = 500ms;
  // The VESC clears a fault after about 0.5 s. Report it for longer, so that nobody misses it.
  constexpr auto FAULT_HOLD = 3s;

  std::shared_ptr<VescPacketValues const> values;
  std::chrono::steady_clock::time_point values_time;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    values = last_values_;
    values_time = last_values_time_;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!values) {
    status.summary(DiagnosticStatus::ERROR, "No answer from the VESC");
    return;
  }
  if (now - values_time > TELEMETRY_TIMEOUT) {
    status.summary(DiagnosticStatus::ERROR, "The VESC stopped answering");
  } else if (last_fault_ != 0 && now - last_fault_time_ < FAULT_HOLD) {
    status.summary(DiagnosticStatus::ERROR, "Fault: " + faultName(last_fault_));
  } else if (values->kill_switch_active()) {
    status.summary(DiagnosticStatus::WARN, "Kill switch active");
  } else {
    status.summary(DiagnosticStatus::OK, "OK");
  }
  status.add("Last fault", faultName(last_fault_));
  status.add("Controller temperature (deg C)", values->temp_fet());
  status.add("Motor temperature (deg C)", values->temp_motor());
  status.add("Input voltage (V)", values->v_in());
  status.add("Input current (A)", values->avg_input_current());
  status.add("Motor current (A)", values->avg_motor_current());
  status.add("Motor released by the VESC's timeout", values->has_timeout());
  status.add("Firmware", std::to_string(fw_version_major_) + "." + std::to_string(fw_version_minor_));
}

void VescDriver::vescErrorCallback(const std::string & error)
{
  RCLCPP_ERROR(get_logger(), "%s", error.c_str());
}

/**
 * @param duty_cycle Commanded VESC duty cycle. Valid range for this driver is -1 to +1. However,
 *                   note that the VESC may impose a more restrictive bounds on the range depending
 *                   on its configuration, e.g. absolute value is between 0.05 and 0.95.
 */
void VescDriver::dutyCycleCallback(const Float64::SharedPtr duty_cycle)
{
  if (driver_mode_ == MODE_OPERATING && isFinite("duty_cycle", duty_cycle->data)) {
    vesc_.setDutyCycle(duty_cycle_limit_.clip(duty_cycle->data));
    motorCommanded();
  }
}

/**
 * @param current Commanded VESC current in Amps. Any value is accepted by this driver. However,
 *                note that the VESC may impose a more restrictive bounds on the range depending on
 *                its configuration.
 */
void VescDriver::currentCallback(const Float64::SharedPtr current)
{
  if (driver_mode_ == MODE_OPERATING && isFinite("current", current->data)) {
    vesc_.setCurrent(current_limit_.clip(current->data));
    motorCommanded();
  }
}

/**
 * @param brake Commanded VESC braking current in Amps. Any value is accepted by this driver.
 *              However, note that the VESC may impose a more restrictive bounds on the range
 *              depending on its configuration.
 */
void VescDriver::brakeCallback(const Float64::SharedPtr brake)
{
  if (driver_mode_ == MODE_OPERATING && isFinite("brake", brake->data)) {
    vesc_.setBrake(brake_limit_.clip(brake->data));
    motorCommanded();
  }
}

/**
 * @param speed Commanded VESC speed in electrical RPM. Electrical RPM is the mechanical RPM
 *              multiplied by the number of motor poles. Any value is accepted by this
 *              driver. However, note that the VESC may impose a more restrictive bounds on the
 *              range depending on its configuration.
 */
void VescDriver::speedCallback(const Float64::SharedPtr speed)
{
  if (driver_mode_ == MODE_OPERATING && isFinite("speed", speed->data)) {
    const double speed_clipped = speed_limit_.clip(speed->data);
    vesc_.setSpeed(speed_clipped);
    motorCommanded();
    if (speed_clipped == 0.0) {
      motor_active_ = false;  // already a stop
    }
  }
}

/**
 * @param position Commanded VESC motor position in radians. Any value is accepted by this driver.
 *                 Note that the VESC must be in encoder mode for this command to have an effect.
 */
void VescDriver::positionCallback(const Float64::SharedPtr position)
{
  if (driver_mode_ == MODE_OPERATING && isFinite("position", position->data)) {
    // ROS uses radians but VESC seems to use degrees. Convert to degrees.
    double position_deg = position_limit_.clip(position->data) * 180.0 / M_PI;
    vesc_.setPosition(position_deg);
    motorCommanded();
  }
}

/**
 * @param servo Commanded VESC servo output position. Valid range is 0 to 1.
 */
void VescDriver::servoCallback(const Float64::SharedPtr servo)
{
  if (driver_mode_ == MODE_OPERATING && isFinite("servo", servo->data)) {
    double servo_clipped(servo_limit_.clip(servo->data));
    vesc_.setServo(servo_clipped);
    // publish clipped servo value as a "sensor"
    auto servo_sensor_msg = Float64();
    servo_sensor_msg.data = servo_clipped;
    servo_sensor_pub_->publish(servo_sensor_msg);
  }
}

bool VescDriver::isFinite(const char * name, double value)
{
  if (std::isfinite(value)) {
    return true;
  }
  RCLCPP_ERROR_THROTTLE(
    get_logger(), *get_clock(), 1000, "Ignored a %s command that is not a finite number (%f).",
    name, value);
  return false;
}

VescDriver::CommandLimit::CommandLimit(
  rclcpp::Node * node_ptr,
  const std::string & str,
  const std::experimental::optional<double> & min_lower,
  const std::experimental::optional<double> & max_upper)
: node_ptr(node_ptr),
  logger(node_ptr->get_logger()),
  name(str)
{
  // check if user's minimum value is outside of the range min_lower to max_upper
  auto param_min =
    node_ptr->declare_parameter(name + "_min", rclcpp::ParameterValue(0.0));

  if (param_min.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
    if (min_lower && param_min.get<double>() < *min_lower) {
      lower = *min_lower;
      RCLCPP_WARN_STREAM(
        logger, "Parameter " << name << "_min (" << param_min.get<double>() <<
          ") is less than the feasible minimum (" << *min_lower << ").");
    } else if (max_upper && param_min.get<double>() > *max_upper) {
      lower = *max_upper;
      RCLCPP_WARN_STREAM(
        logger, "Parameter " << name << "_min (" << param_min.get<double>() <<
          ") is greater than the feasible maximum (" << *max_upper << ").");
    } else {
      lower = param_min.get<double>();
    }
  } else if (min_lower) {
    lower = *min_lower;
  }

  // check if the uers' maximum value is outside of the range min_lower to max_upper
  auto param_max =
    node_ptr->declare_parameter(name + "_max", rclcpp::ParameterValue(0.0));

  if (param_max.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
    if (min_lower && param_max.get<double>() < *min_lower) {
      upper = *min_lower;
      RCLCPP_WARN_STREAM(
        logger, "Parameter " << name << "_max (" << param_max.get<double>() <<
          ") is less than the feasible minimum (" << *min_lower << ").");
    } else if (max_upper && param_max.get<double>() > *max_upper) {
      upper = *max_upper;
      RCLCPP_WARN_STREAM(
        logger, "Parameter " << name << "_max (" << param_max.get<double>() <<
          ") is greater than the feasible maximum (" << *max_upper << ").");
    } else {
      upper = param_max.get<double>();
    }
  } else if (max_upper) {
    upper = *max_upper;
  }

  // check for min > max
  if (upper && lower && *lower > *upper) {
    RCLCPP_WARN_STREAM(
      logger, "Parameter " << name << "_max (" << *upper <<
        ") is less than parameter " << name << "_min (" << *lower << ").");
    double temp(*lower);
    lower = *upper;
    upper = temp;
  }

  std::ostringstream oss;
  oss << "  " << name << " limit: ";

  if (lower) {
    oss << *lower << " ";
  } else {
    oss << "(none) ";
  }

  if (upper) {
    oss << *upper;
  } else {
    oss << "(none)";
  }

  RCLCPP_DEBUG_STREAM(logger, oss.str());
}

double VescDriver::CommandLimit::clip(double value)
{
  auto clock = rclcpp::Clock(RCL_ROS_TIME);

  if (lower && value < lower) {
    RCLCPP_INFO_THROTTLE(
      logger, clock, 1000, "%s command value (%f) below minimum limit (%f), clipping.",
      name.c_str(), value, *lower);
    return *lower;
  }
  if (upper && value > upper) {
    RCLCPP_INFO_THROTTLE(
      logger, clock, 1000, "%s command value (%f) above maximum limit (%f), clipping.",
      name.c_str(), value, *upper);
    return *upper;
  }
  return value;
}

}  // namespace vesc_driver

#include "rclcpp_components/register_node_macro.hpp"  // NOLINT

RCLCPP_COMPONENTS_REGISTER_NODE(vesc_driver::VescDriver)
