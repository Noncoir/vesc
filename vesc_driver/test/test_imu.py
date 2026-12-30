"""The IMU messages have the right units and frame."""

import math

import pytest
from sensor_msgs.msg import Imu
from vesc_msgs.msg import VescImuStamped


def test_units_and_frame(vesc, start_driver, ros):
    vesc.acceleration = (0.5, -0.25, 1.0)
    vesc.angular_velocity = (90.0, -45.0, 180.0)
    start_driver(imu_frame='car_imu')
    messages = ros.collect(Imu, 'sensors/imu/raw')
    raw_messages = ros.collect(VescImuStamped, 'sensors/imu')
    assert ros.wait(lambda: messages and raw_messages)

    imu = messages[-1]
    assert imu.header.frame_id == 'car_imu'
    acceleration = imu.linear_acceleration
    assert [acceleration.x, acceleration.y, acceleration.z] == pytest.approx(
        [4.903325, -2.4516625, 9.80665])
    velocity = imu.angular_velocity
    assert [velocity.x, velocity.y, velocity.z] == pytest.approx(
        [math.pi / 2, -math.pi / 4, math.pi])

    # The VESC's own message keeps the units of the firmware.
    assert raw_messages[-1].header.frame_id == 'car_imu'
    assert raw_messages[-1].imu.linear_acceleration.z == 1.0
    assert raw_messages[-1].imu.angular_velocity.x == 90.0
