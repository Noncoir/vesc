"""The odometry follows the VESC's position counters."""

import math
import os
import subprocess
import time

from nav_msgs.msg import Odometry
import pytest
import rclpy
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

# Keep the test apart from other ROS nodes on the machine and network.
os.environ['ROS_DOMAIN_ID'] = str(1 + os.getpid() % 100)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

GAIN = 10000.0  # ERPM at 1 m/s, so 1000 counts per meter
WHEELBASE = 0.5  # m
PARAMETERS = {
    'speed_to_erpm_gain': GAIN,
    'steering_angle_to_servo_gain': -1.0,
    'steering_angle_to_servo_offset': 0.5,
    'wheelbase': WHEELBASE,
}


class Odom:
    """Sends VESC states to the node and returns its odometry."""

    def __init__(self, node):
        self._node = node
        self._received = []
        self._states = node.create_publisher(VescStateStamped, 'sensors/core', 10)
        self._servo = node.create_publisher(Float64, 'sensors/servo_position_command', 10)
        node.create_subscription(Odometry, 'odom', self._received.append, 10)
        self._wait(lambda: self._states.get_subscription_count() and
                   self._servo.get_subscription_count() and
                   node.count_publishers('odom'))
        time.sleep(0.5)  # The node must also have found this one.

    def _wait(self, condition):
        end = time.monotonic() + 10.0
        while not condition():
            assert time.monotonic() < end, 'no answer from vesc_to_odom'
            rclpy.spin_once(self._node, timeout_sec=0.01)

    def steer(self, servo):
        """Send a servo command."""
        self._servo.publish(Float64(data=servo))
        time.sleep(0.1)  # It has another topic than the state, so the order is not certain.

    def state(self, seconds, counter, total=None, speed=0.0):
        """Send a state with these counters and return the odometry for it."""
        message = VescStateStamped()
        message.header.stamp.sec = int(seconds)
        message.header.stamp.nanosec = round(seconds % 1 * 1e9)
        message.state.displacement = counter
        message.state.distance_traveled = abs(counter) if total is None else total
        message.state.speed = speed * GAIN
        count = len(self._received)
        self._states.publish(message)
        self._wait(lambda: len(self._received) > count)
        return self._received[-1]


def x(odometry):
    """Return the x coordinate."""
    return odometry.pose.pose.position.x


def yaw(odometry):
    """Return the heading."""
    orientation = odometry.pose.pose.orientation
    return 2 * math.atan2(orientation.z, orientation.w)


@pytest.fixture
def odom():
    """Return the running node."""
    arguments = [
        argument for name, value in PARAMETERS.items() for argument in ('-p', f'{name}:={value}')]
    process = subprocess.Popen([os.environ['VESC_TO_ODOM_NODE'], '--ros-args', *arguments])
    rclpy.init()
    node = rclpy.create_node('test_vesc_to_odom')
    try:
        yield Odom(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        process.wait(10)


def test_starts_without_a_servo_command(odom):
    # The counters rarely start at 0: only what comes after the first state is movement.
    assert x(odom.state(1.0, 5000)) == 0.0
    odometry = odom.state(1.02, 5100, speed=0.3)
    assert x(odometry) == pytest.approx(0.1)
    assert yaw(odometry) == 0.0
    assert odometry.twist.twist.linear.x == pytest.approx(0.3)


def test_reverse(odom):
    odom.state(1.0, 0)
    assert x(odom.state(1.02, -100, 100)) == pytest.approx(-0.1)


def test_slow_driving_counts(odom):
    odom.state(1.0, 0)
    assert x(odom.state(2.0, 40, speed=0.04)) == pytest.approx(0.04)


def test_gap(odom):
    """After a gap, the position has what the car really drove."""
    odom.state(1.0, 0)
    assert x(odom.state(4.0, 5, speed=0.3)) == pytest.approx(0.005)
    assert x(odom.state(9.0, 1005, speed=0.0)) == pytest.approx(1.005)


def test_steering(odom):
    odom.state(1.0, 0)
    odom.steer(0.5 - 0.2)  # 0.2 rad to the left
    odometry = odom.state(1.1, 100, speed=1.0)
    assert yaw(odometry) == pytest.approx(0.1 * math.tan(0.2) / WHEELBASE)
    assert odometry.twist.twist.angular.z == pytest.approx(math.tan(0.2) / WHEELBASE)


def test_nan_servo_command_is_ignored(odom):
    odom.state(1.0, 0)
    odom.steer(math.nan)
    odometry = odom.state(1.1, 100, speed=1.0)
    assert x(odometry) == pytest.approx(0.1)
    assert yaw(odometry) == 0.0


def test_counters_wrap_around(odom):
    odom.state(1.0, 2**31 - 50, 2**31 - 50)
    assert x(odom.state(1.02, -2**31 + 50, -2**31 + 50)) == pytest.approx(0.1)


def test_vesc_restart_does_not_move_the_car(odom):
    odom.state(1.0, 0, 0)
    odom.state(2.0, 2000, 2000)
    assert x(odom.state(5.0, 10, 10)) == pytest.approx(2.0)
    assert x(odom.state(6.0, 110, 110)) == pytest.approx(2.1)
