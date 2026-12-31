"""Fixtures that run the compiled driver against a simulated VESC."""

import os
import signal
import subprocess
import time

from fake_vesc import FakeVesc
import pytest
import rclpy

# Keep the test apart from other ROS nodes on the machine and network.
os.environ['ROS_DOMAIN_ID'] = str(1 + os.getpid() % 100)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

LIMITS = {'speed_min': -10000.0, 'speed_max': 10000.0, 'servo_min': 0.1, 'servo_max': 0.8}


class Driver:
    """The driver's process."""

    def __init__(self, port, log, **parameters):
        self._log = log
        arguments = [
            argument for name, value in {**LIMITS, 'port': port, **parameters}.items()
            for argument in ('-p', f'{name}:={value}')
        ]
        with open(log, 'w') as output:
            self.process = subprocess.Popen(
                [os.environ['VESC_DRIVER_NODE'], '--ros-args', *arguments],
                stdout=output, stderr=subprocess.STDOUT)

    def log(self):
        """Return everything the driver printed."""
        with open(self._log) as file:
            return file.read()

    def stop(self):
        """Stop the driver like Ctrl-C does, and return its exit code."""
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        try:
            return self.process.wait(10)
        finally:
            self.process.kill()


class Ros:
    """A node of the test, with helpers to wait."""

    def __init__(self, node):
        self.node = node

    def wait(self, condition, timeout=10.0):
        """Spin until the condition is true; return whether it became true."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if condition():
                return True
        return False

    def spin(self, seconds):
        """Spin for a time."""
        self.wait(lambda: False, seconds)

    def publisher(self, message_type, topic):
        """Return a publisher that the driver already receives."""
        publisher = self.node.create_publisher(message_type, topic, 10)
        assert self.wait(lambda: publisher.get_subscription_count() > 0)
        return publisher

    def collect(self, message_type, topic):
        """Return a list that receives the messages of a topic."""
        messages = []
        self.node.create_subscription(message_type, topic, messages.append, 10)
        return messages


@pytest.fixture
def vesc():
    """Return a simulated VESC."""
    fake = FakeVesc()
    yield fake
    fake.unplug()


@pytest.fixture
def start_driver(vesc, tmp_path):
    """Return a function that starts the driver, by default on the simulated VESC."""
    drivers = []

    def start(port=None, **parameters):
        log = tmp_path / f'driver_{len(drivers)}.log'
        drivers.append(Driver(port or vesc.port, log, **parameters))
        return drivers[-1]

    yield start
    for driver in drivers:
        driver.stop()


@pytest.fixture
def ros():
    """Return a ROS node for the test."""
    rclpy.init()
    node = rclpy.create_node('test_vesc_driver')
    yield Ros(node)
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def driver(ros, start_driver):
    """Return a running driver that is connected to the simulated VESC."""
    running = start_driver()
    assert ros.wait(lambda: 'Connected to VESC' in running.log()), running.log()
    return running
