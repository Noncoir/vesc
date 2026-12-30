"""The driver passes commands to the VESC and publishes its telemetry."""

from fake_vesc import COMM_SET_RPM, COMM_SET_SERVO_POS
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped


def test_telemetry(vesc, driver, ros):
    vesc.erpm = 1234
    vesc.voltage = 14.8
    vesc.tachometer = -600
    states = ros.collect(VescStateStamped, 'sensors/core')
    assert ros.wait(lambda: states and states[-1].state.speed == 1234.0)
    assert states[-1].state.voltage_input == 14.8
    assert states[-1].state.displacement == -600
    assert states[-1].state.distance_traveled == 600


def test_commands_are_sent_and_clipped(vesc, driver, ros):
    speed = ros.publisher(Float64, 'commands/motor/speed')
    servo = ros.publisher(Float64, 'commands/servo/position')
    for value in (5000.0, 20000.0, -20000.0):
        speed.publish(Float64(data=value))
    for value in (0.5, 1.0, 0.0):
        servo.publish(Float64(data=value))
    assert ros.wait(lambda: len(vesc.commands) >= 6)
    assert vesc.sent(COMM_SET_RPM)[:3] == [5000, 10000, -10000]
    assert vesc.sent(COMM_SET_SERVO_POS) == [500, 800, 100]


def test_stops_cleanly(driver):
    assert driver.stop() == 0
