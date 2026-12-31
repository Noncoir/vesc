"""The driver stops the motor when the commands stop, and when it ends."""

from fake_vesc import COMM_SET_CURRENT, COMM_SET_RPM, COMM_SET_SERVO_POS
from std_msgs.msg import Float64


def test_stops_after_the_last_command(vesc, driver, ros):
    speed = ros.publisher(Float64, 'commands/motor/speed')
    # Repeated commands keep the motor running for longer than the timeout.
    for _ in range(20):
        speed.publish(Float64(data=3000.0))
        ros.spin(0.05)
    assert set(vesc.sent(COMM_SET_RPM)) == {3000}

    assert ros.wait(lambda: vesc.sent(COMM_SET_RPM)[-1] == 0)
    delay = vesc.commands[-1].time - vesc.commands[-2].time
    assert 0.45 < delay < 0.8
    assert 'stopping the motor' in driver.log()

    # One stop is enough, and a new command starts the motor again.
    ros.spin(0.8)
    assert vesc.sent(COMM_SET_RPM).count(0) == 1
    speed.publish(Float64(data=2000.0))
    assert ros.wait(lambda: vesc.sent(COMM_SET_RPM)[-1] == 2000)


def test_stops_after_another_motor_command(vesc, start_driver, ros):
    start_driver(current_max=5.0)
    current = ros.publisher(Float64, 'commands/motor/current')
    assert ros.wait(lambda: current.publish(Float64(data=2.0)) or vesc.sent(COMM_SET_CURRENT))
    assert ros.wait(lambda: vesc.sent(COMM_SET_RPM) == [0])


def test_no_second_stop_after_speed_zero(vesc, driver, ros):
    speed = ros.publisher(Float64, 'commands/motor/speed')
    for value in (3000.0, 0.0):
        speed.publish(Float64(data=value))
    ros.spin(0.8)
    assert vesc.sent(COMM_SET_RPM) == [3000, 0]
    assert 'stopping the motor' not in driver.log()


def test_invalid_commands_do_not_count(vesc, driver, ros):
    speed = ros.publisher(Float64, 'commands/motor/speed')
    speed.publish(Float64(data=3000.0))
    for _ in range(20):
        speed.publish(Float64(data=float('nan')))
        ros.spin(0.05)
    assert vesc.sent(COMM_SET_RPM) == [3000, 0]


def test_steering_does_not_count(vesc, driver, ros):
    servo = ros.publisher(Float64, 'commands/servo/position')
    servo.publish(Float64(data=0.5))
    ros.spin(0.8)
    assert vesc.sent(COMM_SET_SERVO_POS) == [500]
    assert vesc.sent(COMM_SET_RPM) == []


def test_zero_turns_the_timeout_off(vesc, start_driver, ros):
    driver = start_driver(command_timeout=0.0)
    assert ros.wait(lambda: 'Connected to VESC' in driver.log())
    speed = ros.publisher(Float64, 'commands/motor/speed')
    speed.publish(Float64(data=3000.0))
    ros.spin(1.0)
    assert vesc.sent(COMM_SET_RPM) == [3000]


def test_stops_on_shutdown(vesc, driver, ros):
    speed = ros.publisher(Float64, 'commands/motor/speed')
    speed.publish(Float64(data=3000.0))
    assert ros.wait(lambda: vesc.sent(COMM_SET_RPM) == [3000])
    assert driver.stop() == 0
    assert ros.wait(lambda: vesc.sent(COMM_SET_RPM) == [3000, 0], 1.0)
