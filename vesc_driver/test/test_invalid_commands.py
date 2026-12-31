"""Commands that are not finite numbers never reach the VESC."""

from fake_vesc import COMM_SET_CURRENT, COMM_SET_CURRENT_BRAKE, COMM_SET_DUTY, COMM_SET_POS
from fake_vesc import COMM_SET_RPM, COMM_SET_SERVO_POS
import pytest
from std_msgs.msg import Float64


@pytest.mark.parametrize('topic, command_id', [
    ('motor/duty_cycle', COMM_SET_DUTY),
    ('motor/current', COMM_SET_CURRENT),
    ('motor/brake', COMM_SET_CURRENT_BRAKE),
    ('motor/speed', COMM_SET_RPM),
    ('motor/position', COMM_SET_POS),
    ('servo/position', COMM_SET_SERVO_POS),
])
def test_ignored(vesc, driver, ros, topic, command_id):
    echo = ros.collect(Float64, 'sensors/servo_position_command')
    publisher = ros.publisher(Float64, f'commands/{topic}')
    for value in (float('nan'), float('inf'), float('-inf'), 0.5):
        publisher.publish(Float64(data=value))
    # Messages keep their order, so the valid one arrives last.
    assert ros.wait(lambda: vesc.sent(command_id))
    ros.spin(0.2)
    assert len(vesc.sent(command_id)) == 1
    assert 'not a finite number' in driver.log()
    if command_id == COMM_SET_SERVO_POS:
        assert [message.data for message in echo] == [0.5]


def test_clipping_is_logged_once_per_second(driver, ros):
    publisher = ros.publisher(Float64, 'commands/motor/speed')
    for _ in range(25):
        publisher.publish(Float64(data=20000.0))
        ros.spin(0.02)
    assert 1 <= driver.log().count('above maximum limit') <= 3
