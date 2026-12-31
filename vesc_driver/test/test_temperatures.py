"""The state has the temperatures of the VESC and the motor."""

from vesc_msgs.msg import VescStateStamped


def test_temperatures(vesc, driver, ros):
    vesc.temp_fet = 45.3
    vesc.temp_motor = -6.2
    states = ros.collect(VescStateStamped, 'sensors/core')
    assert ros.wait(lambda: states and states[-1].state.temp_fet == 45.3)
    assert states[-1].state.temp_motor == -6.2
