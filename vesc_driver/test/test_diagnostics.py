"""The driver reports the VESC's health on /diagnostics and in the log."""

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import pytest


class Diagnostics:
    """The last status of the VESC."""

    def __init__(self, ros):
        self._messages = ros.collect(DiagnosticArray, '/diagnostics')

    def last(self):
        """Return the last status, or None."""
        found = [status for message in self._messages for status in message.status
                 if status.name == 'vesc_driver: VESC']
        return found[-1] if found else None

    def is_now(self, level, text):
        """Return whether the last status has this level and message."""
        status = self.last()
        return status is not None and status.level == level and status.message == text

    def values(self):
        """Return the values of the last status."""
        return {item.key: item.value for item in self.last().values}


@pytest.fixture
def diagnostics(ros):
    """Return the diagnostics of the driver."""
    return Diagnostics(ros)


def test_values(vesc, diagnostics, driver, ros):
    vesc.temp_fet = 45.3
    vesc.temp_motor = 61.2
    vesc.voltage = 14.8
    vesc.status = 1
    assert ros.wait(
        lambda: diagnostics.is_now(DiagnosticStatus.OK, 'OK') and
        float(diagnostics.values()['Input voltage (V)']) == 14.8)
    values = diagnostics.values()
    assert float(values['Controller temperature (deg C)']) == 45.3
    assert float(values['Motor temperature (deg C)']) == 61.2
    assert values["Motor released by the VESC's timeout"] == 'True'
    assert values['Last fault'] == 'NONE'
    assert values['Firmware'] == '7.0'


def test_short_fault(vesc, diagnostics, driver, ros):
    assert ros.wait(lambda: diagnostics.is_now(DiagnosticStatus.OK, 'OK'))
    vesc.fault = 5
    # Reported at once, not with the next update, which comes once per second.
    assert ros.wait(
        lambda: diagnostics.is_now(DiagnosticStatus.ERROR, 'Fault: OVER_TEMP_FET'), 0.4)
    vesc.fault = 0
    ros.spin(2.0)
    assert diagnostics.is_now(DiagnosticStatus.ERROR, 'Fault: OVER_TEMP_FET')
    assert ros.wait(lambda: diagnostics.is_now(DiagnosticStatus.OK, 'OK'), 4.0)
    assert diagnostics.values()['Last fault'] == 'OVER_TEMP_FET'
    assert driver.log().count('VESC fault: OVER_TEMP_FET') == 1


def test_unknown_fault(vesc, diagnostics, driver, ros):
    vesc.fault = 200
    assert ros.wait(lambda: diagnostics.is_now(DiagnosticStatus.ERROR, 'Fault: unknown (200)'))


def test_kill_switch(vesc, diagnostics, driver, ros):
    vesc.status = 2
    assert ros.wait(lambda: diagnostics.is_now(DiagnosticStatus.WARN, 'Kill switch active'))


def test_vesc_stops_answering(vesc, diagnostics, driver, ros):
    assert ros.wait(lambda: diagnostics.is_now(DiagnosticStatus.OK, 'OK'))
    vesc.answers = False
    assert ros.wait(
        lambda: diagnostics.is_now(DiagnosticStatus.ERROR, 'The VESC stopped answering'))


def test_vesc_never_answers(vesc, diagnostics, start_driver, ros):
    vesc.answers = False
    driver = start_driver()
    assert ros.wait(lambda: 'The VESC does not answer' in driver.log())
    assert ros.wait(
        lambda: diagnostics.is_now(DiagnosticStatus.ERROR, 'No answer from the VESC'))
