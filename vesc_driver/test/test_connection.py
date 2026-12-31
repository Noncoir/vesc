"""The driver reports a missing, lost or busy serial port, and survives early data."""

import threading
import time

from std_msgs.msg import Float64


def test_missing_port(start_driver):
    driver = start_driver('/dev/does_not_exist')
    assert driver.process.wait(10) == 1
    assert 'No such file or directory' in driver.log()


def test_unplugged(vesc, driver):
    vesc.unplug()
    assert driver.process.wait(10) == 1
    assert 'Unexpectedly disconnected' in driver.log()


def test_second_driver_cannot_take_the_port(vesc, driver, start_driver, ros):
    second = start_driver()
    assert second.process.wait(10) == 1
    assert 'busy' in second.log()
    # The first one still works.
    speed = ros.publisher(Float64, 'commands/motor/speed')
    speed.publish(Float64(data=100.0))
    assert ros.wait(lambda: vesc.commands)
    assert driver.process.poll() is None


def test_data_during_start_and_stop(vesc, start_driver, ros):
    """Answers to an earlier program can still arrive when the driver opens the port."""
    flooding = threading.Event()
    flooding.set()

    def flood():
        while flooding.is_set():
            vesc.send(vesc.values())
            time.sleep(0.0005)

    thread = threading.Thread(target=flood, daemon=True)
    thread.start()
    try:
        for _ in range(3):
            driver = start_driver()
            assert ros.wait(lambda: 'Connected to VESC' in driver.log()), driver.process.poll()
            assert driver.stop() == 0
        # Let the last write end, so the thread can stop.
        driver = start_driver()
        assert ros.wait(lambda: 'Connected to VESC' in driver.log())
    finally:
        flooding.clear()
        thread.join(5)
