"""Pin-state tests for the GPIO H-bridge backend, on a fake RPi.GPIO.

These pin OUR encoding of the vendor pin map (motor_hw.py docstring carries
the move.py citations). They prove the code emits the traced vendor states —
they cannot prove the tracks turn the right way; that is P0's bench check.
"""
import json

import pytest

from rasptank_base.motor_hw import (LEFT_EN, LEFT_IN1, LEFT_IN2, PWM_HZ,
                                    RIGHT_EN, RIGHT_IN1, RIGHT_IN2,
                                    GpioHBridge, RecordingMotorOutputs)


class FakePwm:
    def __init__(self, pin, hz):
        self.pin, self.hz = pin, hz
        self.duty = None
        self.started = False
        self.stopped = False

    def start(self, duty):
        self.started = True
        self.duty = duty

    def ChangeDutyCycle(self, duty):  # noqa: N802 — RPi.GPIO API
        self.duty = duty

    def stop(self):
        self.stopped = True


class FakeGpio:
    """Just enough of RPi.GPIO to observe what the backend does to pins."""
    BCM, OUT, HIGH, LOW = 'BCM', 'OUT', 1, 0

    def __init__(self):
        self.mode = None
        self.pins = {}
        self.setup_pins = set()
        self.pwms = {}
        self.cleaned = False

    def setwarnings(self, flag):
        pass

    def setmode(self, mode):
        self.mode = mode

    def setup(self, pin, direction):
        self.setup_pins.add(pin)

    def output(self, pin, level):
        self.pins[pin] = level

    def PWM(self, pin, hz):  # noqa: N802
        p = FakePwm(pin, hz)
        self.pwms[pin] = p
        return p

    def cleanup(self):
        self.cleaned = True


@pytest.fixture
def rig():
    g = FakeGpio()
    return g, GpioHBridge(gpio_module=g)


def test_setup_uses_bcm_and_vendor_pins(rig):
    g, _ = rig
    assert g.mode == 'BCM', 'vendor move.py:46 uses BCM numbering'
    assert g.setup_pins == {RIGHT_EN, RIGHT_IN1, RIGHT_IN2,
                            LEFT_EN, LEFT_IN1, LEFT_IN2}
    assert g.pwms[RIGHT_EN].hz == PWM_HZ and g.pwms[LEFT_EN].hz == PWM_HZ


def test_starts_stopped(rig):
    g, _ = rig
    assert g.pwms[LEFT_EN].duty == 0 and g.pwms[RIGHT_EN].duty == 0
    assert all(g.pins[p] == g.LOW
               for p in (RIGHT_IN1, RIGHT_IN2, LEFT_IN1, LEFT_IN2))


def test_forward_is_in1_high_in2_low_both_sides(rig):
    # The move('forward') trace: IN1 HIGH / IN2 LOW on BOTH motors
    # [vendor source, unverified on hardware].
    g, hw = rig
    hw.set_tracks(0.5, 0.5)
    assert g.pins[LEFT_IN1] == g.HIGH and g.pins[LEFT_IN2] == g.LOW
    assert g.pins[RIGHT_IN1] == g.HIGH and g.pins[RIGHT_IN2] == g.LOW
    assert g.pwms[LEFT_EN].duty == pytest.approx(50.0)
    assert g.pwms[RIGHT_EN].duty == pytest.approx(50.0)


def test_reverse_inverts_direction_pins(rig):
    g, hw = rig
    hw.set_tracks(-1.0, -0.25)
    assert g.pins[LEFT_IN1] == g.LOW and g.pins[LEFT_IN2] == g.HIGH
    assert g.pins[RIGHT_IN1] == g.LOW and g.pins[RIGHT_IN2] == g.HIGH
    assert g.pwms[LEFT_EN].duty == pytest.approx(100.0)
    assert g.pwms[RIGHT_EN].duty == pytest.approx(25.0)


def test_forward_pins_flip_swaps_encoding():
    g = FakeGpio()
    hw = GpioHBridge(gpio_module=g, forward_pins='in2')
    hw.set_tracks(0.5, 0.5)
    assert g.pins[LEFT_IN1] == g.LOW and g.pins[LEFT_IN2] == g.HIGH, \
        'the P0 escape hatch must actually flip the encoding'


def test_effort_overrange_saturates_duty(rig):
    g, hw = rig
    hw.set_tracks(1.7, 0.0)
    assert g.pwms[LEFT_EN].duty == pytest.approx(100.0)


def test_zero_effort_floats_no_direction(rig):
    g, hw = rig
    hw.set_tracks(0.5, 0.5)
    hw.set_tracks(0.0, 0.0)
    assert all(g.pins[p] == g.LOW
               for p in (RIGHT_IN1, RIGHT_IN2, LEFT_IN1, LEFT_IN2))
    assert g.pwms[LEFT_EN].duty == 0.0 and g.pwms[RIGHT_EN].duty == 0.0


def test_stop_zeroes_pins_and_duty(rig):
    # Mirrors vendor motorStop() (move.py:34-40): direction low AND duty 0.
    g, hw = rig
    hw.set_tracks(0.8, -0.8)
    hw.stop()
    assert all(g.pins[p] == g.LOW
               for p in (RIGHT_IN1, RIGHT_IN2, LEFT_IN1, LEFT_IN2))
    assert g.pwms[LEFT_EN].duty == 0.0 and g.pwms[RIGHT_EN].duty == 0.0


def test_close_stops_then_releases(rig):
    g, hw = rig
    hw.set_tracks(0.8, 0.8)
    hw.close()
    assert g.pwms[LEFT_EN].duty == 0.0 and g.pwms[LEFT_EN].stopped
    assert g.cleaned
    with pytest.raises(OSError):
        hw.set_tracks(0.1, 0.1)


def test_close_is_idempotent(rig):
    _, hw = rig
    hw.close()
    hw.close()               # must not raise


def test_bad_forward_pins_rejected():
    with pytest.raises(ValueError):
        GpioHBridge(gpio_module=FakeGpio(), forward_pins='sideways')


# ------------------------------------------------------------ recording mock

def test_recorder_records_and_reports_final_state(tmp_path):
    path = str(tmp_path / 'rec.json')
    hw = RecordingMotorOutputs(record_path=path)
    hw.set_tracks(0.4, -0.4)
    assert hw.last_set == (0.4, -0.4)
    assert not hw.final_is_stopped
    hw.stop()
    assert hw.final_is_stopped
    hw.close()
    data = json.loads(open(path).read())
    assert data['closed'] is True
    assert data['calls'][-1] == ['close']


def test_recorder_never_commanded_counts_as_stopped():
    assert RecordingMotorOutputs().final_is_stopped
