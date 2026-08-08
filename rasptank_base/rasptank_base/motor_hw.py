"""The motor-output seam: one interface, a GPIO H-bridge backend, a recorder.

THE PIN MAP — settled this session from the frozen vendor fork (OI-11, motor
half), all [vendor source, unverified on hardware]:

The drive motors are pure RPi.GPIO H-bridge outputs; the PCA9685 @0x40 drives
SERVOS ONLY (vendor servo.py:10,22 / RPIservo.py:10,18 — no motor touches it).
From Adeept_RaspTankPro/server/move.py:

    Motor A = RIGHT track (the vendor's motor_right(), move.py:80)
        EN  GPIO 4    (move.py:14)  — software PWM @ 1000 Hz (move.py:56)
        IN1 GPIO 26   (move.py:17)
        IN2 GPIO 21   (move.py:18)
    Motor B = LEFT track  (the vendor's motor_left(), move.py:62)
        EN  GPIO 17   (move.py:15)  — software PWM @ 1000 Hz (move.py:57)
        IN1 GPIO 27   (move.py:19)
        IN2 GPIO 18   (move.py:20)

DIRECTION — the vendor's constants are internally contradictory
(left_forward=1 is consumed by a Dir_backward==1 comparison, move.py:25,68),
so the pin states were resolved by tracing move('forward','no') end to end
(move.py:101,108-110 -> motor_left branch at 68-72, motor_right branch at
86-90):

    FORWARD = IN1 HIGH, IN2 LOW — on BOTH motors.

That trace is source-truth for what the vendor code DID; whether it drove the
physical chassis forward is exactly the kind of claim this session cannot
make. Hence `forward_pins` is a constructor argument with the traced default,
and the P0 bench check flips it if the tracks disagree. REP-103 sign checks
live in drive.py, above this seam.

Both backends implement: set_tracks(left, right) with efforts in [-1, 1],
stop(), close(). stop() is idempotent and safe to call at any time from any
path — it is the shutdown guarantee's workhorse.
"""
import json
import os

PWM_HZ = 1000            # [vendor source: move.py:56-57]

RIGHT_EN, RIGHT_IN1, RIGHT_IN2 = 4, 26, 21    # Motor A [move.py:14,17,18]
LEFT_EN, LEFT_IN1, LEFT_IN2 = 17, 27, 18      # Motor B [move.py:15,19,20]


class GpioHBridge:
    """Real backend, Pi profile. [implemented, UNVERIFIED on hardware]

    `gpio_module` is injectable so the pin-state encoding is unit-testable on
    x86 against a fake RPi.GPIO; on the Pi the default lazy import runs.
    """

    def __init__(self, gpio_module=None, forward_pins='in1'):
        if gpio_module is None:
            try:
                import RPi.GPIO as gpio_module
            except ImportError as e:
                raise OSError(
                    f'RPi.GPIO not installed — the real motor backend cannot '
                    f'run. On a dev machine use SIMULATION=1 for the recording '
                    f'mock. ({e})')
        self.gpio = gpio_module
        # 'in1': forward = IN1 HIGH, IN2 LOW [vendor source trace, see module
        # docstring]; 'in2' is the P0 flip if hardware disagrees.
        if forward_pins not in ('in1', 'in2'):
            raise ValueError(f'forward_pins must be in1|in2, got {forward_pins!r}')
        self.forward_in1 = forward_pins == 'in1'

        g = self.gpio
        g.setwarnings(False)
        g.setmode(g.BCM)
        for pin in (RIGHT_EN, RIGHT_IN1, RIGHT_IN2, LEFT_EN, LEFT_IN1, LEFT_IN2):
            g.setup(pin, g.OUT)
        self._all_low()
        self.pwm_right = g.PWM(RIGHT_EN, PWM_HZ)
        self.pwm_left = g.PWM(LEFT_EN, PWM_HZ)
        self.pwm_right.start(0)
        self.pwm_left.start(0)
        self._closed = False

    def _all_low(self):
        g = self.gpio
        for pin in (RIGHT_IN1, RIGHT_IN2, LEFT_IN1, LEFT_IN2):
            g.output(pin, g.LOW)

    def _side(self, effort, in1, in2, pwm):
        g = self.gpio
        if effort == 0.0:
            g.output(in1, g.LOW)
            g.output(in2, g.LOW)
            pwm.ChangeDutyCycle(0.0)
            return
        fwd = (effort > 0.0) == self.forward_in1
        g.output(in1, g.HIGH if fwd else g.LOW)
        g.output(in2, g.LOW if fwd else g.HIGH)
        pwm.ChangeDutyCycle(min(100.0, abs(effort) * 100.0))

    def set_tracks(self, left: float, right: float):
        if self._closed:
            raise OSError('motor backend is closed')
        self._side(left, LEFT_IN1, LEFT_IN2, self.pwm_left)
        self._side(right, RIGHT_IN1, RIGHT_IN2, self.pwm_right)

    def stop(self):
        """Direction pins low AND duty zero — the vendor's motorStop()
        (move.py:34-40) does both, and so does this, in every path."""
        if self._closed:
            return
        self._all_low()
        self.pwm_left.ChangeDutyCycle(0.0)
        self.pwm_right.ChangeDutyCycle(0.0)

    def close(self):
        if self._closed:
            return
        self.stop()
        self.pwm_left.stop()
        self.pwm_right.stop()
        self.gpio.cleanup()
        self._closed = True


class RecordingMotorOutputs:
    """Mock backend, dev profile: records every call, optionally journals to a
    JSON file after each one so an out-of-process test (the SIGTERM suite) can
    read the final state after the process is gone."""

    def __init__(self, record_path=None):
        self.record_path = record_path or os.environ.get('RASPTANK_MOTOR_RECORD')
        self.calls = []          # ('set', left, right) | ('stop',) | ('close',)
        self.closed = False

    def _journal(self):
        if not self.record_path:
            return
        tmp = self.record_path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump({'calls': self.calls, 'closed': self.closed}, f)
        os.replace(tmp, self.record_path)

    def set_tracks(self, left: float, right: float):
        if self.closed:
            raise OSError('motor backend is closed')
        self.calls.append(('set', float(left), float(right)))
        self._journal()

    def stop(self):
        self.calls.append(('stop',))
        self._journal()

    def close(self):
        if not self.closed:
            self.stop()
            self.closed = True
            self.calls.append(('close',))
            self._journal()

    # test conveniences ----------------------------------------------------
    @property
    def last_set(self):
        sets = [c for c in self.calls if c[0] == 'set']
        return sets[-1][1:] if sets else None

    @property
    def final_is_stopped(self):
        """True when the last effort-affecting call left the motors at zero."""
        for c in reversed(self.calls):
            if c[0] == 'stop':
                return True
            if c[0] == 'set':
                return c[1] == 0.0 and c[2] == 0.0
        return True              # nothing ever commanded
