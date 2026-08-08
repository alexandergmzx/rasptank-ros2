"""MPU6050 driver logic, ROS-free — the ~60-line driver the design promised.

Talks to the I2C seam (i2c_bus.py) and nothing else, so every path here runs
identically against the scripted mock on x86 and against smbus2 on the Pi
[implemented, UNVERIFIED on hardware]. Community MPU6050 ROS 2 drivers were
REJECTED — unmaintained/unverified on Jazzy (R-03).

Register map and scale factors are from the InvenSense MPU-6000/6050 register
map rev 4.2 [vendor datasheet]:
  * WHO_AM_I (0x75) reads 0x68 regardless of the AD0-selected bus address.
  * Full-scale defaults used here: gyro ±250 °/s -> 131 LSB/(°/s);
    accel ±2 g -> 16384 LSB/g. Both are configured explicitly, not assumed.
  * With DLPF enabled (CONFIG != 0) the internal sample rate is 1 kHz and
    the output rate is 1000/(1+SMPLRT_DIV).

The kit wires the sensor at address 0x68 on bus 1, shared with PCA9685 @0x40
and OLED @0x3C, no conflict [verified from kit docs; mpu6050Test.py:6 uses
0x68].
"""
import math
from dataclasses import dataclass

I2C_ADDR = 0x68          # AD0 low [kit wiring; vendor mpu6050Test.py:6]
WHO_AM_I = 0x75
WHO_AM_I_EXPECTED = 0x68
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B      # start of the 14-byte accel+temp+gyro burst

# PWR_MGMT_1 = 0x01: wake from sleep, clock = gyro X PLL (datasheet-recommended
# over the default 8 MHz oscillator for stability).
_PWR_ON = 0x01
# CONFIG = 0x03: DLPF 44 Hz accel / 42 Hz gyro — comfortably above the 20 Hz
# command band, well below Nyquist at any rate in the 50-100 Hz design band;
# also switches the internal rate to 1 kHz, making SMPLRT_DIV meaningful.
_DLPF_CFG = 0x03
_FS_250DPS = 0x00        # GYRO_CONFIG: ±250 °/s
_FS_2G = 0x00            # ACCEL_CONFIG: ±2 g

GYRO_SCALE = math.radians(1.0) / 131.0   # LSB -> rad/s at ±250 °/s
ACCEL_SCALE = 9.80665 / 16384.0          # LSB -> m/s^2 at ±2 g
_INTERNAL_HZ = 1000.0                    # with DLPF on


class Mpu6050Error(RuntimeError):
    """Wrong device / impossible configuration — exit-worthy, not a warning."""


def sample_rate_divider(rate_hz: float):
    """rate -> (SMPLRT_DIV byte, the exact rate the divider yields).

    The device cannot hit arbitrary rates; the caller must run its loop at
    the ACHIEVABLE rate, not the requested one — publishing at 75 Hz while
    the registers deliver 76.9 Hz would double-serve stale samples.
    """
    if not (4.0 <= rate_hz <= _INTERNAL_HZ):
        raise Mpu6050Error(
            f'rate {rate_hz} Hz outside the divider range 4-1000 Hz')
    div = round(_INTERNAL_HZ / rate_hz) - 1
    return div, _INTERNAL_HZ / (1 + div)


def _s16(hi: int, lo: int) -> int:
    v = (hi << 8) | lo
    return v - 65536 if v >= 32768 else v


@dataclass
class ImuSample:
    ax: float
    ay: float
    az: float   # m/s^2
    gx: float
    gy: float
    gz: float   # rad/s


class Mpu6050:
    """One device on one bus. open() checks identity before anything else."""

    def __init__(self, bus, addr: int = I2C_ADDR):
        self.bus = bus
        self.addr = addr

    def open(self, rate_hz: float) -> float:
        """Identity check + full explicit config. Returns the achieved rate."""
        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who != WHO_AM_I_EXPECTED:
            raise Mpu6050Error(
                f'WHO_AM_I at 0x{self.addr:02x} returned 0x{who:02x}, expected '
                f'0x{WHO_AM_I_EXPECTED:02x} — wrong device on the bus, refusing '
                f'to publish data from it')
        div, achieved = sample_rate_divider(rate_hz)
        self.bus.write_byte_data(self.addr, PWR_MGMT_1, _PWR_ON)
        self.bus.write_byte_data(self.addr, CONFIG, _DLPF_CFG)
        self.bus.write_byte_data(self.addr, GYRO_CONFIG, _FS_250DPS)
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG, _FS_2G)
        self.bus.write_byte_data(self.addr, SMPLRT_DIV, div)
        return achieved

    def read_sample(self) -> ImuSample:
        b = self.bus.read_block(self.addr, ACCEL_XOUT_H, 14)
        return ImuSample(
            ax=_s16(b[0], b[1]) * ACCEL_SCALE,
            ay=_s16(b[2], b[3]) * ACCEL_SCALE,
            az=_s16(b[4], b[5]) * ACCEL_SCALE,
            # b[6:8] is the die temperature — unused.
            gx=_s16(b[8], b[9]) * GYRO_SCALE,
            gy=_s16(b[10], b[11]) * GYRO_SCALE,
            gz=_s16(b[12], b[13]) * GYRO_SCALE,
        )

    def close(self):
        self.bus.close()


# ------------------------------------------------------------- bias capture

def gyro_stats(samples):
    """Per-axis (mean, std) over a stationary capture. Pure math.

    The mean is the session's gyro bias (subtracted from every later sample);
    the std is both the motion check's input and the honest value for the
    published angular_velocity_covariance diagonal.
    """
    if not samples:
        raise Mpu6050Error('bias capture got zero samples')
    n = len(samples)
    means, stds = [], []
    for axis in ('gx', 'gy', 'gz'):
        vals = [getattr(s, axis) for s in samples]
        m = sum(vals) / n
        var = sum((v - m) ** 2 for v in vals) / n
        means.append(m)
        stds.append(math.sqrt(var))
    return means, stds


def moved_during_capture(stds, threshold: float) -> bool:
    """A stationary MPU6050's gyro noise is small and stable; rotation during
    capture inflates the std, and a bias captured while moving is garbage that
    would then be subtracted from every sample of the session. Fail closed."""
    return any(s > threshold for s in stds)


def accel_stats(samples):
    """Per-axis (mean, std) for the accelerometer during capture — published
    as the accel covariance diagonal. The MEAN is deliberately NOT subtracted:
    gravity lives in the accel mean, and 'calibrating it away' would fabricate
    a free-fall sensor."""
    n = len(samples)
    means, stds = [], []
    for axis in ('ax', 'ay', 'az'):
        vals = [getattr(s, axis) for s in samples]
        m = sum(vals) / n
        var = sum((v - m) ** 2 for v in vals) / n
        means.append(m)
        stds.append(math.sqrt(var))
    return means, stds


# ------------------------------------------------ scripted device for x86

def scripted_stationary_bus(gyro_bias_lsb=(12, -7, 4), noise_lsb=2, seed=1):
    """A ScriptedI2cBus wired up as a healthy, stationary MPU6050.

    This is the SIMULATION=1 profile's device and the unit tests' fixture:
    correct WHO_AM_I, 1 g on +Z, small fixed gyro bias plus uniform noise.
    Numbers are LSB so tests can assert the exact scale conversion.
    """
    import random

    from rasptank_sensors.i2c_bus import ScriptedI2cBus

    rng = random.Random(seed)

    def block(addr, reg, length):
        assert reg == ACCEL_XOUT_H and length == 14
        vals = [0, 0, 16384]                        # accel: 1 g on +Z
        vals += [0]                                 # temp placeholder
        vals += list(gyro_bias_lsb)                 # gyro: bias only
        out = []
        for i, v in enumerate(vals):
            if i != 3:
                v += rng.randint(-noise_lsb, noise_lsb)
            out += [(v >> 8) & 0xFF, v & 0xFF]
        return out

    return ScriptedI2cBus(regs={(I2C_ADDR, WHO_AM_I): WHO_AM_I_EXPECTED},
                          block_source=block)
