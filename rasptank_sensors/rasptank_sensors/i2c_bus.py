"""The I2C seam: one thin interface, two backends.

The deliverable here is the SEAM, not either backend: hardware day swaps
`Smbus2Bus` in for `ScriptedI2cBus` by unsetting SIMULATION (or just by
running on the Pi), and no driver code changes. This is the dual-profile
pattern (dev x86 mocks / robot ARM minimal): the dev machine has no smbus2
and no /dev/i2c-1, so the real backend imports its library lazily and fails
loudly — never at module import time, which would break every test that only
wanted the mock.

Error contract: both backends raise OSError for bus-level failures, because
that is what smbus2/the kernel raise on the real wire. Drivers handle
OSError and nothing vendor-specific.

This module knows NOTHING about any particular device. Register scripts for
the MPU6050 live with its driver (mpu6050.py), which owns its register map.
"""


class Smbus2Bus:
    """Real backend: smbus2 on a kernel I2C bus. Pi profile.

    [implemented, UNVERIFIED on hardware] — exercised only through the mock
    interface contract until P0. The smbus2 import is deferred so x86
    machines without the library can import this module (and everything
    that uses the seam) freely.
    """

    def __init__(self, bus_num: int):
        try:
            import smbus2
        except ImportError as e:
            raise OSError(
                f'smbus2 not installed — the real I2C backend cannot run. '
                f'On the Pi: apt install python3-smbus2 (rosdep key declared '
                f'in package.xml, UNVERIFIED on noble). On a dev machine, '
                f'run with SIMULATION=1 for the scripted mock. ({e})')
        self._bus = smbus2.SMBus(bus_num)

    def read_byte_data(self, addr: int, reg: int) -> int:
        return self._bus.read_byte_data(addr, reg)

    def write_byte_data(self, addr: int, reg: int, value: int) -> None:
        self._bus.write_byte_data(addr, reg, value)

    def read_block(self, addr: int, reg: int, length: int) -> list:
        return self._bus.read_i2c_block_data(addr, reg, length)

    def close(self) -> None:
        self._bus.close()


class ScriptedI2cBus:
    """Mock backend: a scripted register map with fault injection. Dev profile.

    regs:         {(addr, reg): int | callable()->int} — byte reads. A read of
                  an unscripted register raises OSError, exactly like probing
                  an absent device: silence would let a driver "pass" against
                  a register it never actually modelled.
    block_source: optional callable (addr, reg, length)->list to serve burst
                  reads (sensor sample blocks); falls back to consecutive
                  byte registers when None.
    fail_on_reg:  registers that raise OSError on access — a dead device.
    fail_after:   total successful operations before every later one raises
                  OSError — a bus that dies mid-session.

    Writes are recorded in `.writes` as (addr, reg, value) and mirrored into
    the register map, so a driver's config sequence can be asserted verbatim.
    """

    def __init__(self, regs=None, block_source=None,
                 fail_on_reg=(), fail_after=None):
        self.regs = dict(regs or {})
        self.block_source = block_source
        self.fail_on_reg = set(fail_on_reg)
        self.fail_after = fail_after
        self.writes = []
        self.ops = 0
        self.closed = False

    def _gate(self, reg):
        if self.closed:
            raise OSError('bus is closed')
        if reg in self.fail_on_reg:
            raise OSError(f'scripted fault on reg 0x{reg:02x}')
        if self.fail_after is not None and self.ops >= self.fail_after:
            raise OSError('scripted bus death (fail_after exhausted)')
        self.ops += 1

    def read_byte_data(self, addr, reg):
        self._gate(reg)
        try:
            v = self.regs[(addr, reg)]
        except KeyError:
            raise OSError(f'no scripted register 0x{reg:02x} at addr 0x{addr:02x}')
        return v() if callable(v) else v

    def write_byte_data(self, addr, reg, value):
        self._gate(reg)
        self.writes.append((addr, reg, value))
        self.regs[(addr, reg)] = value

    def read_block(self, addr, reg, length):
        self._gate(reg)
        if self.block_source is not None:
            return list(self.block_source(addr, reg, length))
        return [self.read_byte_data(addr, reg + i) for i in range(length)]

    def close(self):
        self.closed = True
