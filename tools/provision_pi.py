#!/usr/bin/env python3
"""provision_pi — blank SD card to fleet-ready RaspTank. [implemented,
UNVERIFIED on hardware — and the flash phase stays GATED on OI-06.]

In the spirit of MicroROS tools/provision_board.py: idempotent, --dry-run,
diff-before-write, read-back verification, never clobbers calibration.

    ./tools/provision_pi.py --dry-run                 # show everything, touch nothing
    ./tools/provision_pi.py --target /mnt/pi-root     # provision a mounted SD
    ./tools/provision_pi.py                           # on the Pi itself (target /)
    ./tools/provision_pi.py --update                  # pull + rebuild + restart units

Two kinds of phases, honestly separated:
  * FILE phases (boot-cfg, mem, units) lay files under --target with a shown
    diff and a read-back verify. They run against ANY target directory, which
    is what makes this tool testable without a Pi
    (rasptank_bringup/test/test_provision_pi.py runs them against a temp dir).
  * COMMAND phases (ros, src, build, units) are apt/git/colcon/systemctl
    invocations. They execute ONLY when --target is / (i.e. running on the
    actual Pi) and never under --dry-run; anywhere else they PRINT what they
    would run and are recorded as skipped-with-reason. A provisioning script
    that apt-installs onto the dev machine because a test forgot a flag is
    the failure mode this split prevents.

The flash phase is MANUAL and gated: OI-06 (Ubuntu 24.04 arm64 on the Zero
2W: conflicting won't-boot vs boots-then-OOMs field reports) is unresolved,
so this tool refuses to pretend it knows which image to write. It prints the
current knowledge and the fallback ladder instead.

Calibration safety: any path listed in PRESERVE that exists under the target
is never written, whatever the phase — measured numbers outrank this tool.
"""
import argparse
import difflib
import os
import shlex
import subprocess
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ONBOARD_PACKAGES = ['rasptank_base', 'rasptank_sensors',
                    'rasptank_safety', 'rasptank_bringup']
WS = 'home/rasptank/rasptank_ws'                 # relative to target root

# What the Pi deploys. Branch-pinned by owner decision 2026-08-17: the
# twin-rebuild merge to main is a parked morning-review item, and the Pi
# needs the rebuilt packages (G3' mask sectors) today. Flip REPO_BRANCH to
# 'main' when that merge lands. (Owner was previously the nonexistent
# 'alexander-gomez' — day0 runbook §0 finding; the src phase 404'd.)
REPO_URL = 'https://github.com/alexandergmzx/rasptank-ros2.git'
REPO_BRANCH = 'twin-rebuild-2026-08-16'

# Paths (relative to target) this tool must NEVER overwrite once they exist.
PRESERVE = [
    'home/rasptank/calibration',                 # P0+ measured numbers live here
]

# /boot/firmware/config.txt lines — each [verified] against the wiring notes
# in CLAUDE.md (UART freed for the C1 by disabling BT; I2C bus 1 on).
BOOT_CONFIG_LINES = [
    'dtoverlay=disable-bt',      # PL011 to GPIO14/15 for the RPLIDAR C1
    'dtparam=i2c_arm=on',        # bus 1: PCA9685 @0x40, MPU6050 @0x68, OLED @0x3C
]
# Serial console tokens that would fight the lidar for the UART.
CMDLINE_STRIP_TOKENS = ['console=serial0,115200', 'console=ttyAMA0,115200']

ZRAM_CONFIG = """\
# Written by rasptank provision_pi.py (D-03: 512 MB total, zram on).
# PERCENT is an [estimate]; OI-03/P4 measurements may retune it.
ALGO=zstd
PERCENT=50
"""


class Report:
    def __init__(self):
        self.rows = []

    def add(self, phase, action, detail=''):
        self.rows.append((phase, action, detail))
        print(f'  [{phase}] {action}' + (f' — {detail}' if detail else ''))

    def dump(self):
        print('\n== provisioning report ==')
        width = max(len(p) for p, _, _ in self.rows) if self.rows else 8
        for phase, action, detail in self.rows:
            print(f'  {phase:<{width}}  {action}' + (f' — {detail}' if detail else ''))
        print('Every action above is [implemented, UNVERIFIED on hardware] '
              'until the P0 bench run; OI-06 gates the flash phase entirely.')


class Ctx:
    def __init__(self, target, dry_run, report):
        self.target = os.path.abspath(target)
        self.dry_run = dry_run
        self.report = report
        # Command phases only ever execute on the real root of the machine
        # we are running on.
        self.commands_live = (self.target == '/') and not dry_run

    def path(self, rel):
        return os.path.join(self.target, rel)

    def preserved(self, rel):
        for p in PRESERVE:
            if rel == p or rel.startswith(p + '/'):
                return os.path.exists(self.path(p))
        return False


# ----------------------------------------------------------- file primitives

def _show_diff(old, new, path):
    diff = list(difflib.unified_diff(
        old.splitlines(keepends=True), new.splitlines(keepends=True),
        fromfile=f'{path} (current)', tofile=f'{path} (proposed)'))
    sys.stdout.writelines(diff)
    if diff and not diff[-1].endswith('\n'):
        print()


def write_verified(ctx, rel, content, phase):
    """Diff-before-write + read-back verify. The only way files get written."""
    if ctx.preserved(rel):
        ctx.report.add(phase, 'PRESERVED', f'{rel} exists and is protected')
        return False
    path = ctx.path(rel)
    old = ''
    if os.path.exists(path):
        with open(path) as f:
            old = f.read()
    if old == content:
        ctx.report.add(phase, 'unchanged', rel)
        return False
    _show_diff(old, content, rel)
    if ctx.dry_run:
        ctx.report.add(phase, 'DRY-RUN would write', rel)
        return False
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write(content)
    with open(path) as f:                        # read-back verify
        back = f.read()
    if back != content:
        raise RuntimeError(f'read-back verify FAILED for {path}')
    ctx.report.add(phase, 'written+verified', rel)
    return True


def ensure_lines(ctx, rel, lines, phase):
    """Append missing config lines; never remove or reorder existing ones."""
    path = ctx.path(rel)
    old = ''
    if os.path.exists(path):
        with open(path) as f:
            old = f.read()
    present = {ln.strip() for ln in old.splitlines()}
    missing = [ln for ln in lines if ln not in present]
    if not missing:
        ctx.report.add(phase, 'unchanged', f'{rel} already has all lines')
        return False
    new = old
    if new and not new.endswith('\n'):
        new += '\n'
    new += '\n'.join(missing) + '\n'
    return write_verified(ctx, rel, new, phase)


def strip_tokens(ctx, rel, tokens, phase):
    """Remove tokens from a single-line cmdline-style file, if it exists."""
    path = ctx.path(rel)
    if not os.path.exists(path):
        ctx.report.add(phase, 'absent', f'{rel} not found (nothing to strip)')
        return False
    with open(path) as f:
        old = f.read()
    parts = old.split()
    kept = [p for p in parts if p not in tokens]
    if kept == parts:
        ctx.report.add(phase, 'unchanged', f'{rel} has no serial-console tokens')
        return False
    return write_verified(ctx, rel, ' '.join(kept) + '\n', phase)


def run_commands(ctx, phase, commands):
    """Execute (target=/ and not dry-run) or print-and-skip, loudly either way."""
    for cmd in commands:
        printable = ' '.join(shlex.quote(c) for c in cmd)
        if ctx.commands_live:
            print(f'  [{phase}] $ {printable}')
            r = subprocess.run(cmd)
            if r.returncode != 0:
                raise RuntimeError(f'{phase}: command failed rc={r.returncode}: '
                                   f'{printable}')
            ctx.report.add(phase, 'ran', printable)
        else:
            why = 'dry-run' if ctx.dry_run else f'target {ctx.target} is not /'
            ctx.report.add(phase, f'SKIPPED ({why})', printable)


# ------------------------------------------------------------------- phases

def phase_flash(ctx):
    ctx.report.add('flash', 'MANUAL — gated on OI-06', 'no image is chosen yet')
    print("""\
  OI-06 is OPEN: Ubuntu 24.04 arm64 on the Pi Zero 2W has conflicting field
  reports (won't-boot vs boots-then-OOMs). The flash-and-boot measurement
  decides the path; until then this tool will not pick an image. Ladder
  (architecture.md §9): 1) Ubuntu Server 24.04 arm64 -> measure boot + free;
  2) if no-boot: Raspberry Pi OS Lite 64 + source/backport ROS base;
  3) record whichever wins here and IMPLEMENT this phase.""")


def phase_boot_cfg(ctx):
    ensure_lines(ctx, 'boot/firmware/config.txt', BOOT_CONFIG_LINES, 'boot-cfg')
    strip_tokens(ctx, 'boot/firmware/cmdline.txt', CMDLINE_STRIP_TOKENS, 'boot-cfg')


def phase_mem(ctx):
    write_verified(ctx, 'etc/default/zramswap', ZRAM_CONFIG, 'mem')
    run_commands(ctx, 'mem', [
        ['apt-get', 'install', '-y', 'zram-tools'],
        ['systemctl', 'enable', '--now', 'zramswap'],
        # Verify step, recorded not asserted: eyeball zram in the output.
        ['zramctl'],
        ['free', '-m'],
    ])


def phase_ros(ctx):
    run_commands(ctx, 'ros', [
        ['apt-get', 'update'],
        # Noble arm64 is REP-2000 Tier 1 for Jazzy; feasibility on 512 MB is
        # part of the OI-06 measurement, not an assumption of this tool.
        ['apt-get', 'install', '-y', 'ros-jazzy-ros-base',
         'python3-colcon-common-extensions', 'python3-smbus2',
         'python3-rpi.gpio', 'ros-jazzy-laser-filters'],
    ])


def phase_src(ctx):
    run_commands(ctx, 'src', [
        # The Pi is a deploy target, not a workspace (D-03): shallow clones only.
        ['git', 'clone', '--depth', '1', '--branch', REPO_BRANCH, REPO_URL,
         f'/{WS}/src/rasptank-ros2'],
        # sllidar_ros2 is not in rosdistro (OI-09): source-built here.
        # NOT pinned (audit finding M-13, 2026-08-09 — corrected from a
        # false "pinned" claim): --depth 1 is a SHALLOW clone of whatever
        # the default branch's HEAD is AT PROVISIONING TIME, not a fixed
        # commit/tag. Two provisioning runs on different days can legally
        # get different commits. A real pin (specific tag/SHA) is a
        # follow-up, not implemented here.
        ['git', 'clone', '--depth', '1',
         'https://github.com/Slamtec/sllidar_ros2.git',
         f'/{WS}/src/sllidar_ros2'],
    ])


def phase_build(ctx):
    run_commands(ctx, 'build', [
        # Memory governor (day0 runbook §0): 512 MB total — default colcon
        # parallelism compiling sllidar_ros2 (C++) would very likely OOM even
        # with zram [estimate — the OI-09 build measurement decides]. -j1 +
        # sequential is slow but bounded; the runbook's temporary-swapfile
        # fallback covers the case where even this thrashes.
        ['bash', '-lc',
         f'. /opt/ros/jazzy/setup.sh && cd /{WS} && '
         f'MAKEFLAGS=-j1 colcon build --symlink-install '
         f'--executor sequential --packages-select '
         f'{" ".join(ONBOARD_PACKAGES)} sllidar_ros2'],
    ])


def phase_units(ctx):
    src_dir = os.path.join(REPO_ROOT, 'rasptank_bringup', 'systemd')
    for name in sorted(os.listdir(src_dir)):
        if not name.endswith('.service'):
            continue
        with open(os.path.join(src_dir, name)) as f:
            write_verified(ctx, f'etc/systemd/system/{name}', f.read(), 'units')
    run_commands(ctx, 'units', [
        ['systemctl', 'daemon-reload'],
        ['systemctl', 'enable', 'rasptank-safety.service',
         'rasptank-bringup.service'],
        # The verify step after the first boot (recorded, manual): sensors
        # publish, deadman active, NOTHING commanding motion.
    ])


def phase_update(ctx):
    run_commands(ctx, 'update', [
        ['git', '-C', f'/{WS}/src/rasptank-ros2', 'pull', '--ff-only'],
        ['bash', '-lc',
         f'. /opt/ros/jazzy/setup.sh && cd /{WS} && '
         f'MAKEFLAGS=-j1 colcon build --symlink-install '
         f'--executor sequential --packages-select '
         f'{" ".join(ONBOARD_PACKAGES)}'],
        ['systemctl', 'restart', 'rasptank-safety.service',
         'rasptank-bringup.service'],
    ])


PHASES = [('flash', phase_flash), ('boot-cfg', phase_boot_cfg),
          ('mem', phase_mem), ('ros', phase_ros), ('src', phase_src),
          ('build', phase_build), ('units', phase_units)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--target', default='/', help='root to provision under '
                    '(default /; a scratch dir exercises the file phases)')
    ap.add_argument('--dry-run', action='store_true',
                    help='show all diffs and commands, write and run nothing')
    ap.add_argument('--only', help='comma-separated phase subset')
    ap.add_argument('--skip', help='comma-separated phases to skip')
    ap.add_argument('--update', action='store_true',
                    help='pull+rebuild+restart instead of full provisioning')
    args = ap.parse_args(argv)

    report = Report()
    ctx = Ctx(args.target, args.dry_run, report)

    names = [n for n, _ in PHASES]
    only = args.only.split(',') if args.only else names
    skip = set(args.skip.split(',')) if args.skip else set()
    for n in list(only) + list(skip):
        if n and n not in names + ['update']:
            ap.error(f'unknown phase {n!r} (have: {", ".join(names)})')

    print(f'provision_pi: target={ctx.target} dry_run={args.dry_run} '
          f'commands_live={ctx.commands_live}')
    try:
        if args.update:
            phase_update(ctx)
        else:
            for name, fn in PHASES:
                if name in only and name not in skip:
                    fn(ctx)
    except RuntimeError as e:
        report.add('FATAL', 'aborted', str(e))
        report.dump()
        return 1
    report.dump()
    return 0


if __name__ == '__main__':
    sys.exit(main())
