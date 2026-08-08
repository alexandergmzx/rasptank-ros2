#!/usr/bin/env python3
"""provision_pi — blank SD card to fleet-ready RaspTank. STUB, design only.

In the spirit of MicroROS tools/provision_board.py: idempotent, --dry-run,
show-diff-before-write, read-back verification, never clobbers calibration.
Versioned by git alongside the packages it deploys.

GATED ON OI-06: the base-OS step is unresolved — Ubuntu 24.04 arm64 on the
Pi Zero 2W has conflicting field reports (won't-boot vs boots-then-OOMs;
docs/research-log.md 2026-08-07). Nothing below is implemented until the
flash-and-boot measurement picks a path.

Planned phases (each with a verify step, each individually skippable):
  1. flash      Base OS image to SD (path chosen by OI-06).
  2. boot-cfg   config.txt/cmdline: dtoverlay=disable-bt (frees PL011 for the
                C1 on GPIO14/15 [verified]), enable I2C bus 1.
  3. mem        zram (decision D-03; 512 MB total), swap policy, verify with
                free/zramctl readback.
  4. ros        ros-jazzy-ros-base via apt (Noble arm64 is REP-2000 Tier 1)
                — feasibility on 512 MB is part of the OI-06 measurement.
  5. src        shallow clone of rasptank-ros2 only (the Pi is a deploy
                target, not a workspace — D-03) + source-build of
                sllidar_ros2 (not in rosdistro — research-log; OI-09).
  6. build      colcon build --packages-select rasptank_base rasptank_sensors
                rasptank_safety rasptank_bringup  (+ --symlink-install).
  7. units      install + enable systemd units from rasptank_bringup/systemd;
                verify: reboot, then confirm sensors publish and the deadman
                unit is active with NOTHING commanding motion.
  8. report     print what was measured at each verify step, tagged.

Update flow (same tool, --update): git pull, rebuild selected packages,
restart units. No image rebuild, no Docker (rejected — R-02).
"""


def main() -> None:
    raise SystemExit('provision_pi is a stub — gated on OI-06. See docstring.')


if __name__ == '__main__':
    main()
