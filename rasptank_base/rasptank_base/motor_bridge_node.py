"""motor_bridge — STUB, design only. Runs on the Pi.

The single writer to the drive motors.

    sub  <ns>/cmd_vel   geometry_msgs/Twist   (governed output of rasptank_safety)
    hw   drive motors via HAT H-bridge on GPIO 4/17/26/21/27/18
         [pin numbers: frozen vendor fork Adeept_RaspTankPro, the pin-map source
          of truth; per-pin roles (direction vs PWM, left vs right) still to be
          confirmed against it — OI-11]

Design constraints (rasptank-ros2/CLAUDE.md):
- Tracked skid-steer, open loop: (v, wz) -> left/right track effort. There are
  NO encoders — this node publishes NO odometry, NO wheel joint states for
  state estimation, and never will (decision D-05).
- Publishes an explicit zero to the motors in its `finally` block and on
  SIGINT/SIGTERM, in the MicroROS `_cmd_vel_safety.py` spirit. The deadman
  (rasptank_safety) covers the SIGKILL case.
- Effort->speed calibration is a P2 measurement; until then the mapping is
  declared [estimate] in its parameters.
- Lateral (strafe) commands are impossible for this chassis and are dropped,
  loudly, once — not silently.

Parameters (planned): max_effort, deadband, left/right trim [all estimate until
P2 calibration].
"""


def main() -> None:
    raise SystemExit(
        'rasptank_base.motor_bridge_node is a stub — not implemented. '
        'See the module docstring for the design, and docs/research-plan.md P0.')
