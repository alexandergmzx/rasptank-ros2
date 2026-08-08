"""arm_bridge — STUB, design only. Runs on the Pi. Out of scope until after P4.

The single writer to the 3-DOF arm servos.

    sub  <ns>/arm/joint_cmd    sensor_msgs/JointState  (positions only)
    pub  <ns>/arm/joint_state  sensor_msgs/JointState  (commanded, open loop —
                               these servos have no feedback; the published
                               state is an echo of the command, and is labelled
                               as such in its frame of reference)
    srv  <ns>/arm/enable       std_srvs/SetBool        (the mapping interlock)
    hw   3 servos on the PCA9685 @ I2C 0x40 [channel map unverified — OI-11]

The arm is a MOVING lidar occluder when raised. Decision D-07
(docs/architecture.md §6): during mapping/localisation sessions arm motion is
INTERLOCKED (this node refuses commands while <ns>/arm/enable is false, and it
starts disabled) rather than permanently masking the arm's whole sweep envelope
out of the scan. The stowed-down pose is part of the static occlusion mask
measured in P1.
"""


def main() -> None:
    raise SystemExit(
        'rasptank_base.arm_bridge_node is a stub — not implemented. '
        'See the module docstring; the arm is out of scope until after P4.')
