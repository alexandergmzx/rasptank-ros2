"""arm_bridge — STUB, design only. Runs on the Pi. Out of scope until after P4.

The single writer to the arm servos. Shared contract logic lives in
rasptank_base.arm_model (interlock, shaping, mimic expansion) — this node,
when implemented, is that model plus a PCA9685 count writer.

    sub  <ns>/arm/joint_cmd    sensor_msgs/JointState  (positions only, radians)
    pub  <ns>/arm/joint_state  sensor_msgs/JointState  (commanded, open loop —
                               these servos have no feedback; the published
                               state is an echo of the command, and is labelled
                               as such in its frame of reference)
    srv  <ns>/arm/enable       std_srvs/SetBool        (the mapping interlock)
    hw   FIVE channels on the PCA9685 @ I2C 0x40, 50 Hz — corrected 2026-08-16
         from a false "3 servos" (the vendor code drives ch0 pan / ch1
         shoulder / ch2 elbow / ch3 gripper / ch4 camera tilt,
         Adeept_RaspTankPro server/webServer.py runtime singleServo() calls;
         its servoPosInit() initConfig IDs are OFFSET BY ONE from those —
         vendor inconsistency, runtime map treated as authoritative). Which
         PHYSICAL joint sits on which channel is [vendor source, unverified
         on hardware] — OI-11 arm half stays OPEN; the channel/count table
         belongs HERE and only here, never in the sim stack.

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
