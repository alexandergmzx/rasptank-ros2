"""twin_arm_agent — the Isaac backend's arm seam (system python, rclpy).

Owns the CONTRACT (rasptank_base.arm_contract_node: joint_cmd / joint_state
echo / enable interlock) so the twin runner never handles services or
contract semantics — no rclpy inside Isaac python, the same split as
twin_scan_conditioner. The gated, shaped target crosses to the runner on a
SIM-INTERNAL seam:

    pub <ns>/arm/servo_target  sensor_msgs/JointState  RELIABLE, 50 Hz

positions in ARM_TARGET_ORDER — a FIXED fully-populated order (mimic jaw
expanded in software), which the runner maps by position so it never depends
on OmniGraph's jointNames output. Anything on servo_target is BY DEFINITION
post-interlock: the runner applies it without judgment, exactly as the
motor path trusts <ns>/cmd_vel after the governor.

Ground truth flows the other way: the RUNNER publishes
<ns>/sim/arm_ground_truth from the physics articulation (wheel joints
included — instruments select by name).
"""
from sensor_msgs.msg import JointState

from rasptank_base.arm_contract_node import (
    ArmContractNode, load_stow_pose, spin,
)
from rasptank_base.arm_model import (
    JOINT_ORDER, MIMIC_JOINT, MIMIC_MULTIPLIER, MIMIC_SOURCE,
)

# The wire order of servo_target — mirrored verbatim in
# tools/rasptank_twin_runner.py (ARM_TARGET_ORDER there); change both or
# neither.
ARM_TARGET_ORDER = JOINT_ORDER + [MIMIC_JOINT]


class TwinArmAgent(ArmContractNode):

    def __init__(self):
        super().__init__('twin_arm_agent', initial=load_stow_pose())
        self.pub_target = self.create_publisher(
            JointState, 'arm/servo_target', 10)

    def on_shaped(self, shaped):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_TARGET_ORDER)
        msg.position = [
            MIMIC_MULTIPLIER * shaped[MIMIC_SOURCE] if n == MIMIC_JOINT
            else shaped[n]
            for n in ARM_TARGET_ORDER
        ]
        self.pub_target.publish(msg)


def main():
    spin(TwinArmAgent)
