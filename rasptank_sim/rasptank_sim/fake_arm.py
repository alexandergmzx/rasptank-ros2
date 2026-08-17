"""fake_arm — the 2d backend's arm seam. Contract identical to the twin and
the future Pi bridge (rasptank_base.arm_contract_node owns it); the arm here
is KINEMATIC: the shaped setpoint IS the ground truth, published on
<ns>/sim/arm_ground_truth for G8's refuse-motion proof.

ACCEPTED FIDELITY GAP, declared: the 2d backend does NOT modulate scan
occlusion with arm pose — its raw-scan occluders mirror scan_mask.yaml (a
model of the MASK, not of geometry; robot2_sim_bringup_launch.py
mask_sectors_deg), so an arm-pose-dependent occluder here would be the model
testing itself. The split G3 established stands: 2d owns contract/stack
parity, isaac owns occlusion emergence (gates G9/G10).
"""
from sensor_msgs.msg import JointState

from rasptank_base.arm_contract_node import (
    ArmContractNode, load_stow_pose, spin,
)

TRUTH_HZ_DIVIDER = 2   # 50 Hz shaper -> 25 Hz truth (plenty for G8)


class FakeArm(ArmContractNode):

    def __init__(self):
        super().__init__('fake_arm', initial=load_stow_pose())
        self.pub_truth = self.create_publisher(
            JointState, 'sim/arm_ground_truth', 10)
        self._tick = 0

    def on_shaped(self, shaped):
        self._tick += 1
        if self._tick % TRUTH_HZ_DIVIDER:
            return
        names, pos = self.model.echo()   # kinematic: truth == shaped (+mimic)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = names
        msg.position = pos
        self.pub_truth.publish(msg)


def main():
    spin(FakeArm)
