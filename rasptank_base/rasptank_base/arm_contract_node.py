"""The arm contract's shared rclpy scaffolding — one node shape, three skins.

Subclasses: rasptank_sim.fake_arm (2d), rasptank_twin.twin_arm_agent
(isaac), and post-P4 the hardware arm_bridge. Each adds only its output
sink; the CONTRACT — topics, QoS, echo semantics, interlock — lives here and
in arm_model, so the backends stay indistinguishable to everything above the
seam (the fake_rasptank guarantee, extended to the arm):

    sub  <ns>/arm/joint_cmd    sensor_msgs/JointState  RELIABLE (positions, rad)
    pub  <ns>/arm/joint_state  sensor_msgs/JointState  RELIABLE — commanded
         echo, frame_id='commanded' (open loop: servos have no feedback);
         published on every accepted command plus a 5 Hz keepalive
    srv  <ns>/arm/enable       std_srvs/SetBool        starts DISABLED (D-07)

The shaper runs on a 50 Hz timer; subclasses receive each shaped step via
on_shaped(). Gate G6 checks contract parity across backends; G8 proves the
interlock clauses against ground truth.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

from rasptank_base.arm_model import ArmModel

STEP_HZ = 50.0
ECHO_KEEPALIVE_HZ = 5.0


class ArmContractNode(Node):

    def __init__(self, name, initial=None):
        super().__init__(name)
        self.model = ArmModel(initial=dict(initial or {}))
        self.pub_echo = self.create_publisher(JointState, 'arm/joint_state', 10)
        self.sub_cmd = self.create_subscription(
            JointState, 'arm/joint_cmd', self._on_cmd, 10)
        self.srv_enable = self.create_service(
            SetBool, 'arm/enable', self._on_enable)
        self._step_timer = self.create_timer(1.0 / STEP_HZ, self._on_step)
        self._echo_timer = self.create_timer(
            1.0 / ECHO_KEEPALIVE_HZ, self._publish_echo)
        self.get_logger().info(
            'arm contract up: joint_cmd/joint_state/enable — starts DISABLED '
            '(D-07 interlock)')

    # ---- contract ----------------------------------------------------
    def _on_cmd(self, msg):
        res = self.model.handle_command(list(msg.name), list(msg.position))
        if res.unknown_names:
            self.get_logger().warn(
                f'dropped unknown joints: {res.unknown_names}',
                throttle_duration_sec=5.0)
        if res.accepted:
            self._publish_echo()
        elif res.reason:
            self.get_logger().warn(
                f'command refused: {res.reason}', throttle_duration_sec=5.0)

    def _on_enable(self, request, response):
        enabled = self.model.handle_enable(request.data)
        response.success = True
        response.message = ('arm ENABLED' if enabled else
                            'arm DISABLED — frozen at current setpoint')
        self.get_logger().info(response.message)
        return response

    def _on_step(self):
        shaped = self.model.step(1.0 / STEP_HZ)
        self.on_shaped(shaped)

    def _publish_echo(self):
        names, pos = self.model.echo()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'commanded'   # open-loop honesty label
        msg.name = names
        msg.position = pos
        self.pub_echo.publish(msg)

    # ---- subclass sink -----------------------------------------------
    def on_shaped(self, shaped):
        """Called at STEP_HZ with the shaped setpoint dict. Subclasses feed
        their sink: the 2d truth topic, the isaac servo_target seam, or the
        PCA9685."""
        raise NotImplementedError


def load_stow_pose():
    """The stow configuration from rasptank_description's share — the pose
    every frontend starts at, matching the twin USD's authored drive
    targets."""
    import os

    import yaml
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('rasptank_description')
    with open(os.path.join(share, 'config', 'arm_poses.yaml')) as f:
        return yaml.safe_load(f)['stow']


def spin(node_cls):
    rclpy.init()
    node = node_cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
