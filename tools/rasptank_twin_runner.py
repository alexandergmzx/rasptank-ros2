#!/usr/bin/env python3
"""Drive the RaspTank twin and publish the robot2 onboard contract. Isaac python.

    ~/isaac/env_isaaclab/bin/python tools/rasptank_twin_runner.py --ros
    ~/isaac/env_isaaclab/bin/python tools/rasptank_twin_runner.py --test slip

THE SEAM (same as rasptank_sim, D-05 intact): this replaces the Pi's onboard
hardware layer — publishes robot2/scan + robot2/scan_filtered + robot2/imu +
robot2/sim/ground_truth + robot2/sim/arm_ground_truth, subscribes
robot2/cmd_vel and robot2/arm/servo_target, and publishes NO ODOMETRY: the
robot has none, so neither do its stand-ins.

REUSE, recorded: imports from yahboomcar-ros2/tools (fleet sibling layout):
`LIDAR_MSGS_PER_RENDER_SECOND` and the whole render-pacing design from
sim_runner.py (closed-loop on a system-python `_scan_rate_probe.py
--topic /robot2/scan` — the probe gained --topic this session), and the
OmniGraph bridge STRUCTURE. The graph itself is written here, not shared:
the two robots' topic sets genuinely differ (yahboom publishes encoder
odometry and battery; rasptank must publish neither), and parameterizing a
topic set away would leave both unreadable. The RTX-lidar traps live once,
in build_arena.author_lidar, used by build_rasptank_arena.py.

scan_filtered: produced by rasptank_twin's twin_scan_conditioner (system
python), which normalizes Isaac's FlatScan encoding to the fleet contract. With the occlusion mask still numberless (OI-02), filtered==raw —
exactly like the 2D sim with empty sectors; when P1 fills the mask, the
real laser_filters chain takes this topic over.

WHEELS: 4/side velocity-driven, effective rolling radius 0.050 m — the
geometric 0.025 m times the SAME ~2x joint-velocity units factor Alex
measured and documented on the yahboomcar twin (WHEEL_R note in
sim_runner.py). Reproduced here on a fresh primitive-wheel robot: commanded
0.2 m/s through the geometric radius yielded 0.399 m/s ground truth
[measured, build_rasptank_arena.py forward gate: 0.797 m in 2 s]. That is
independent evidence for the units/convention hypothesis; research-log.

COMMAND LATCHING (G2): the last cmd_vel is held forever — only an explicit
zero stops the twin, the conservative motor-layer model both rasptank
backends share until P0 measures the real bridge.

THE ARM (rebuild 2026-08-16; supersedes the ArmSweep visual proxy and its
--animate-arm flag): the URDF's real articulated joints carry position
drives (authored at import/arena build, stow-targeted). twin_arm_agent
(system python) owns the CONTRACT — joint_cmd / joint_state echo / enable
interlock — and republishes the gated, shaped target on the sim-internal
seam robot2/arm/servo_target as a JointState whose positions are in
ARM_TARGET_ORDER (fixed, fully-populated, mimic jaw expanded; mirrored
verbatim from twin_arm_agent.py — change both or neither). This runner
applies it WITHOUT judgment — anything on servo_target is by definition
post-interlock, the same trust the motor path places in cmd_vel below the
governor — and publishes robot2/sim/arm_ground_truth from the physics
articulation (ALL joints incl. wheels; instruments select by name). The
occlusion consequence is free: the RTX lidar raycasts the real arm's render
geometry, so a raised arm occludes the scan because it is geometry, not
because anything models occlusion.
"""
import argparse
import math
import os
import subprocess
import sys
import tempfile
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
YAH_TOOLS = os.path.abspath(os.path.join(REPO, '..', 'yahboomcar-ros2', 'tools'))
sys.path.insert(0, YAH_TOOLS)

_ARENA_DEFAULT = os.path.join(REPO, 'rasptank_twin', 'usd', 'arena_rasptank.usd')
_env = os.environ.get('RASPTANK_ARENA_USD')
if _env:
    ARENA_USD = _env if os.path.isabs(_env) else os.path.join(os.path.dirname(_ARENA_DEFAULT), _env)
else:
    ARENA_USD = _ARENA_DEFAULT
ROBOT_PRIM = '/World/Robot'
NS = 'robot2'

SCAN_HZ = 10.0            # C1 [vendor claim]
IMU_HZ = 60.0            # physics-rate bound: the impulse publisher cannot
#                           outrun the 60 Hz loop; 60 sits inside the 50-100 Hz
#                           contract band and is declared, not fudged
TRUTH_HZ = 50.0
ARM_TRUTH_HZ = 20.0

# servo_target wire order — mirrored verbatim from
# rasptank_twin/twin_arm_agent.py; change both or neither.
ARM_TARGET_ORDER = ['arm_base_joint', 'shoulder_joint', 'elbow_joint',
                    'gripper_joint', 'camera_tilt_joint', 'gripper_mimic_joint']
ARM_POSES_YAML = os.path.join(
    REPO, 'rasptank_description', 'config', 'arm_poses.yaml')


def load_stow():
    import yaml
    with open(ARM_POSES_YAML) as f:
        stow = yaml.safe_load(f)['stow']
    stow['gripper_mimic_joint'] = -1.0 * stow.get('gripper_joint', 0.0)
    return stow
WHEEL_R_EFF = 0.050       # [measured in-sim, see module docstring]
LY = 0.082                # [estimate, twin xacro]
MAX_SPEED, MAX_YAW = 0.5, 2.0     # [estimate] — same caps as rasptank_sim
GRAVITY, ACCEL_NOISE = 9.81, 0.02   # [estimate], rasptank_sim.physics values
GYRO_BIAS, GYRO_NOISE = 0.02, 0.005  # [estimate]


class TwinSim:
    def __init__(self, app, gui):
        self.app = app
        import omni.usd
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from pxr import Usd, UsdGeom, UsdPhysics
        self._Action = ArticulationAction
        omni.usd.get_context().open_stage(ARENA_USD)
        app.update()
        self.stage = omni.usd.get_context().get_stage()
        self.sim = SimulationContext()
        self.sim.initialize_physics()
        self.sim.play()
        for _ in range(60):
            self.sim.step(render=False)
            app.update()
        self.base = None
        for prim in Usd.PrimRange(self.stage.GetPrimAtPath(ROBOT_PRIM)):
            if prim.GetName() == 'base_link' and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                self.base = prim
                break
        if self.base is None:
            raise RuntimeError('no base_link rigid body — rebuild the arena')
        self.art = SingleArticulation(str(self.base.GetPath()))
        self.art.initialize()
        self.dof = list(self.art.dof_names or [])
        # Partition ONCE: wheels are velocity-driven, arm joints are
        # position-driven — the pre-rebuild drive() assigned a track velocity
        # to EVERY dof by name pattern, which would fight the arm drives.
        import numpy as np
        self.wheel_idx = np.array(
            [i for i, n in enumerate(self.dof) if n.startswith('wheel_')])
        self.arm_idx = np.array(
            [self.dof.index(n) for n in ARM_TARGET_ORDER if n in self.dof])
        if len(self.arm_idx) != len(ARM_TARGET_ORDER):
            missing = [n for n in ARM_TARGET_ORDER if n not in self.dof]
            raise RuntimeError(f'arm dofs missing from articulation: {missing} '
                               '— stale USD? (usd/README.md rebuild mandate)')
        # Belt-and-braces stow init (the USD drives already target stow).
        stow = load_stow()
        self.art.set_joint_positions(
            np.array([stow[n] for n in ARM_TARGET_ORDER]), joint_indices=self.arm_idx)
        self._np = np
        self._UsdGeom = UsdGeom
        self.xf = UsdGeom.XformCache()

    def pose(self):
        self.xf.Clear()
        m = self.xf.GetLocalToWorldTransform(self.base)
        t = m.ExtractTranslation()
        r = m.ExtractRotationMatrix()
        return float(t[0]), float(t[1]), math.atan2(r[0][1], r[0][0])

    def drive(self, vx, wz):
        """Differential IK across the wheel array — WHEEL indices only (arm
        joints are position-driven). Signs verified by the builder's forward
        gate (+vel -> +x); +wz CCW means right side faster."""
        np = self._np
        vx = max(-MAX_SPEED, min(MAX_SPEED, vx))
        wz = max(-MAX_YAW, min(MAX_YAW, wz))
        left = (vx - wz * LY) / WHEEL_R_EFF
        right = (vx + wz * LY) / WHEEL_R_EFF
        vel = np.array([left if '_l_' in self.dof[i] else right
                        for i in self.wheel_idx])
        self.art.apply_action(self._Action(joint_velocities=vel,
                                           joint_indices=self.wheel_idx))

    def set_arm_targets(self, positions):
        """positions in ARM_TARGET_ORDER (the servo_target wire order) ->
        position-drive targets. Trust boundary: servo_target is
        post-interlock by definition (twin_arm_agent gates it)."""
        self.art.apply_action(self._Action(
            joint_positions=self._np.array(positions, dtype=float),
            joint_indices=self.arm_idx))

    def joint_state(self):
        """(names, positions) of every articulation dof — the physics truth
        behind sim/arm_ground_truth (wheels included; select by name)."""
        q = self.art.get_joint_positions()
        return list(self.dof), [float(v) for v in q]

    def dt(self):
        try:
            return float(self.sim.get_physics_dt())
        except Exception:
            return 1.0 / 60.0


class Bridge:
    """robot2 onboard contract via isaacsim.ros2.bridge. NO odometry (D-05)."""

    def __init__(self, sim, domain, say):
        self.sim, self.say = sim, say
        import omni.graph.core as og
        import omni.replicator.core as rep
        from pxr import Usd
        self.og = og
        lidar = None
        for prim in Usd.PrimRange(sim.stage.GetPrimAtPath(ROBOT_PRIM)):
            if prim.GetTypeName() == 'OmniLidar':
                lidar = prim
                break
        if lidar is None:
            raise RuntimeError('no OmniLidar — rebuild with build_rasptank_arena.py')
        rp = rep.create.render_product(str(lidar.GetPath()), [1, 1],
                                       name='RasptankLidarRP')
        rp_path = rp.path if hasattr(rp, 'path') else str(rp)
        keys = og.Controller.Keys
        og.Controller.edit(
            {'graph_path': '/World/ROS', 'evaluator_name': 'execution'},
            {
                keys.CREATE_NODES: [
                    ('Tick', 'omni.graph.action.OnPlaybackTick'),
                    ('Ctx', 'isaacsim.ros2.bridge.ROS2Context'),
                    ('Scan', 'isaacsim.ros2.bridge.ROS2RtxLidarHelper'),
                    ('CmdVel', 'isaacsim.ros2.bridge.ROS2SubscribeTwist'),
                    ('ImuTick', 'omni.graph.action.OnImpulseEvent'),
                    ('Imu', 'isaacsim.ros2.bridge.ROS2PublishImu'),
                    ('TruthTick', 'omni.graph.action.OnImpulseEvent'),
                    ('Truth', 'isaacsim.ros2.bridge.ROS2PublishOdometry'),
                    ('ArmCmd', 'isaacsim.ros2.bridge.ROS2SubscribeJointState'),
                    ('ArmTruthTick', 'omni.graph.action.OnImpulseEvent'),
                    ('ArmTruth', 'isaacsim.ros2.bridge.ROS2PublishJointState'),
                ],
                keys.SET_VALUES: [
                    ('Ctx.inputs:domain_id', int(domain)),
                    ('Scan.inputs:topicName', f'{NS}/scan'),
                    ('Scan.inputs:frameId', f'{NS}/laser_frame'),
                    ('Scan.inputs:type', 'laser_scan'),
                    ('Scan.inputs:renderProductPath', rp_path),
                    ('Scan.inputs:useSystemTime', True),
                    # BEST_EFFORT sensor QoS — a RELIABLE publisher here would
                    # make the backends distinguishable to a RELIABLE
                    # subscriber (starves on 2D, works on twin): G1's point.
                    ('Scan.inputs:qosProfile', '{"history":"keepLast","depth":5,"reliability":"bestEffort","durability":"volatile","deadline":0.0,"lifespan":0.0,"liveliness":"systemDefault","leaseDuration":0.0}'),
                    ('CmdVel.inputs:topicName', f'{NS}/cmd_vel'),
                    ('Imu.inputs:topicName', f'{NS}/imu'),
                    ('Imu.inputs:frameId', f'{NS}/imu_frame'),
                    # MPU6050: no magnetometer, no orientation (D-06).
                    ('Imu.inputs:publishOrientation', False),
                    ('Imu.inputs:publishAngularVelocity', True),
                    ('Imu.inputs:publishLinearAcceleration', True),
                    ('Imu.inputs:qosProfile', '{"history":"keepLast","depth":5,"reliability":"bestEffort","durability":"volatile","deadline":0.0,"lifespan":0.0,"liveliness":"systemDefault","leaseDuration":0.0}'),
                    ('Truth.inputs:topicName', f'{NS}/sim/ground_truth'),
                    ('Truth.inputs:odomFrameId', 'map'),
                    ('Truth.inputs:chassisFrameId', f'{NS}/base_footprint_truth'),
                    # Sim-internal arm seam: post-interlock shaped targets
                    # from twin_arm_agent (ARM_TARGET_ORDER wire order).
                    ('ArmCmd.inputs:topicName', f'{NS}/arm/servo_target'),
                    # Physics truth for G7/G8 (all dofs incl. wheels;
                    # instruments select by name). Never crosses the seam.
                    ('ArmTruth.inputs:topicName', f'{NS}/sim/arm_ground_truth'),
                ],
                keys.CONNECT: [
                    ('Tick.outputs:tick', 'Scan.inputs:execIn'),
                    ('Tick.outputs:tick', 'CmdVel.inputs:execIn'),
                    ('Tick.outputs:tick', 'ArmCmd.inputs:execIn'),
                    ('ImuTick.outputs:execOut', 'Imu.inputs:execIn'),
                    ('TruthTick.outputs:execOut', 'Truth.inputs:execIn'),
                    ('ArmTruthTick.outputs:execOut', 'ArmTruth.inputs:execIn'),
                    ('Ctx.outputs:context', 'Scan.inputs:context'),
                    ('Ctx.outputs:context', 'CmdVel.inputs:context'),
                    ('Ctx.outputs:context', 'Imu.inputs:context'),
                    ('Ctx.outputs:context', 'Truth.inputs:context'),
                    ('Ctx.outputs:context', 'ArmCmd.inputs:context'),
                    ('Ctx.outputs:context', 'ArmTruth.inputs:context'),
                ],
            })
        # ArmTruth reads the articulation directly via its targetPrim
        # relationship; set it robustly across bridge builds (string token
        # vs Sdf.Path-list APIs both exist in the wild).
        art_path = str(sim.base.GetPath())
        try:
            og.Controller.set(
                og.Controller.attribute('/World/ROS/ArmTruth.inputs:targetPrim'),
                art_path)
        except Exception:
            from usdrt import Sdf as RtSdf
            og.Controller.set(
                og.Controller.attribute('/World/ROS/ArmTruth.inputs:targetPrim'),
                [RtSdf.Path(art_path)])
        import numpy as np
        self.rng = np.random.default_rng(5)
        self._counts = {'imu': 0, 'truth': 0, 'arm_truth': 0}
        self._prev_yaw = sim.pose()[2]
        self._prev_t = 0.0
        self._prev_truth = None      # (t, x, y, yaw) for truth twist
        say(f'  bridge up: {NS}/scan(+_filtered) {SCAN_HZ:.0f} Hz, '
            f'{NS}/imu {IMU_HZ:.0f} Hz, truth {TRUTH_HZ:.0f} Hz, NO odometry (D-05)')

    def _due(self, key, t, hz):
        # Phase accumulator, from sim_runner.RosBridge._due — average-exact rates.
        if self._counts[key] < int(t * hz):
            self._counts[key] += 1
            return True
        return False

    def _stamp(self, node):
        self.og.Controller.set(
            self.og.Controller.attribute(f'/World/ROS/{node}.inputs:timeStamp'),
            float(time.time()))

    def _fire(self, node):
        self.og.Controller.set(
            self.og.Controller.attribute(f'/World/ROS/{node}.state:enableImpulse'),
            True)

    def read_cmd_vel(self):
        lin = self.og.Controller.get(
            self.og.Controller.attribute('/World/ROS/CmdVel.outputs:linearVelocity'))
        ang = self.og.Controller.get(
            self.og.Controller.attribute('/World/ROS/CmdVel.outputs:angularVelocity'))
        return float(lin[0]), float(ang[2])   # vy discarded: tracks cannot strafe

    def read_arm_target(self):
        """Latest servo_target positions (ARM_TARGET_ORDER), or None before
        the first message / on a malformed length."""
        try:
            pos = self.og.Controller.get(self.og.Controller.attribute(
                '/World/ROS/ArmCmd.outputs:positionCommand'))
        except Exception:
            return None
        if pos is None or len(pos) != len(ARM_TARGET_ORDER):
            return None
        return [float(v) for v in pos]

    def publish(self, t):
        og = self.og
        x, y, yaw = self.sim.pose()
        body_w = (math.atan2(math.sin(yaw - self._prev_yaw),
                             math.cos(yaw - self._prev_yaw))
                  / max(1e-6, t - self._prev_t))
        self._prev_yaw, self._prev_t = yaw, t

        if self._due('imu', t, IMU_HZ):
            og.Controller.set(
                og.Controller.attribute('/World/ROS/Imu.inputs:angularVelocity'),
                [float(self.rng.normal(0, GYRO_NOISE)),
                 float(self.rng.normal(0, GYRO_NOISE)),
                 float(body_w + GYRO_BIAS + self.rng.normal(0, GYRO_NOISE))])
            og.Controller.set(
                og.Controller.attribute('/World/ROS/Imu.inputs:linearAcceleration'),
                [float(self.rng.normal(0, ACCEL_NOISE)),
                 float(self.rng.normal(0, ACCEL_NOISE)),
                 float(self.rng.normal(GRAVITY, ACCEL_NOISE))])
            self._stamp('Imu')
            self._fire('ImuTick')

        if self._due('truth', t, TRUTH_HZ):
            og.Controller.set(og.Controller.attribute('/World/ROS/Truth.inputs:position'),
                              [x, y, 0.0])
            og.Controller.set(
                og.Controller.attribute('/World/ROS/Truth.inputs:orientation'),
                [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])
            # Truth TWIST from pose deltas: the failsafe suite's motion witness
            # reads it (the 2D sim publishes it too; a twist-less truth made
            # every twin look permanently at rest to the G2 attach run).
            if self._prev_truth is not None:
                pt, px, py, pyaw = self._prev_truth
                dtt = max(1e-6, t - pt)
                sp = math.hypot(x - px, y - py) / dtt
                heading = math.atan2(y - py, x - px)
                if sp > 1e-6 and math.cos(heading - yaw) < 0:
                    sp = -sp
                wz_t = (math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
                        / dtt)
                og.Controller.set(
                    og.Controller.attribute('/World/ROS/Truth.inputs:linearVelocity'),
                    [sp, 0.0, 0.0])
                og.Controller.set(
                    og.Controller.attribute('/World/ROS/Truth.inputs:angularVelocity'),
                    [0.0, 0.0, wz_t])
            self._prev_truth = (t, x, y, yaw)
            self._stamp('Truth')
            self._fire('TruthTick')

        if self._due('arm_truth', t, ARM_TRUTH_HZ):
            # ArmTruth reads the articulation itself (targetPrim); we only
            # stamp and tick it.
            self._stamp('ArmTruth')
            self._fire('ArmTruthTick')


def run_ros(sim, app, args, say):
    from sim_runner import LIDAR_MSGS_PER_RENDER_SECOND   # reuse: last-measured constant
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    bridge = Bridge(sim, domain, say)
    say('  arm: articulated (position drives at stow); servo_target seam '
        'live, truth on sim/arm_ground_truth')

    dt = sim.dt()
    try:
        rdt = float(sim.sim.get_rendering_dt())
    except Exception:
        rdt = dt
    render_hz = SCAN_HZ / (LIDAR_MSGS_PER_RENDER_SECOND * max(rdt, 1e-6))
    rate_file = os.path.join(tempfile.gettempdir(), f'r2scan_rate_{os.getpid()}.txt')
    probe = subprocess.Popen(
        ['bash', '-c',
         'source /opt/ros/jazzy/setup.bash 2>/dev/null && '
         f'exec python3 {YAH_TOOLS}/_scan_rate_probe.py --out {rate_file} '
         f'--topic /{NS}/scan'],
        env=dict(os.environ), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    say(f'  scan-rate probe pid {probe.pid}; initial render pacing {render_hz:.1f}/s '
        f'(calibrated constant — sim_runner.py owns the caveat)')
    say('  NO COMMAND WATCHDOG: last cmd_vel held indefinitely (conservative model)')

    t0 = time.time()
    sim_t, last_render, last_trim = 0.0, 0.0, time.time()
    try:
        while True:
            t = time.time() - t0
            vx, wz = bridge.read_cmd_vel()
            sim.drive(vx, wz)
            target = bridge.read_arm_target()
            if target is not None:
                sim.set_arm_targets(target)
            wall = time.time()
            render = (wall - last_render) >= (1.0 / render_hz)
            if render:
                last_render = wall
            sim.sim.step(render=render)
            sim.app.update()
            sim_t += dt
            bridge.publish(t)
            ahead = sim_t - (time.time() - t0)
            if ahead > 0:
                time.sleep(ahead)
            # Closed loop on the probe's measured rate (sim_runner's design).
            now = time.time()
            trim_period = 5.0 if t < 30.0 else 10.0
            blend = 1.0 if t < 30.0 else 0.5
            if now - last_trim >= trim_period and t > 5.0:
                last_trim = now
                try:
                    with open(rate_file) as f:
                        hz_s, _n, ts_s = f.read().split()
                    measured, ts = float(hz_s), float(ts_s)
                    if now - ts < 12.0 and 2.0 < measured < 100.0:
                        new_hz = render_hz * (SCAN_HZ / measured)
                        render_hz = max(2.0, min(40.0,
                                                 (1 - blend) * render_hz + blend * new_hz))
                except (OSError, ValueError):
                    pass
    finally:
        probe.terminate()


def t_slip(sim, say):
    """G5: commanded vs ground-truth displacement, straight and pivot."""
    x0, y0, yaw0 = sim.pose()
    dt = sim.dt()
    steps = int(5.0 / dt)
    sim.drive(0.2, 0.0)
    for _ in range(steps):
        sim.sim.step(render=False)
        sim.app.update()
    x1, y1, yaw1 = sim.pose()
    straight = math.hypot(x1 - x0, y1 - y0)
    say(f'G5 straight: commanded 1.000 m (0.2 m/s x 5 s) -> truth {straight:.3f} m '
        f'({straight/1.0:.1%}) [measured in sim; estimate models — P3 calibrates]')
    sim.drive(0.0, 0.0)
    for _ in range(int(1.0 / dt)):
        sim.sim.step(render=False)
        sim.app.update()
    _, _, yawa = sim.pose()
    sim.drive(0.0, 1.0)
    # Integrate UNWRAPPED yaw: a wrapped endpoint cannot distinguish 1.6 rad
    # of turn from 4.7 — the first version of this gate made that mistake.
    total, prev = 0.0, yawa
    for i in range(steps):
        sim.sim.step(render=False)
        sim.app.update()
        if i % 6 == 0:
            _, _, yc = sim.pose()
            total += abs(math.atan2(math.sin(yc - prev), math.cos(yc - prev)))
            prev = yc
    say(f'G5 pivot: commanded 5.000 rad (1.0 rad/s x 5 s) -> truth {total:.3f} rad '
        f'({total/5.0:.1%}) — skid-steer yaw IS slip; yahboom precedent YAW_GAIN '
        f'0.585 [measured in sim; estimate models — P3 calibrates]')
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ros', action='store_true')
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--test', choices=['slip'], default=None)
    args = ap.parse_args()

    def say(m=''):
        print(m, flush=True)

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not args.gui})
    try:
        sim = TwinSim(app, args.gui)
        say(f'twin up: {len(sim.wheel_idx)} wheel + {len(sim.arm_idx)} arm '
            f'dofs, arena {ARENA_USD}')
        if args.test == 'slip':
            return t_slip(sim, say)
        if args.ros:
            # Enable the bridge BEFORE building the graph — the node types do
            # not exist until the extension loads (sim_runner.py's rule; the
            # unrecognized-ROS2Context error confirmed it here 2026-08-08).
            from isaacsim.core.utils.extensions import enable_extension
            for ext in ('isaacsim.ros2.bridge', 'isaacsim.sensors.rtx',
                        'isaacsim.core.nodes', 'omni.graph.action',
                        'omni.replicator.core'):
                enable_extension(ext)
            for _ in range(5):
                app.update()
            run_ros(sim, app, args, say)
        return 0
    except KeyboardInterrupt:
        return 0
    except Exception:
        # Print BEFORE app.close(): fastShutdown hard-exits the process inside
        # close(), so an uncaught exception would vanish without a traceback
        # [observed 2026-08-08 — 1.2 s silent shutdown, no error anywhere].
        import traceback
        traceback.print_exc()
        return 1
    finally:
        app.close()


if __name__ == '__main__':
    sys.exit(main())
