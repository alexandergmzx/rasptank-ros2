#!/usr/bin/env python3
"""Build the RaspTank twin arena: room + robot + C1 RTX lidar. Isaac python.

    ~/isaac/env_isaaclab/bin/python tools/build_rasptank_arena.py
    ~/isaac/env_isaaclab/bin/python tools/build_rasptank_arena.py --gui

REUSE (the fleet's depend-don't-copy rule, recorded): `author_lidar` is
IMPORTED from yahboomcar-ros2/tools/build_arena.py — parameterized this
session with backward-compatible kwargs — so the RTX-lidar trap handling
(unknown-config silent 3D fallback, 1-based channelId, zero-elevation
FlatScan requirement, full readback verification) exists exactly once in
the fleet. The ROOM authoring is written here minimally because Alex's room
lives inline in build_arena.main(); extracting it mid-session risked the
yahboom builder — recorded as the pending second-copy for the OI-19
extraction threshold.

The room mirrors rasptank_sim's 2D arena (4x4 m, boxes at (1.1,0.9) and
(-0.9,-1.2), world.py) so cross-backend comparisons look at the same room.

C1 shape [vendor claim, same table the 2D sim uses]: 500 beams, 10 Hz,
0.05-12 m -> reportRate 5000/s, which is the C1's stated sample rate.

The verify pass drives the robot forward for one second and requires +x
displacement — the SIGN GATE against rasptank_base's cmd_vel semantics
(+x forward). A twin with silently mirrored wheels fails here, not in G5.
"""
import argparse
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Layout-aware path to the sibling repo's tools (fleet layout: both under src/).
YAH_TOOLS = os.path.abspath(os.path.join(REPO, '..', 'yahboomcar-ros2', 'tools'))
if not os.path.isdir(YAH_TOOLS):
    sys.exit(f'yahboomcar-ros2 tools not found at {YAH_TOOLS} — fleet layout required')
sys.path.insert(0, YAH_TOOLS)

USD_DIR = os.path.join(REPO, 'rasptank_twin', 'usd')
ROBOT_USD = os.path.join(USD_DIR, 'rasptank', 'rasptank.usd')
ARENA_USD = os.path.join(USD_DIR, 'arena_rasptank.usd')
ROBOT_PRIM = '/World/Robot'

# C1 contract [vendor claim] — the same figures rasptank_sim publishes.
C1_BEAMS, C1_HZ = 500, 10
C1_RANGE = (0.05, 12.0)
# laser_frame offset from base_link, from rasptank_description. z: the scan
# plane is 0.10 m above GROUND [measured, hand tape 2026-08-11] = 0.05 rel
# base_link (ride height 0.05 [estimate]) — the rebuild's frame-conflation
# fix; the pre-rebuild 0.10-rel value put the plane 0.15 m above the floor.
# x=0.08 stays [estimate] (P1 measures; ADR 0027's degenerate axis).
C1_XYZ = (0.08, 0.0, 0.05)

WHEELS = [f'wheel_{s}_{i}_joint' for s in 'lr' for i in range(1, 5)]
WHEEL_R, LY = 0.025, 0.082          # [estimate], matches the twin xacro

# The arm joints the rebuild articulates (description arm.xacro). The mimic
# jaw imports as a plain revolute (Isaac's importer has no <mimic>); it gets
# the mirrored target here and the runner mirrors it live.
ARM_JOINTS = ['arm_base_joint', 'shoulder_joint', 'elbow_joint',
              'gripper_joint', 'gripper_mimic_joint', 'camera_tilt_joint']
ARM_POSES_YAML = os.path.join(
    REPO, 'rasptank_description', 'config', 'arm_poses.yaml')
# Position-drive gains [estimate — sim-tuning values, never servo claims;
# a post-P4 bench step-response replaces them with [measured] fits]. USD
# angular drives speak DEGREES.
ARM_DRIVE_STIFFNESS = 1000.0
ARM_DRIVE_DAMPING = 100.0


def load_stow():
    """Stow targets from arm_poses.yaml, mimic expanded. Radians in, and the
    caller converts to degrees at the USD boundary."""
    import yaml
    with open(ARM_POSES_YAML) as f:
        stow = yaml.safe_load(f)['stow']
    stow = dict(stow)
    stow['gripper_mimic_joint'] = -1.0 * stow.get('gripper_joint', 0.0)
    return stow


def author_arm_drives(stage, robot_root, UsdPhysics, say):
    """Post-pass: the importer only supports ONE global drive type (velocity,
    for the wheels), so the arm joints' position drives are authored here —
    stiffness>0 = position mode, targetPosition = STOW so a bare arena
    settles at stow and G3'/G10 run without any runner motion. Returns the
    number of arm joints found; the caller gates on it."""
    from pxr import Usd
    stow = load_stow()
    found = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_root)):
        name = prim.GetName()
        if name not in ARM_JOINTS:
            continue
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            say(f'  arm drive SKIP {name}: not a revolute joint prim')
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
        drive.CreateTypeAttr('force')
        drive.CreateStiffnessAttr(ARM_DRIVE_STIFFNESS)
        drive.CreateDampingAttr(ARM_DRIVE_DAMPING)
        drive.CreateTargetPositionAttr(math.degrees(stow.get(name, 0.0)))
        found += 1
        say(f'  arm drive: {name} position mode, target '
            f'{math.degrees(stow.get(name, 0.0)):+.1f} deg (stow)')
    return found


def main():
    global ROBOT_USD, ARENA_USD
    ap = argparse.ArgumentParser()
    ap.add_argument('--size', type=float, default=4.0)
    ap.add_argument('--wall-height', type=float, default=0.4)
    ap.add_argument('--friction', type=float, default=0.6)
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--no-verify', dest='verify', action='store_false', default=True)
    ap.add_argument('--robot-usd', default=ROBOT_USD,
                    help='robot asset to reference (G10 builds the '
                         'chassis_visual:=primitive variant side by side)')
    ap.add_argument('--arena-out', default=ARENA_USD,
                    help='arena output path (G10 keeps both; the runner picks '
                         'via RASPTANK_ARENA_USD)')
    args = ap.parse_args()
    # AddReference on the in-memory stage cannot resolve relative asset
    # paths (anonymous root layer) — absolutize whatever the CLI gave us.
    ROBOT_USD, ARENA_USD = os.path.abspath(args.robot_usd), os.path.abspath(args.arena_out)

    if not os.path.exists(ROBOT_USD):
        sys.exit(f'robot USD missing: {ROBOT_USD}\n  run urdf_to_usd.py first '
                 '(see rasptank_twin/usd/README.md)')

    report_path = os.path.join(USD_DIR, 'arena_report.txt')
    lines = []

    def say(m=''):
        print(m, flush=True)
        lines.append(str(m))

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not args.gui})
    code = 1
    try:
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        world = UsdGeom.Xform.Define(stage, '/World')
        stage.SetDefaultPrim(world.GetPrim())
        scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
        scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr().Set(9.81)

        phys = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/Floor')
        pm = UsdPhysics.MaterialAPI.Apply(phys.GetPrim())
        pm.CreateStaticFrictionAttr().Set(args.friction)
        pm.CreateDynamicFrictionAttr().Set(max(0.0, args.friction - 0.1))
        pm.CreateRestitutionAttr().Set(0.0)

        def box(path, size, pos, rigid=False, mass=None):
            c = UsdGeom.Cube.Define(stage, path)
            c.CreateSizeAttr(1.0)
            x = UsdGeom.Xformable(c.GetPrim())
            x.AddTranslateOp().Set(Gf.Vec3d(*pos))
            x.AddScaleOp().Set(Gf.Vec3f(*size))
            UsdPhysics.CollisionAPI.Apply(c.GetPrim()).CreateCollisionEnabledAttr(True)
            UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(
                phys, materialPurpose='physics')
            if rigid:
                UsdPhysics.RigidBodyAPI.Apply(c.GetPrim())
                if mass:
                    UsdPhysics.MassAPI.Apply(c.GetPrim()).CreateMassAttr(mass)

        s, half, t = args.size, args.size / 2, 0.05
        box('/World/Floor', (s, s, t), (0, 0, -t / 2))
        wt, wh = 0.05, args.wall_height
        box('/World/Wall_N', (s + 2 * wt, wt, wh), (0, half + wt / 2, wh / 2))
        box('/World/Wall_S', (s + 2 * wt, wt, wh), (0, -half - wt / 2, wh / 2))
        box('/World/Wall_E', (wt, s, wh), (half + wt / 2, 0, wh / 2))
        box('/World/Wall_W', (wt, s, wh), (-half - wt / 2, 0, wh / 2))
        # The 2D sim's box positions (rasptank_sim world.py), 0.3 m cardboard.
        for i, (bx, by) in enumerate(((1.1, 0.9), (-0.9, -1.2))):
            box(f'/World/Box_{i}', (0.3, 0.3, 0.3), (bx, by, 0.151),
                rigid=True, mass=0.12)

        dome = UsdLux.DomeLight.Define(stage, '/World/Lights/Dome')
        dome.CreateIntensityAttr(700.0)

        robot = UsdGeom.Xform.Define(stage, ROBOT_PRIM)
        robot.GetPrim().GetReferences().AddReference(ROBOT_USD)
        UsdGeom.XformCommonAPI(robot.GetPrim()).SetTranslate(Gf.Vec3d(0, 0, 0.055))

        from build_arena import author_lidar          # the reuse seam
        base_path = None
        from pxr import Usd
        for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PRIM)):
            if prim.GetName() == 'base_link':
                base_path = str(prim.GetPath())
                break
        if base_path is None:
            say('FAIL: no base_link under the robot reference')
            return 1
        lidar_path = author_lidar(stage, base_path, Gf, Vt, say,
                                  beams=C1_BEAMS, hz=C1_HZ,
                                  range_min=C1_RANGE[0], range_max=C1_RANGE[1],
                                  xyz=C1_XYZ, name='c1_lidar')
        if not lidar_path:
            return 1

        say('=== arm position drives (stow targets) ===')
        n_arm = author_arm_drives(stage, ROBOT_PRIM, UsdPhysics, say)
        if n_arm != len(ARM_JOINTS):
            say(f'FAIL: expected {len(ARM_JOINTS)} arm joints, drove {n_arm} — '
                'is the USD stale? (usd/README.md: any include-closure change '
                'mandates a rebuild)')
            return 1

        stage.GetRootLayer().Export(ARENA_USD)
        say(f'arena written: {ARENA_USD}')

        if args.verify:
            say('=== verify: settle + forward-sign gate ===')
            from isaacsim.core.api import SimulationContext
            from isaacsim.core.prims import SingleArticulation
            from isaacsim.core.utils.types import ArticulationAction
            import numpy as np
            sim = SimulationContext()
            sim.initialize_physics()
            sim.play()
            for _ in range(120):
                sim.step(render=False)
                app.update()
            art = SingleArticulation(base_path)
            art.initialize()
            dof = list(art.dof_names or [])
            say(f'  dof: {dof}')
            xf = UsdGeom.XformCache()

            def pose():
                xf.Clear()
                m = xf.GetLocalToWorldTransform(stage.GetPrimAtPath(base_path))
                tr = m.ExtractTranslation()
                r = m.ExtractRotationMatrix()
                return (float(tr[0]), float(tr[1]), float(tr[2]),
                        math.atan2(r[0][1], r[0][0]))

            x0, y0, z0, yaw0 = pose()
            say(f'  settled at z={z0:.3f} m (expect ~0.05 ride height [estimate])')

            # Arm-settles-at-stow gate: the authored position drives must
            # hold the arm at arm_poses.yaml's stow through the settle.
            stow = load_stow()
            qpos = art.get_joint_positions()
            arm_err = 0.0
            for name, target in stow.items():
                if name in dof:
                    arm_err = max(arm_err, abs(float(qpos[dof.index(name)]) - target))
            say(f'  arm stow gate: max |joint - stow| = {arm_err:.3f} rad '
                f'(tolerance 0.09 ~ 5 deg)')
            if arm_err > 0.09:
                say('FAIL: arm did not settle at stow — drive authoring or '
                    'units broke (USD angular drives are DEGREES)')
                return 1

            # +vx on the WHEELS ONLY (URDF axes +y both sides — no mirror
            # until measured otherwise; this drive IS the measurement). Arm
            # dofs are position-driven and must NOT receive wheel velocities
            # — the pre-rebuild all-dof assignment would fight them.
            wheel_idx = [dof.index(w) for w in WHEELS if w in dof]
            if len(wheel_idx) != len(WHEELS):
                say(f'FAIL: expected {len(WHEELS)} wheel dofs, found {len(wheel_idx)}')
                return 1
            v = 0.2 / WHEEL_R
            vel = np.array([v] * len(wheel_idx))
            for _ in range(120):
                art.apply_action(ArticulationAction(joint_velocities=vel,
                                                    joint_indices=np.array(wheel_idx)))
                sim.step(render=False)
                app.update()
            x1, y1, z1, yaw1 = pose()
            dx = x1 - x0
            say(f'  forward-sign gate: commanded +0.2 m/s x 2 s -> dx = {dx:+.3f} m')
            if dx < 0.05:
                say('FAIL: +wheel velocity does not move +x — sign convention '
                    'violates rasptank_base cmd_vel semantics; fix the twin '
                    'xacro axes, do not compensate in the runner')
                return 1
            say('RESULT: PASS')
        code = 0
        return 0
    finally:
        with open(report_path, 'w') as f:
            f.write('\n'.join(lines) + '\n')
        app.close()


if __name__ == '__main__':
    sys.exit(main())
