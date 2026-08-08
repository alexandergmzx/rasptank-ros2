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
# laser_frame offset from base_link, from rasptank_description [estimate, P1].
C1_XYZ = (0.08, 0.0, 0.10)

WHEELS = [f'wheel_{s}_{i}_joint' for s in 'lr' for i in range(1, 5)]
WHEEL_R, LY = 0.025, 0.082          # [estimate], matches the twin xacro


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--size', type=float, default=4.0)
    ap.add_argument('--wall-height', type=float, default=0.4)
    ap.add_argument('--friction', type=float, default=0.6)
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--no-verify', dest='verify', action='store_false', default=True)
    args = ap.parse_args()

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
            # +vx: all wheels positive (URDF axes +y both sides — no mirror
            # until measured otherwise; this drive IS the measurement).
            v = 0.2 / WHEEL_R
            vel = np.array([v] * len(dof))
            for _ in range(120):
                art.apply_action(ArticulationAction(joint_velocities=vel))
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
