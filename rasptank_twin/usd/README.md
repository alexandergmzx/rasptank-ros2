# rasptank_twin/usd — regeneration (the ONLY documented invocation)

This directory holds BUILT ARTIFACTS (gitignored; this README is the one
tracked file — the slot `.gitignore` reserves). `build_rasptank_arena.py:64`
has pointed here since session 5; the rebuild (2026-08-16) finally wrote it.

**Rebuild mandate:** ANY change to any file in the twin xacro's include
closure — `rasptank_description/urdf/*.xacro`, `rasptank_description/meshes/`,
`rasptank_description/config/arm_poses.yaml`, `rasptank_twin/urdf/
rasptank_twin.urdf.xacro` — makes every artifact here stale. Rebuild all
three stages before any twin run. This supersedes the pre-rebuild "within
0.02 m tolerance, not rebuilt" freeze.

**Isaac is single-occupancy machine-wide.** Before stage 2 or 3 (both start
a headless kit): acquire `/tmp/fleet-isaac.lock` (see
`omniverse_twin/tools/isaac_lock.sh`), verify no kit/isaac process runs;
release on every exit path.

Workspace sourced + `rasptank_description` built (`colcon build
--packages-select rasptank_description`), from the repo root:

```bash
# 1) xacro -> flat URDF (mesh_dir ABSOLUTE so the Isaac importer needs no
#    package:// resolution; with_imu_tf true — the twin knows its IMU pose)
xacro rasptank_twin/urdf/rasptank_twin.urdf.xacro \
  mesh_dir:=$(ros2 pkg prefix --share rasptank_description)/meshes \
  chassis_visual:=mesh with_imu_tf:=true \
  -o rasptank_twin/usd/rasptank_twin.urdf

# 2) URDF -> USD (Isaac python; sibling repo's importer).
#    --no-collision-from-visuals: the rebuilt URDF authors explicit
#    collision primitives; cosmetic meshes must never become colliders.
~/isaac/env_isaaclab/bin/python ../yahboomcar-ros2/tools/urdf_to_usd.py \
  --urdf rasptank_twin/usd/rasptank_twin.urdf \
  --out  rasptank_twin/usd/rasptank/rasptank.usd \
  --no-collision-from-visuals \
  --expect-joints wheel_l_1_joint,wheel_l_2_joint,wheel_l_3_joint,wheel_l_4_joint,wheel_r_1_joint,wheel_r_2_joint,wheel_r_3_joint,wheel_r_4_joint,arm_base_joint,shoulder_joint,elbow_joint,gripper_joint,gripper_mimic_joint,camera_tilt_joint \
  --min-geoms 40

# 3) arena (room + robot + C1 RTX lidar + arm stow drives + verify gates:
#    settle, arm-at-stow, wheels-only forward sign)
~/isaac/env_isaaclab/bin/python tools/build_rasptank_arena.py
```

Artifacts: `rasptank_twin.urdf` (stage 1), `rasptank/rasptank.usd` +
`rasptank/configuration/` + import report (stage 2), `arena_rasptank.usd` +
`arena_report.txt` (stage 3).

**G10 (mesh-intrusion) A/B variant** — primitives-only robot, separate
arena, selected at runtime with `RASPTANK_ARENA_USD`:

```bash
xacro rasptank_twin/urdf/rasptank_twin.urdf.xacro \
  mesh_dir:=$(ros2 pkg prefix --share rasptank_description)/meshes \
  chassis_visual:=primitive with_imu_tf:=true \
  -o rasptank_twin/usd/rasptank_twin_primitives.urdf
~/isaac/env_isaaclab/bin/python ../yahboomcar-ros2/tools/urdf_to_usd.py \
  --urdf rasptank_twin/usd/rasptank_twin_primitives.urdf \
  --out  rasptank_twin/usd/rasptank_primitives/rasptank.usd \
  --no-collision-from-visuals --min-geoms 35 \
  --expect-joints wheel_l_1_joint,wheel_l_2_joint,wheel_l_3_joint,wheel_l_4_joint,wheel_r_1_joint,wheel_r_2_joint,wheel_r_3_joint,wheel_r_4_joint,arm_base_joint,shoulder_joint,elbow_joint,gripper_joint,gripper_mimic_joint,camera_tilt_joint
~/isaac/env_isaaclab/bin/python tools/build_rasptank_arena.py \
  --robot-usd rasptank_twin/usd/rasptank_primitives/rasptank.usd \
  --arena-out rasptank_twin/usd/arena_rasptank_primitives.usd

RASPTANK_ARENA_USD=arena_rasptank_primitives.usd  # runner env, relative to usd/
```

Notes:
- The mimic jaw (`gripper_mimic_joint`) imports as a plain revolute (the
  importer has no `<mimic>`); the arena builder targets it at −gripper stow
  and the runner mirrors it live. Software owns the coupling.
- The lidar is authored at (0.08, 0, 0.05) rel base_link = 0.10 m above
  GROUND [measured 2026-08-11] — the rebuild's frame-conflation fix. x=0.08
  [estimate]; P1 measures.
- OI-23: the ~2.0× joint-velocity factor is re-measured by stage 3's
  forward gate every rebuild; a shifted ratio is a named finding, never
  silently absorbed (WHEEL_R_EFF in the runner carries the calibration).
