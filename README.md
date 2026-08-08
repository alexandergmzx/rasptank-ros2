# rasptank-ros2 — Adeept RaspTank Pro, robot2 of the fleet

ROS 2 Jazzy packages for the RaspTank Pro (Pi Zero 2W · RPLIDAR C1 front-mounted ·
MPU6050 · 3-DOF arm · tracked skid-steer · **no encoders**). Part of the
[robot-fleet](https://github.com/alexandergmzx/robot-fleet) system repo, pinned by
its `fleet.repos`; the fleet architecture, decisions and open items live there in
`docs/architecture.md`.

Read [`CLAUDE.md`](CLAUDE.md) first — hard constraints and the topic contract.

| package | what | state |
|---|---|---|
| `rasptank_description` | URDF: chassis, front lidar, IMU, arm chain | **stub — all dimensions [estimate]** |
| `rasptank_base` | motor + arm bridges (sole hardware writers) | **stub — design in docstrings** |
| `rasptank_sensors` | MPU6050 node, sllidar_ros2 + laser_filters wrapping | **stub** |
| `rasptank_safety` | governor + deadman (yahboomcar_safety pattern, on-Pi) | **stub** |
| `rasptank_bringup` | onboard launch, systemd units, provisioning | **stub** |

## Status — what is actually true

| | state |
|---|---|
| Functional node code | **NONE — stubs only, every main() exits loudly** |
| Any measurement on this robot | **NOT TAKEN** |
| OS install path (Ubuntu 24.04 on 512 MB Zero 2W) | **UNRESOLVED — conflicting field reports, OI-06** |
| sllidar_ros2 on Jazzy/arm64 | **UNVERIFIED — OI-09** (C1 support itself is upstream-documented) |
| Occlusion sector angles | **NOT MEASURED — OI-02**; mask yaml is deliberately numberless |

The build gates are measurements, not demos: `robot-fleet/docs/research-plan.md`.
