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
| `rasptank_safety` | governor + deadman (yahboomcar_safety pattern, on-Pi) | **FUNCTIONAL** — 54 tests; failsafe verdict parity with the Yahboom suite [measured, sim] |
| `rasptank_sim` | contract-replacement simulator (C1-shaped scan, MPU6050-shaped IMU, latching motors, NO odom) | **FUNCTIONAL** — 14 tests; contract PASS [measured] |
| `rasptank_bringup` | onboard launch, systemd units, provisioning | **stub** |

## Status — what is actually true

| | state |
|---|---|
| Safety pair (governor + deadman) | **runs in sim against the real GS stack**; stops a dead publisher in 420–430 ms, a SIGKILLed governor in 480–490 ms [measured, SIM — ~200 ms optimistic vs hardware] |
| Simulator contract | scan 10.0 Hz / imu 97.8 Hz, BEST_EFFORT, prefixed frames [measured by external subscriber] |
| Hardware-touching code | **still stubs; every main() exits loudly** |
| Any measurement on the physical robot | **NOT TAKEN** |
| OS install path (Ubuntu 24.04 on 512 MB Zero 2W) | **UNRESOLVED — conflicting field reports, OI-06** |
| sllidar_ros2 on Jazzy/arm64 | **UNVERIFIED — OI-09** (C1 support itself is upstream-documented) |
| Occlusion sector angles | **NOT MEASURED — OI-02**; mask yaml and sim sectors are deliberately numberless |

The build gates are measurements, not demos: `robot-fleet/docs/research-plan.md`.
