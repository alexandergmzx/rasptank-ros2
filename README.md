# rasptank-ros2 — Adeept RaspTank Pro, robot2 of the fleet

ROS 2 Jazzy packages for the RaspTank Pro (Pi Zero 2W · RPLIDAR C1 front-mounted ·
MPU6050 · articulated arm: 3 positioning joints + gripper on 5 vendor servo
channels incl. camera tilt · tracked skid-steer · **no encoders**). Part of the
[robot-fleet](https://github.com/alexandergmzx/robot-fleet) system repo, pinned by
its `fleet.repos`; the fleet architecture, decisions and open items live there in
`docs/architecture.md`.

Read [`CLAUDE.md`](CLAUDE.md) first — it's the robot's hard truth (constraints,
tag legend, the full assumptions table this README's hardware section summarizes).
This file is the standalone tour: what you can run today, and what you can't yet.

## ⚠️ Before you touch the robot

There is no Pi yet — no hardware has been flashed or booted this fleet (OI-06,
below, is what's blocking that). These are written for when one exists, not as
a warning about something sitting on a desk right now:

- **There are no wheel encoders, and there never will be.** Odometry is laser
  scan matching on the ground station. Nothing onboard may publish an
  odometry-like quantity derived from motor commands (decision D-05).
- **No safety function may depend on the WiFi link** (D-02). The governor and
  deadman run on the Pi against the local scan and the local motor topic — a
  link drop stops the robot locally, it never waits on the ground station.
- **There is a permanent blind zone below the lidar's scan plane** (D-08,
  accepted). The ultrasonic sensor that would have covered it is disconnected.
  Floor sessions keep slow caps and a hand on the power switch.
- **The IMU is 6-axis, no magnetometer, and is never a heading source** (D-06).
  `orientation_covariance[0] = -1` always. Its mount rigidity is unverified
  (OI-01) — no `imu_frame` transform is published until that's resolved.

## What's actually true right now

- Safety, the 2D simulator, and the Isaac twin are **functional and gated in
  simulation** — the same governor/deadman/matcher/EKF/SLAM code that will run
  for real, exercised against a fake or physics-simulated robot.
- The onboard drivers (motor bridge, IMU node, bringup, provisioning) are
  **written and tested against mocked hardware** — `[implemented, UNVERIFIED
  on hardware]` throughout. Only `rasptank_base`'s `arm_bridge` is still a
  design-only stub (out of scope until after P4).
- **Nothing has touched the physical robot.** Every hardware number below is
  `[vendor claim]`, `[estimate]`, or `[sim-predicted]` — never `[measured]`
  on this robot. See CLAUDE.md's tag legend for what each means.
- Full x86 test suite: **140 tests, 5 packages** — `colcon test`, or
  per-package `pytest test/` from inside `ground_station/` once built.

## Packages

| package | what | state |
|---|---|---|
| `rasptank_description` | URDF: chassis, front lidar, IMU, arm chain | stub — all dimensions `[estimate]` |
| `rasptank_base` | `motor_bridge` (drive) on the motor_hw seam; `arm_bridge` | motor_bridge: `[implemented, UNVERIFIED on hardware]`, 41 tests; arm_bridge: stub (post-P4) |
| `rasptank_sensors` | MPU6050 node on the I2C seam; occlusion filter chain; lidar launch | `[implemented, UNVERIFIED on hardware]`, 20 tests |
| `rasptank_safety` | `cmd_vel_governor` + `cmd_vel_deadman` (on-Pi, WiFi-independent) | **FUNCTIONAL** — 54 tests; failsafe verdict parity with the Yahboom suite `[measured, sim]` |
| `rasptank_sim` | `fake_rasptank` — the 2D contract-replacement simulator | **FUNCTIONAL** — 14 tests; contract PASS `[measured]` |
| `rasptank_twin` | Isaac twin: URDF variant + `twin_scan_conditioner` | **FUNCTIONAL** — G1–G5 gates passed `[measured, sim]`; no unit suite |
| `rasptank_bringup` | onboard launch, systemd units, `provision_pi.py` | `[implemented, UNVERIFIED on hardware]`, 11 tests |

## Topic contract

Onboard (Pi), namespace `robot2` — every walkthrough below runs against these
exact topics, in either simulation backend or (once it exists) the real robot:

| Direction | Topic | Type | Rate | QoS |
|---|---|---|---|---|
| pub | `robot2/scan` | `sensor_msgs/LaserScan` | ~10 Hz `[vendor claim, MEASURE at P0]` | BEST_EFFORT |
| pub | `robot2/scan_filtered` | `sensor_msgs/LaserScan` | = scan | **RELIABLE** — laser_filters publishes RELIABLE with no override; safe direction, a RELIABLE publisher serves either subscriber reliability `[measured, sim]` |
| pub | `robot2/imu` | `sensor_msgs/Imu` | 50–100 Hz design band; 76.9 Hz is the divider's default `[implemented, UNVERIFIED on hardware]` | BEST_EFFORT |
| pub | `robot2/imu/health` | `std_msgs/Float32MultiArray` | 1 Hz | RELIABLE — `[count, bus_errors, var gx/gy/gz]`, the dead-gyro tell |
| sub | `robot2/cmd_vel_raw` | `geometry_msgs/Twist` | ≤20 Hz | RELIABLE |
| local | `robot2/cmd_vel` | `geometry_msgs/Twist` | 20 Hz `[estimate]` | RELIABLE — governor→deadman→motor_bridge, never crosses the link |

No TF is broadcast from the Pi; the ground station owns the whole tree
(scan matcher, EKF, SLAM). No odometry topic exists onboard, ever (D-05).

## Running it — environment

All four walkthroughs below share this. From the fleet workspace
(`ground_station/`, the sole build/run environment — build it once per the
[fleet README](../../README.md) if you haven't):

```bash test:lifecycle
export ROS_DOMAIN_ID=67 FASTDDS_DEFAULT_PROFILES_FILE=$PWD/fastdds_udp_only.xml
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

> Bash blocks below carry the fleet's `test:*` tags by convention
> (`lifecycle`/`auto`/`skip`/`hardware`) — but unlike `MicroROS/README.md`,
> nothing here enforces them yet (no `test_readme.py` port exists for this
> repo). Treat the tags as intent, not a guarantee. Every command below was
> run for real, on this exact text, in session 6 (2026-08-08); command drift
> after that is possible, not impossible.

## Run it — 2D simulation

Fastest path, no GPU. Brings up the fake hardware layer *and the real stack*
— the same governor, deadman, matcher, EKF, and slam_toolbox that will run
on the Pi and the ground station:

```bash test:lifecycle
ros2 launch fleet_bringup robot2_sim_bringup_launch.py
```

Check the contract (topics/rates/QoS/frames, and that nothing publishes
odometry from the robot side):

```bash test:auto
./tools/check_rasptank_contract.py
```

**Drive it and watch a map get built** — this is the step CLAUDE.md's own
quickstart doesn't cover (it only proves the contract on a *stationary* sim).
`robot2_sim_gate.py` lives in the fleet repo, not here — it drives a rough
governed polygon through `cmd_vel_raw` and reports matcher/EKF/map/TF/
ground-truth evidence, failing loudly if the robot barely moved or the map
stayed empty:

```bash test:auto
../../tools/robot2_sim_gate.py --seconds 90
```

Real output, session 6, 2D backend:

```json
{
  "seconds": 90.0,
  "odom_laser_hz": 10.47,
  "cov_sample_xx_yy_yawyaw": [3.1e-05, 2.5e-05, 0.0001],
  "ekf_hz": 20.92,
  "map_updates": 94,
  "map_occupied_cells": 1859,
  "map_free_cells": 34667,
  "map_resolution": 0.02,
  "tf_odom_to_base": true,
  "tf_map_to_odom": true,
  "ground_truth_distance_m": 7.913
}
all robot2 sim stack gates passed
```

## Run it — Isaac twin

Same seam, real contact physics: the arm-support posts and stowed arm are
actual collision geometry, so occlusion is a physical outcome instead of a
sim parameter. Needs a GPU and ~90 s startup.

```bash test:skip
../yahboomcar-ros2/tools/simctl start --robot robot2 --backend isaac --domain 67
```

The identical drive-and-map gate works unmodified — it's namespace-scoped,
not backend-specific:

```bash test:auto
../../tools/robot2_sim_gate.py --seconds 90
```

Real output, session 6, Isaac backend — same command, same gates, a
different (physically-driven) map:

```json
{
  "seconds": 90.0,
  "odom_laser_hz": 11.49,
  "cov_sample_xx_yy_yawyaw": [2.8e-05, 2.5e-05, 0.0001],
  "ekf_hz": 20.64,
  "map_updates": 94,
  "map_occupied_cells": 1389,
  "map_free_cells": 31801,
  "map_resolution": 0.02,
  "tf_odom_to_base": true,
  "tf_map_to_odom": true,
  "ground_truth_distance_m": 3.163
}
all robot2 sim stack gates passed
```

```bash test:skip
../yahboomcar-ros2/tools/simctl stop --domain 67
```

Gates G1–G5 (contract parity, stack parity + failsafe match, occlusion
emergence, arm-occluder degradation, slip honesty) are all `[measured]` —
full tables in the fleet repo's `docs/architecture.md` §9b.

## The occlusion mask, proven

One script, run once, against either backend unchanged (its own docstring's
claim) — confirms the front lidar's view of its own arm-support posts and
stowed arm is actually being removed before anything downstream sees it:

```bash test:auto
./tools/check_mask_active.py
```

Real output, twin rebuild 2026-08-16 (2D backend; Isaac backend passes the
same way with its own physically-driven self-hit evidence — the sectors now
come from the ARTICULATED arm at its stow configuration, G10 mesh-intrusion
gated):

```
125 raw / 119 filtered scans in 12 s (10.42 / 9.92 Hz)

                sector   width  raw evid/rev  filt valid/rev
       arm_stowed_port   13.0°          18.0            0.00
  arm_stowed_starboard   13.7°          20.0            0.00
         post_aft_left    7.2°          10.0            0.00
        post_aft_right    7.2°          10.0            0.00

masked total 41.1° of 360° (11.4%) -> usable FOV 318.9° [sim-predicted mask]
PASS: mask demonstrably active
```

The sector angles are `[sim-predicted]` (from the Isaac twin's G3 gate), not
`[measured]` — OI-02 stays open until a real static bag replaces them (P1).

## Nav2 preview (governed, sim-only)

Self-contained — doesn't need the drive-and-map step above first. Sends Nav2
through the *governed* path rather than around it: `controller_server` and
`behavior_server` publish into `cmd_vel_raw`, so every Nav2 output — path
following and recovery motions alike — passes the same governor a human
teleop operator would. There's no `nav2_map_server` and no AMCL here: Nav2
rides the live, still-growing `/robot2/map` from `slam_toolbox` plus the
matcher+EKF TF chain already running, not the standard saved-map pattern.

```bash test:skip
ros2 launch fleet_bringup robot2_nav_sim_launch.py
```

Sends a goal, waits for real travel, injects a synthetic obstacle mid-path,
and proves the governor overrides Nav2 — then checks the goal still
completes, in the MAP frame, with the action status checked (the MicroROS
177 mm anti-pattern — odom-frame pose, status unchecked — is exactly what
this refuses to repeat):

```bash test:auto
./tools/test_nav_governed.py
```

Real output, session 6:

```
goal (-1.2, -1.2) [map] accepted; waiting for 0.4 m of travel before injection...
traveled 0.40 m — INJECTING synthetic obstacle at 0.22 m for 3.0 s
  override evidence: 42 samples of (cmd_vel_raw moving, cmd_vel zero); first override 3 ms after first injected scan
action status: SUCCEEDED
final pose in MAP frame: (-1.226, -1.123); goal error 82 mm (tolerance was 150 mm)

PASS: goal reached through the governed path and the governor demonstrably overrode Nav2 mid-goal
```

**Floor rule, unchanged by any of this:** sim-only until the P2 stopping
numbers exist on real hardware (research-plan P6).

## Tools reference

Everything in `tools/`, this repo:

| tool | what it does |
|---|---|
| `build_rasptank_arena.py` | Builds the Isaac arena (room + robot + C1 RTX lidar) for the twin |
| `check_rasptank_contract.py` | External-subscriber proof of the topic contract table above |
| `check_mask_active.py` | Proves the occlusion mask is demonstrably active (evidence in, zero survivors out) |
| `check_twin_occlusion.py` | Earlier-stage calibration instrument — which angular sectors self-hit on a static robot; feeds `scan_mask.yaml`'s derivation and the future P1 bag-diff. Not a pass/fail peer of `check_mask_active.py` |
| `g4_arm_metric.py` | Matcher stability (rate/covariance/displacement error) with the arm stowed vs sweeping |
| `provision_pi.py` | Blank-SD-to-fleet-ready provisioning: `--dry-run`, diff-before-write, read-back verify. Flash phase gated on OI-06 |
| `rasptank_twin_runner.py` | Drives the Isaac twin, publishes the onboard contract at the same seam as `rasptank_sim` |
| `test_failsafe.py` | Deadman verdict-class suite (publisher-ceases and governor-SIGKILL cases) |
| `test_nav_governed.py` | Proves Nav2 executes through the governor, not around it |

`robot-fleet/tools/robot2_sim_gate.py` (fleet repo, not local) is the
drive-and-map-build gate used in the walkthroughs above.

## Hardware — implemented, unverified

Nothing below is `[measured]`. This is the P0 bench runbook: each row names
a claim the code embeds and the check that verifies it on the real robot.

**Pin map** — resolved from the frozen vendor fork `Adeept_RaspTankPro`,
all `[vendor source, unverified on hardware]`:

| role | BCM | cite |
|---|---|---|
| RIGHT track ("Motor A"): EN, software PWM 1 kHz | 4 | move.py:14,56,80 |
| RIGHT IN1 / IN2 | 26 / 21 | move.py:17,18 |
| LEFT track ("Motor B"): EN, software PWM 1 kHz | 17 | move.py:15,57,62 |
| LEFT IN1 / IN2 | 27 / 18 | move.py:19,20 |

GPIO occupancy: motors 4/17/26/21/27/18 · line tracker 19/16/20 · switches
5/6/13 · I2C 2/3 · UART 14/15. Freed: 12 (WS2812), 11/8 (ultrasonic).
I2C bus 1, three devices, no conflict `[verified from kit docs]`: PCA9685
servos @0x40, MPU6050 @0x68, OLED @0x3C — **drive motors are pure GPIO
H-bridge, the PCA9685 is servo-only.**

**Assumptions table (A1–A13)** — the bench day checklist:

| # | Assumption | Embedded in | P0 verification |
|---|---|---|---|
| A1 | Motor pins EN 4/17, IN 26/21/27/18, BCM `[vendor source]` | `motor_hw.py` | tracks-free: each track spins when commanded alone |
| A2 | Forward = IN1 HIGH + IN2 LOW, both motors `[vendor source trace]` | `motor_hw.py forward_pins='in1'` | tracks-free: +x cmd rolls both tracks forward; else flip `forward_pins`/`invert_*` |
| A3 | +wz (REP-103 CCW) = right track faster `[provisional]` | `drive.py mix()` | tracks-free: +wz spins right forward / left back |
| A4 | Software PWM @ 1 kHz drives the HAT acceptably `[vendor source]` | `motor_hw.py PWM_HZ` | bench listen: no stall/whine at low duty |
| A5 | H-bridge latch on driver SIGKILL — UNKNOWN, stays an OI | watchdog+deadman assume worst | `kill -9 motor_bridge` mid-command; time the deadman stop |
| A6 | MPU6050 @0x68 bus 1, WHO_AM_I=0x68 `[kit docs]` | `mpu6050.py` | `i2cdetect -y 1`; node logs identity |
| A7 | ±250 dps / ±2 g scale factors `[vendor datasheet]` | `mpu6050.py` scales | hand-rotation witness vs C1 scan |
| A8 | 50–100 Hz achievable at DLPF 0x03 `[estimate]` | `mpu6050_node` timer | `ros2 topic hz /robot2/imu` from the GS |
| A9 | 5 s stationary bias capture, motion_std_max 0.02 rad/s `[estimate]` | `mpu6050_node` params | 5-session bias repeatability σ |
| A10 | rosdep keys `python3-smbus2`, `python3-rpi.gpio` resolve on noble/arm64 `[assumed]` | both `package.xml` | `rosdep resolve` during provisioning |
| A11 | sllidar_ros2 builds on Jazzy/arm64; C1 @460800 on `/dev/ttyAMA0` (OI-09) | `lidar_launch.py`, provision src phase | P0: build, then `ros2 topic hz /robot2/scan` |
| A12 | laser_filters sector filter behaves on Pi/arm64 as on x86 `[measured x86 sim only]` | `scan_mask.yaml` + chain launch | `check_mask_active.py` against the real lidar (P1 bag) |
| A13 | Unit paths `/home/rasptank/rasptank_ws`, fleet domain 20 (D-09) | `systemd/*.service` | first boot: both units active; kill bringup — deadman survives |

**OI-06 partial answer `[measured 2026-08-17]`**: Ubuntu Server 24.04 arm64
**does boot** on a Zero 2 W — cloud-init 288 s, WiFi + DHCP, zero OOM, zero
undervoltage. OI-06 stays open only for the other half of its verdict rule
(time-to-SSH and `free -m`), which that session never reached. The bench
procedure is [`docs/day0-runbook.md`](docs/day0-runbook.md); the bench commands
are in CLAUDE.md's "Quickstart (bench)" section.

## Status — what is actually true

| | state |
|---|---|
| Safety pair (governor + deadman) | runs against the real GS stack in sim; stops a dead publisher in 420–430 ms, a SIGKILLed governor in 510–520 ms `[measured, SIM — ~200 ms optimistic vs hardware]`; verdict-class **MATCH** with the Yahboom suite |
| Simulator contract, both backends | scan 10.0 Hz / imu 100 Hz, BEST_EFFORT; scan_filtered RELIABLE (amended) `[measured by external subscriber]` |
| Drive-and-map gate | 2D: 94 map updates, 1859/34667 cells @ 2 cm over 7.9 m; Isaac: 94 updates, 1389/31801 cells over 3.2 m — both `[measured, sim]` |
| Occlusion mask | zero survivors both backends, usable FOV 318.9° (G3' rebuild sectors, G10-gated) `[sim-predicted]` — OI-02 open until a real bag replaces it |
| Arm stack (rebuild 2026-08-16) | articulated URDF chain + contract seam (`joint_cmd`/echo/`enable`) live in BOTH backends; interlock clauses G8-proven vs ground truth; tracking G7: 0.36 s settle, ~155 ms ramp lag; 25-pose occlusion envelope banked — all `[measured/sim-predicted, sim]`; Pi `arm_bridge` still a stub (post-P4, OI-11 arm half open) |
| Nav2 preview | goal SUCCEEDED, 82 mm map-frame error, governor override 3 ms after injected obstacle `[measured, sim]` — sim-only, not a floor clearance |
| Onboard drivers (motor, IMU, bringup, provisioning) | written, 72 tests, `[implemented, UNVERIFIED on hardware]` |
| Any measurement on the physical robot | **NOT TAKEN** |
| OS install path (Ubuntu 24.04 on 512 MB Zero 2W) | **UNRESOLVED — conflicting field reports, OI-06** |
| sllidar_ros2 on Jazzy/arm64 | **UNVERIFIED — OI-09** |
| Occlusion sector angles on real hardware | **NOT MEASURED — OI-02** |

## Documentation

| file | what's in it |
|---|---|
| [`CLAUDE.md`](CLAUDE.md) | hard constraints, tag legend, full contract, quickstarts, the A1–A13 table this README summarizes |
| **[`docs/`](docs/README.md)** | **the hands-on-hardware layer — index of the four bench docs below** |
| [`docs/hardware-rules.md`](docs/hardware-rules.md) | the "never do this" card: power, GPIO, shutdown, probing. **Read before touching hardware** |
| [`docs/day0-runbook.md`](docs/day0-runbook.md) | blank SD → a robot answering `ros2 topic hz`, with a printable checklist |
| [`docs/pi-hardware-triage.md`](docs/pi-hardware-triage.md) | non-invasive Zero 2 W boot-failure triage → keep / fix / replace verdict |
| [`docs/day0-session-log.md`](docs/day0-session-log.md) | what actually happened at the bench, with measurements and retractions |
| [`../../docs/architecture.md`](../../docs/architecture.md) | fleet-wide design, decisions (D-nn), the backend matrix, open items (OI-nn) |
| [`../../docs/research-plan.md`](../../docs/research-plan.md) | phased measurement gates P0–P6, every session's results |
| [`../../docs/rejected-alternatives.md`](../../docs/rejected-alternatives.md) | designs considered and rejected, and why |

## Roadmap

Measurement-gated, not calendar-gated — full tables in `research-plan.md`.
P0 is currently framed as a **verification day**, not an implementation one:
everything it needs is already written.

| phase | what |
|---|---|
| P0 | bench bring-up (robot elevated / tracks free) |
| P1 | occlusion measurement (static) |
| P2 | safety on hardware (tracks elevated, then floor at crawl) |
| P3 | odometry (drive by teleop, GS pipeline live) |
| P4 | SLAM on the ground station |
| P5 | two robots, one map |
| P6 | Nav2 for robot2 (sim preview already passing — see above) |
