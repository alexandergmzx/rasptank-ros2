# CLAUDE.md

Adeept RaspTank Pro — ROS 2 Jazzy packages for robot2 of the two-robot fleet.
System-level design lives in the fleet repo: `robot-fleet/docs/architecture.md`
(decisions D-nn, open items OI-nn). This file is the robot's hard truth.

**State (since session 6): everything is WRITTEN. Safety, sim and twin are
functional and gated; the hardware-touching code — motor path, IMU driver,
bringup, provisioning — is implemented against mockable seams and tagged
`[implemented, UNVERIFIED on hardware]`; only `arm_bridge` remains a stub
(post-P4). OI-06 still gates the Pi; hardware day is now a VERIFICATION
checklist (the assumptions table below), not an implementation session.**

Tag legend (a number without provenance is a bug):

| tag | meaning |
|---|---|
| `[measured]` | earned by an instrument, on this fleet's hardware or sim, and says which |
| `[sim-predicted]` | measured in simulation as a PREDICTION of hardware; never closes an OI |
| `[vendor claim]` / `[vendor source]` | their product page / their code (cited file:line) |
| `[estimate]` | ours, unearned, awaiting a measurement phase |
| `[implemented, UNVERIFIED on hardware]` | code exists, tested on mocks/sim; makes NO hardware claim. **Never conflate with `[measured]`** — it must stay visually distinct in every table it appears in |

Simulation numbers validate the STACK, never the robot.

## Hard constraints

- **There are NO wheel encoders. Wheel odometry does not exist and will not be
  invented.** Odometry is laser scan matching (on the ground station),
  IMU-smoothed. Any code publishing an odometry-like quantity derived from
  motor commands is wrong by construction — the MicroROS stand test showed
  what believing actuation costs (2239 mm of imagined travel).
- **512 MB of RAM, total.** Pi Zero 2W, 4× Cortex-A53. The Pi runs drivers +
  safety ONLY (D-01); SLAM/Nav2/scan matching live on the ground station.
  Before adding ANY onboard node, state its expected RSS and check it against
  the measured headroom (OI-03 / P4 records the real figures).
- **No safety function may depend on the WiFi link** (D-02, same rule as
  MicroROS). Governor and deadman run on the Pi against the local scan and the
  local motor topic. A link drop must stop the robot via the local cmd_timeout
  path — never rely on the ground station to send the stop.
- **The Pi is a deploy target, not a workspace** (D-03). Shallow clone of this
  repo only; `colcon build --packages-select` the four onboard packages; zram
  on; systemd units boot it into a safe state. No Docker (rejected, R-02).
- **UART is the lidar's** — RPLIDAR C1 at 460800 baud on `/dev/ttyAMA0`
  (PL011, `dtoverlay=disable-bt`), data on GPIO14/15, 5 V tapped from the
  freed ultrasonic port. Pin/interface assignment is [vendor source /
  verified from kit docs]. **"No serial console, no other UART users" is
  [implemented, UNVERIFIED on hardware], corrected from a false
  `[verified]` tag (audit finding B-09, 2026-08-09)** — no code has run
  on the Pi yet, so nothing about the RUNNING system's actual UART state
  has been verified. `provision_pi.py` only appends
  `dtoverlay=disable-bt` to `config.txt` and strips two exact
  `console=serial0,115200`/`console=ttyAMA0,115200` tokens from
  `cmdline.txt` (`provision_pi.py:51-58`) — it does not check/disable
  `serial-getty@ttyAMA0.service`, does not check/disable `hciuart`, does
  not handle other console-parameter spellings, and does not confirm
  post-boot ownership/permissions of `/dev/ttyAMA0`. A11's bench card
  should verify these before being trusted.
- **I2C bus 1 is shared three ways, no conflict** [verified from kit docs]:
  PCA9685 servos @0x40, MPU6050 @0x68, OLED @0x3C.
- **GPIO occupancy** (pin-map source of truth: the frozen vendor fork
  `Adeept_RaspTankPro`): motors 4/17/26/21/27/18 · line tracker 19/16/20 ·
  switches 5/6/13 · I2C 2/3 · UART 14/15. Freed and out of scope: 12 (WS2812
  disconnected), 11/8 (ultrasonic disconnected).
- **Motor pin ROLES — resolved session 6** (OI-11 motor half), all
  [vendor source, unverified on hardware], from `server/move.py`:

  | role | BCM | cite |
  |---|---|---|
  | RIGHT track = vendor "Motor A": EN, software PWM 1 kHz | 4 | move.py:14,56,80 |
  | RIGHT IN1 / IN2 | 26 / 21 | move.py:17,18 |
  | LEFT track = vendor "Motor B": EN, software PWM 1 kHz | 17 | move.py:15,57,62 |
  | LEFT IN1 / IN2 | 27 / 18 | move.py:19,20 |

  The scaffold's GPIO-vs-PCA9685 ambiguity is SETTLED: drive motors are pure
  RPi.GPIO H-bridge; the **PCA9685 @0x40 is servo-only** (servo.py:22,
  RPIservo.py:18 — no motor touches it). Direction: the vendor's own
  constants are contradictory (`left_forward=1` is consumed by a
  `Dir_backward==1` comparison, move.py:25,68), so pin states were resolved
  by tracing `move('forward')` end to end: **forward = IN1 HIGH + IN2 LOW on
  BOTH motors**. That is source-truth about the vendor CODE, not about the
  chassis — signs stay [provisional] until P0's tracks-free bench check
  (`motor_hw.py` `forward_pins` + `drive.py` `invert_*` flip without code
  changes). OI-11's arm half (PCA9685 channel map) stays OPEN.
- **The below-scan-plane blind zone is ACCEPTED** (decision D-08). The
  ultrasonic sensor was the only below-plane sensor and it is disconnected.
  Nothing shorter than the scan plane is visible to the governor. Operating
  consequence: floor sessions keep the MicroROS rules — slow caps, hand on the
  power switch.
- **The IMU is 6-axis, no magnetometer — never a heading source** (D-06). Its
  role is yaw RATE into the EKF and rate smoothing between scan-match
  corrections. `orientation_covariance[0] = -1`. Whether its mount is rigid to
  the chassis (and its axis orientation) is **UNVERIFIED — OI-01**; until
  resolved, no static `imu_frame` transform is published and nothing fuses
  IMU data.
- **The lidar's view is occluded by 3 arm-support posts + the stowed arm**
  [observed]. **Sector angles are still NOT MEASURED on hardware** (OI-02
  OPEN); since session 6 `rasptank_sensors/param/scan_mask.yaml` carries
  G3's `[sim-predicted]` sectors (46.9° masked → usable FOV 313.1°), the
  laser_filters chain runs on them in BOTH sim backends, and the in-file
  procedure says how P1's `[bag-measured]` numbers replace them. The arm is
  a moving occluder when raised: arm motion is INTERLOCKED during mapping
  (D-07, confirmed with G4 numbers), not masked.
- **Namespacing**: this robot is `robot2` in the existing yahboomcar_multi
  scheme — namespace as a launch arg, frames `robot2/<frame>`, `map`
  unprefixed. No parallel scheme.

## Topic contract (implemented; sim-exercised — hardware rates land at P0)

Onboard (Pi), namespace `robot2`:

| Direction | Topic | Type | Rate | QoS |
|---|---|---|---|---|
| pub | `robot2/scan` | `sensor_msgs/LaserScan` | ~10 Hz [vendor claim, MEASURE at P0] | BEST_EFFORT |
| pub | `robot2/scan_filtered` | `sensor_msgs/LaserScan` | = scan | RELIABLE — AMENDED, see below |
| pub | `robot2/imu` | `sensor_msgs/Imu` | 50–100 Hz [design target]; 76.9 Hz is the divider's default [implemented, UNVERIFIED on hardware] | BEST_EFFORT |
| pub | `robot2/imu/health` | `std_msgs/Float32MultiArray` | 1 Hz | RELIABLE — [count, bus_errors, var gx/gy/gz]: the dead-gyro tell |
| sub | `robot2/cmd_vel_raw` | `geometry_msgs/Twist` | ≤20 Hz | RELIABLE |
| local | `robot2/cmd_vel` | `geometry_msgs/Twist` | 20 Hz [estimate] | RELIABLE — governor→deadman→motor_bridge, does not need to cross the link |

Ground-station side (scan matcher `robot2/odom_laser`, EKF, TF): fleet repo,
`fleet_bringup`. The Pi broadcasts **no TF**.

The MicroROS BEST_EFFORT trap applies fleet-wide: a RELIABLE subscriber on a
BEST_EFFORT sensor topic silently receives nothing.

**Amendment (session 6) [measured 2026-08-08 in sim]**: `scan_filtered` is
published RELIABLE — laser_filters' `scan_to_scan_filter_chain` publishes
RELIABLE and exposes no QoS override on its data topics. Accepted rather
than shimmed: a RELIABLE *publisher* serves subscribers of either
reliability, so the starvation trap cannot arise in this direction, and the
same binary will behave the same on the Pi. `check_rasptank_contract.py`
encodes the amended expectation (and still fails on MIXED reliabilities —
two publishers disagreeing on one live topic).

## Isaac twin (session 5)

`rasptank_twin` + `tools/{build_rasptank_arena,rasptank_twin_runner}.py`:
contact physics under the SAME seam as rasptank_sim. Gates G1–G5 all passed
[measured 2026-08-08]; tables in the fleet architecture §9b. Lifecycle:

```bash test:skip
../yahboomcar-ros2/tools/simctl start --robot robot2 --backend isaac --domain 67
../yahboomcar-ros2/tools/simctl stop --domain 67
```

Rebuild the asset after URDF changes (xacro → urdf_to_usd → arena builder;
usd/ is gitignored, built artifacts only). The twin's scan reaches consumers
through `twin_scan_conditioner` — Isaac FlatScan quirks (N−1 beams, −1.0
no-returns) are normalized there, never worked around downstream. Since
session 6 the conditioner NORMALIZES ONLY (`out_topic:=scan_conditioned`);
masking is the laser_filters chain's job in both backends:

    2d:    fake_rasptank scan (raw, sectors mirrored from scan_mask.yaml)
              → laser_filters chain → scan_filtered
    isaac: twin scan (real geometry self-hits)
              → conditioner → scan_conditioned → laser_filters chain → scan_filtered

## Quickstart — simulation (works today; no hardware)

```bash test:lifecycle
# From the fleet workspace (ground_station/, the sole fleet environment —
# Amendment A2.3), on a scratch domain with the UDP-only DDS profile (OI-13):
export ROS_DOMAIN_ID=67 FASTDDS_DEFAULT_PROFILES_FILE=$PWD/fastdds_udp_only.xml
ros2 launch fleet_bringup robot2_sim_bringup_launch.py     # fake robot + REAL stack
```

```bash test:auto
./tools/check_rasptank_contract.py          # rates/QoS/frames vs the contract table
./tools/check_mask_active.py                # occlusion mask demonstrably active
./tools/test_failsafe.py --domain 69        # deadman verdict suite, isolated domain
```

```bash test:skip
# P6 preview (sim-only; floor rule: not before P2 numbers exist). Requires
# the sim bringup above; Nav2's cmd_vel is remapped into the GOVERNED pipe.
ros2 launch fleet_bringup robot2_nav_sim_launch.py
./tools/test_nav_governed.py    # goal via governor + mid-path override proof
```

Measured in sim 2026-08-07: contract PASS (scan 10.0 Hz, imu 97.8 Hz,
BEST_EFFORT); failsafe verdict-class parity with the Yahboom suite MATCH
(latched runaway without deadman; 420–490 ms stops with it). Measured
2026-08-08 (session 6, occlusion pipeline live): mask-active PASS in BOTH
backends — raw self-hit evidence in all 4 sectors (2d: 24.0/24.0/10.0/9.0
beams/rev; isaac: 23.6/24.0/9.6/8.5), **zero survivors** after the chain,
usable FOV 313.1° [sim-predicted]; matcher on `scan_filtered` at 10.0 Hz
(2d, matched 99/99) / 10.8 Hz (isaac); isaac SLAM map 202×203 @ 2 cm.
Full tables: fleet repo, `docs/research-plan.md`.

## Quickstart (bench — [implemented, UNVERIFIED on hardware]; P0 verifies)

```bash test:hardware
# On the Pi (needs the physical robot; brings up sensors + safety, motors gated)
ros2 launch rasptank_bringup onboard_launch.py
# Per-subsystem isolation for the bench: lidar:=false imu:=false motors:=false
```

```bash test:hardware
# Ground station: check the link and the contract (needs the robot on the domain)
ros2 topic hz /robot2/scan          # expect ~10 Hz — record the real figure
ros2 topic hz /robot2/imu           # expect 76.9 Hz (the divider default)
```

Dev x86 profile: `SIMULATION=1` runs both drivers against their mocks
(scripted MPU6050 / recording motor backend) — the seam is the deliverable;
hardware day swaps backends, not code. NOTE: the sim sessions
(`rasptank_sim`/`rasptank_twin`) do NOT run these driver nodes at all — they
replace the whole hardware layer at the topic seam; `SIMULATION=1` exists
for driver-level dev and the test suites only.

Provisioning (blank SD → fleet-ready): `tools/provision_pi.py` —
implemented with `--dry-run`, diff-before-write, read-back verify, and a
fake-target self-test suite (`rasptank_bringup/test/test_provision_pi.py`).
**The flash phase stays gated on OI-06** (conflicting Zero 2W boot reports;
the flash-and-boot measurement decides the image) — the tool refuses to
pick an image and says why.

## Hardware assumptions — the P0 bench runbook seed

Everything the drivers embed that only the robot can verify. Each row is
[implemented, UNVERIFIED on hardware] until its check runs; the check column
is the bench runbook.

| # | Assumption (tag) | Embedded in | P0 verification |
|---|---|---|---|
| A1 | Motor pins EN 4/17, IN 26/21/27/18, BCM [vendor source] | `motor_hw.py` | tracks-free: each track spins when commanded alone |
| A2 | Forward = IN1 HIGH + IN2 LOW, both motors [vendor source trace] | `motor_hw.py forward_pins='in1'` | tracks-free: +x cmd rolls both tracks forward; else flip `forward_pins`/`invert_*` params |
| A3 | +wz (REP-103 CCW) = right track faster [provisional] | `drive.py mix()` | tracks-free: +wz spins right forward / left back |
| A4 | Software PWM @ 1 kHz drives the HAT acceptably [vendor source — their demo uses it] | `motor_hw.py PWM_HZ` | bench listen: no stall/whine pathology at low duty |
| A5 | H-bridge latch on driver SIGKILL — UNKNOWN, stays an OI | watchdog+deadman layers assume worst | kill -9 motor_bridge mid-command; watch tracks, time the deadman stop |
| A6 | MPU6050 @0x68 bus 1, WHO_AM_I=0x68 [kit docs; mpu6050Test.py:6] | `mpu6050.py` | `i2cdetect -y 1`; node starts and logs identity |
| A7 | ±250 dps / ±2 g scale factors [vendor datasheet] | `mpu6050.py` scales | hand-rotation witness vs C1 scan rotation (sensor_health pattern) |
| A8 | 50–100 Hz achievable over Pi Zero 2W I2C at DLPF 0x03 [estimate] | `mpu6050_node` timer | `ros2 topic hz /robot2/imu` from the GS, recorded |
| A9 | 5 s stationary bias capture, motion_std_max 0.02 rad/s [estimate] | `mpu6050_node` params | 5-session bias repeatability σ (research-plan P0) |
| A10 | rosdep keys `python3-smbus2`, `python3-rpi.gpio` resolve on noble/arm64 [assumed] | both package.xml | `rosdep resolve` during provisioning |
| A11 | sllidar_ros2 builds on Jazzy/arm64; C1 @460800 on /dev/ttyAMA0 (OI-09) | `lidar_launch.py`, provision src phase | P0: build, then `ros2 topic hz /robot2/scan` |
| A12 | laser_filters sector filter behaves on Pi/arm64 as measured on x86 [measured x86 sim only] | `scan_mask.yaml` + chain launch | `check_mask_active.py` against the real lidar (P1 bag) |
| A13 | Unit paths `/home/rasptank/rasptank_ws`, fleet domain 20 (D-09) | `systemd/*.service` | first boot: both units active; kill bringup — deadman survives |
| A14 | C1's ~800 mA typical spin-up current (vs 230 mA steady) survives on the freed ultrasonic port's 5 V tap [estimate — no rail current rating found for that tap; datasheet: `docs/datasheets/RPLIDAR_C1_datasheet.pdf` p.13] | wiring choice only, no driver code | power C1 from the intended tap WITH the IMU also running (bus-error check needs it up), watch for Pi brownout / MPU6050 I2C bus-error-count increments / C1 self-protection shutdown at motor-start; fallback is a verified regulated 5V/BEC supply within the C1's 4.8-5.2V input envelope, not an unqualified battery and not a code change |
| A15 | C1 zero-angle direction and its relation to the cable exit are UNRESOLVED [unknown — not in the datasheet's mechanical section] | nothing yet; `scan_mask.yaml` sectors and any forward-arc logic will depend on it | P0, with the robot stationary: place a single object at a known bearing and read which `/robot2/scan` index it lands in. **Hardware-only.** The sim twin authors its own lidar frame and is self-consistent by construction, so no simulation result is waiting on this and no sim number is invalidated by it |

## Hardware geometry — [measured, hand tape, 2026-08-11]

First tape measurements on the physical RaspTank. Hand tape, so read these as
±2–3 mm, and they are recorded to settle authored constants rather than to
replace a proper P1 survey.

| Quantity | Measured | Status |
|---|---|---|
| C1 scan plane height above ground | **≈ 0.10 m** | **CONFIRMS the authored `z=0.10`** |
| Chassis envelope (L × W × H, tracks included) | **0.20 × 0.16 × 0.07 m** | new datum |
| Lidar forward offset `x` | not measured | stays **[estimate]** at 0.08 |
| C1 zero-angle / cable convention | unresolved | A15, hardware-only |

**The scan height is the first authored constant on this robot to graduate from
[estimate] to [measured].** `rasptank_description/urdf/rasptank.urdf.xacro`
carried `xyz="0.08 0 0.10"` under a single `[estimate], P1 measures` comment
covering both numbers; the `z` half of that comment is now discharged and the
`x` half is not, so the comment distinguishes them rather than implying the
whole triple is still unverified.

### Cross-check: URDF chassis box vs the measured envelope

| Axis | URDF box | Measured envelope | Delta |
|---|---|---|---|
| length | 0.19 | 0.20 | 0.010 m |
| width | 0.14 | 0.16 | 0.020 m |
| height | 0.055 | 0.07 | 0.015 m |

Every axis is within the 0.02 m tolerance, so **the URDF is not regenerated and
`rasptank.usd` is not rebuilt.** The deltas also have an expected shape rather
than being noise: the URDF box models the chassis body, while the tape measured
the envelope *including the tracks*, which is exactly where a width difference
should appear and why width is the largest of the three.

### Cross-check: nav2 `robot_radius` — reported, not changed

`ground_station/.../nav2_robot2.yaml` pins `robot_radius: 0.12` with the comment
`[estimate — chassis half-diagonal]`. The measured envelope gives a
circumscribed radius of √(0.10² + 0.08²) = **0.128 m**, so the pinned value is
**0.008 m optimistic** — nav2 believes the robot is slightly smaller than it is.

Nothing is changed here. The parameter is pinned, a corridor gate is in flight
against it, and moving an inflation parameter mid-gate would invalidate the runs
it is being measured with. It is carried as an honest-scope line in corridor
ADR 0027 instead, and it matters most exactly where the corridor is narrowest.

## Style rules for this repo

- Evidence discipline is inherited from MicroROS and sharpened: bracket-tag
  every number; state negative results in bold; record rejected alternatives
  in the fleet repo's `docs/rejected-alternatives.md`.
- package.xml manifests tell the truth — the MicroROS vendor packages taught
  what lying manifests cost. Declared-ahead-of-implementation deps are marked
  as such in comments and pruned on divergence.
- Stubs fail loudly (`raise SystemExit('stub …')`) — a stub that silently
  does nothing is how a stub ends up in a launch file on a floor.

## Unattended sessions (operator asleep/away) — hard rules

These bind ANY session running without an operator who can answer. If unsure
whether a rule applies: it applies. They rank above task completion — a task
finished by breaking one of these is a failed task.

- **git is local-only tonight. `git push` does not exist.** No pushes, no PRs,
  no remote branch creation, no fetching-and-merging. Remotes are
  human-reviewed surfaces; nothing unreviewed leaves this machine. Morning
  review decides what publishes.
- **History is append-only.** New branch per session (`<purpose>-<date>`),
  one concern per commit, finding/OI IDs in messages. Never amend, rebase,
  `reset --hard`, `clean -fd`, or delete branches. A wrong commit is repaired
  by a new commit that says it repairs it.
- **A commit is a reliable checkpoint or it doesn't happen.**
  `colcon build --packages-select <touched>` plus the touched packages' tests
  green BEFORE each commit. Work that can't reach green stays uncommitted in
  the tree and is reported in the handoff doc — never committed "to save it".
  Session ends with a clean tree or a documented dirty one, nothing silent.
- **Isaac Sim is single-occupancy, machine-wide.** Two instances can take
  down the whole PC — killing every other session's work, not just yours.
  Before any `simctl start --backend isaac`: acquire `/tmp/fleet-isaac.lock`
  (write PID + session name; a lock whose PID is dead is stale and may be
  removed) AND verify no kit/isaac process is running. If busy: poll every
  5 min for max 45 min, then PARK every isaac-dependent task and continue
  with what doesn't need the GPU. Never launch a second instance to "check".
  On session end and on EVERY failure path: `simctl stop`, verify the
  process actually died, release the lock. Orphaned kit processes hold GPU
  memory for the next victim.
- **Domain hygiene**: scratch ROS_DOMAIN_ID per concurrent session (67/69
  convention). Domain 20 is the hardware fleet domain — never used unattended.
- **No hardware while unattended.** No flashing, no serial, no GPIO, nothing
  past `--dry-run`. Hardware requires the operator's hands within reach of
  the power switch (floor rules, D-08 consequence).
- **Resource check before long jobs.** Free disk before bag recording (cap
  and split bags — an unbounded bag fills the disk by 4am); free RAM before
  sim bringup (the 3-robot stack is ~1.75 GB [measured]).
- **Bounded retries.** The same command failing twice for the same reason
  closes that path: record it, move on. No retry loops.
- **Park, don't decide.** Judgment calls (safety semantics, OI status,
  anything touching D-nn/R-nn, preference questions) go to the handoff doc's
  "morning decisions" list. Evidence tags and OI-close rules apply at
  3am exactly as at 3pm.
- **The handoff doc is the one mandatory deliverable** — written even when,
  especially when, the session fails early.