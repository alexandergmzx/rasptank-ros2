# CLAUDE.md

Adeept RaspTank Pro — ROS 2 Jazzy packages for robot2 of the two-robot fleet.
System-level design lives in the fleet repo: `robot-fleet/docs/architecture.md`
(decisions D-nn, open items OI-nn). This file is the robot's hard truth.

**State (since the twin rebuild, 2026-08-16): everything is WRITTEN and the
twin is REBUILT ground-up. The description is modular xacro — own-CAD visual
meshes over measured-envelope primitive collisions, an ARTICULATED 4-joint
arm (pan/shoulder/elbow + mimic gripper; camera tilt separate) with stow as
a named config — and the full arm command path runs END TO END in BOTH sim
backends (contract seam `arm/joint_cmd`/`joint_state` echo/`enable`
interlock; gates G6–G10 green alongside the re-run G1'–G5'). Safety, sim
and twin are functional and gated; the hardware-touching code — motor path,
IMU driver, bringup, provisioning — is implemented against mockable seams
and tagged `[implemented, UNVERIFIED on hardware]`; the Pi's `arm_bridge`
remains the one stub (post-P4; its contract logic already exists tested in
`rasptank_base.arm_model`). OI-06 still gates the Pi; hardware day is a
VERIFICATION checklist (the assumptions table below), not an implementation
session.**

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
  OPEN); since the rebuild `rasptank_sensors/param/scan_mask.yaml` carries
  G3' `[sim-predicted 2026-08-16]` sectors from the ARTICULATED arm at its
  stow config (41.1° masked → usable FOV 318.9°; gate G10 first proved the
  cosmetic chassis mesh adds no sector), the laser_filters chain runs on
  them in BOTH sim backends, and the in-file procedure says how P1's
  `[bag-measured]` numbers replace them. The arm is a moving occluder when
  raised: arm motion stays INTERLOCKED during mapping (D-07) — but note
  the G4' real-arm rerun INVERTED the proxy-era degradation numbers
  (raising the arm returns aft FOV through the range-windowed mask;
  arm_occlusion_map.json says which poses instead intrude on the
  governor's forward arc). D-07's status is a fleet-docs matter; the
  interlock implementation is unchanged and starts disabled.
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
| sub | `robot2/arm/joint_cmd` | `sensor_msgs/JointState` | ≤20 Hz | RELIABLE — radians, name-addressed; sim-implemented since the rebuild, hardware post-P4 |
| pub | `robot2/arm/joint_state` | `sensor_msgs/JointState` | 5 Hz keepalive + per-command | RELIABLE — COMMANDED echo, `frame_id='commanded'` (open loop: no servo feedback); RSP's joint-state source |
| srv | `robot2/arm/enable` | `std_srvs/SetBool` | — | starts DISABLED; freeze-in-place on disable (D-07 interlock; G8-gated in sim, OI-05 bench half open) |
| sim | `robot2/arm/servo_target`, `robot2/sim/arm_ground_truth` | `sensor_msgs/JointState` | 50 / 20 Hz | sim-internal seam + debug truth; never cross to hardware |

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

Rebuild the asset after ANY include-closure change (xacro/meshes/arm_poses →
urdf_to_usd `--no-collision-from-visuals` → arena builder; the exact
invocations live in `rasptank_twin/usd/README.md` — written at the rebuild;
usd/ is gitignored, built artifacts only). This mandate SUPERSEDES the
pre-rebuild "within tolerance, not rebuilt" freeze. The arm: position
drives authored at arena build (stow-targeted, so a bare arena settles at
stow); `twin_arm_agent` owns the contract and feeds the runner via the
sim-internal `servo_target` seam; physics truth on `sim/arm_ground_truth`.
The twin's scan reaches consumers through `twin_scan_conditioner` — Isaac
FlatScan quirks (N−1 beams, −1.0 no-returns) are normalized there, never
worked around downstream. The conditioner NORMALIZES ONLY
(`out_topic:=scan_conditioned`); masking is the laser_filters chain's job
in both backends:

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
./tools/check_rasptank_contract.py --require-arm   # rates/QoS/frames incl. arm rows
./tools/check_mask_active.py                # occlusion mask demonstrably active
./tools/test_failsafe.py --domain 69        # deadman verdict suite, isolated domain
./tools/g6_arm_contract.py                  # arm contract parity (passive)
./tools/g8_arm_interlock.py                 # interlock clauses vs ground truth (active)
```

```bash test:skip
# Isaac-only arm gates (lock + isaac session; see usd/README.md):
./tools/g7_arm_tracking.py                  # commanded-vs-physics honesty numbers
./tools/g9_arm_envelope.py                  # pan x raise occlusion map (fresh spawn ONLY)
./tools/g10_mesh_occlusion_diff.py --primitives a.json --mesh b.json  # mesh-intrusion
```

```bash test:skip
# P6 preview (sim-only; floor rule: not before P2 numbers exist). Requires
# the sim bringup above; Nav2's cmd_vel is remapped into the GOVERNED pipe.
ros2 launch fleet_bringup robot2_nav_sim_launch.py
./tools/test_nav_governed.py    # goal via governor + mid-path override proof
```

Measured in sim 2026-08-16 (twin rebuild — supersedes the session-6 block,
which stays in git history): contract PASS both backends incl. arm rows
(2d 10.0/10.0/100.0 + arm 5.0 Hz; isaac 9.5/9.7/47–64 + arm 5.1 Hz);
failsafe MATCH (stops [450,460]/[510,520] ms same-day baseline);
mask-active PASS in BOTH backends on the G3' sectors — raw evidence
18.0/19.6–20.0/9.6–10.0/9.5–10.0 beams/rev, **zero survivors**, usable FOV
318.9° [sim-predicted]; G5' straight 99.9%, pivot 26.8% (named finding:
arm-chain mass); G7 step settle 0.36 s / ramp lag ~155 ms (the open-loop
honesty numbers); G8 five interlock clauses PASS both backends; G9 25-pose
envelope (13 poses intrude the governor forward arc); G10 mesh-intrusion
PASS. G4' real-arm rerun: stowed 24.8 mm median vs sweeping 6.2–6.3 mm —
DIRECTION INVERTED vs the retired proxy (methodology artifact; see
architecture.md §9b rebuild block). Full tables: fleet repo,
`docs/research-plan.md`.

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
is the bench runbook — the executable version lives in
[`docs/day0-runbook.md`](docs/day0-runbook.md), with
[`docs/hardware-rules.md`](docs/hardware-rules.md) as its non-negotiable
preconditions and [`docs/pi-hardware-triage.md`](docs/pi-hardware-triage.md)
for when a board won't boot ([`docs/`](docs/README.md) indexes all four).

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
| A15 | C1 zero-angle: **now has a [vendor datasheet] prior (2026-08-16 web research)** — Fig 2-4 p.11 documents 0° dead-ahead, CW-increasing, left-hand frame, with the cable exiting the OPPOSITE face (Fig 4-1's index mark); sllidar_ros2 flips to REP-103 CCW (`M_PI - angle`), so cable-aft mounting puts ROS 0 rad at robot +x. Still UNVERIFIED on this unit | `scan_mask.yaml` sectors and any forward-arc logic depend on it | P0, with the robot stationary: place a single object at a known bearing and read which `/robot2/scan` index it lands in — now a CONFIRMATION of the datasheet convention rather than a blind search. **Hardware-only**; the sim twin authors its own lidar frame, so no sim number waits on this |
| A16 | Physical joint ↔ PCA9685 channel map: ch0 pan / ch1 shoulder / ch2 elbow / ch3 gripper / ch4 camera tilt [vendor source: webServer.py runtime `singleServo()` calls — its `servoPosInit()` initConfig IDs are OFFSET BY ONE, vendor inconsistency, runtime map treated as authoritative] | future hardware `arm_bridge` only (the sim stack speaks joint names; OI-11 arm half) | post-P4 bench: command each channel alone at low travel, watch which joint moves |
| A17 | Servo count↔angle: ~2.556 counts/deg about neutral 300 [vendor source: functions.py pwmGenOut]; neutral 300 is NOT the midpoint of RPIservo's [100,560] — vendor calibration internally inconsistent | future `arm_bridge` count table; URDF limits derive from it | post-P4 bench: per-joint count→angle fit (protractor/photo), replaces 2.556 with [measured] |
| A18 | Per-servo direction signs: vendor files disagree (servo.py 1,0,1,1,0 vs RPIservo.py all-1) [vendor source, contradictory] | future `arm_bridge` sign table | post-P4 bench: same single-channel test as A16 records signs |
| A19 | Camera-tilt mount point (chassis-front, below scan plane) is [estimate]; the real bracket may sit elsewhere (arm-end?) | `arm.xacro` camera chain; G3'/G9 show no camera sector at the authored pose | attended eyes-on check of the physical robot; move the chain in `arm.xacro` if wrong (occlusion gates re-run per the usd/README mandate) |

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

**The scan height is the first authored constant on this robot to graduate
from [estimate] to [measured] — and the rebuild (2026-08-16) exposed and
fixed a FRAME CONFLATION in how it was recorded.** The tape measured 0.10 m
above GROUND; the pre-rebuild URDF carried `z=0.10` relative to BASE_LINK
(which rides 0.05 above ground), so the twin's scan plane actually sat
0.15 m above the floor while this file claimed the tape "confirms the
authored z=0.10". The C1 datasheet stack-up settles the ground-frame
reading: envelope top 0.070 [measured] + 29.8 mm laser height above the C1
base [vendor datasheet, Fig 4-1 p.18] = 0.0998 m. The rebuilt URDF encodes
`lidar_z = 0.10 (ground) − ride_height` (= 0.05 rel base_link) and the
whole occluder stack shifted down with it — relative occlusion geometry
unchanged, absolute heights now honest. `x=0.08` stays [estimate]; P1
measures (ADR 0027: the corridor-degenerate axis).

### Cross-check: URDF chassis box vs the measured envelope

| Axis | URDF box | Measured envelope | Delta |
|---|---|---|---|
| length | 0.19 | 0.20 | 0.010 m |
| width | 0.14 | 0.16 | 0.020 m |
| height | 0.055 | 0.07 | 0.015 m |

**Superseded at the rebuild (2026-08-16):** the freeze this paragraph used
to record ("within 0.02 m tolerance, not regenerated") no longer applies —
the rebuilt collision box IS the measured envelope (0.20×0.16 footprint,
top at 0.070; underside clearance [estimate]), the visual is the owner's
own CAD meshes fit-scaled onto it (non-evidence, G10-gated), and
`rasptank_twin/usd/README.md`'s rebuild mandate replaces the freeze: any
include-closure change regenerates the USD. The deltas' expected shape
(tape includes tracks) is now moot — the envelope is authored as measured.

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