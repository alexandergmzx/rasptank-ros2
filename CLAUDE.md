# CLAUDE.md

Adeept RaspTank Pro — ROS 2 Jazzy packages for robot2 of the two-robot fleet.
System-level design lives in the fleet repo: `robot-fleet/docs/architecture.md`
(decisions D-nn, open items OI-nn). This file is the robot's hard truth.

**State (since session 2): `rasptank_safety` and `rasptank_sim` are
FUNCTIONAL and gated in simulation; the hardware-touching packages
(`rasptank_base`, `rasptank_sensors` drivers, provisioning) remain STUBS —
they need the robot, and OI-06 gates the Pi.** Every number below is tagged
`[measured]`, `[vendor claim]`, or `[estimate]`; a number without provenance
is a bug. Simulation numbers validate the STACK, never the robot.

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
  freed ultrasonic port. [verified] No serial console, no other UART users.
- **I2C bus 1 is shared three ways, no conflict** [verified from kit docs]:
  PCA9685 servos @0x40, MPU6050 @0x68, OLED @0x3C.
- **GPIO occupancy** (pin-map source of truth: the frozen vendor fork
  `Adeept_RaspTankPro`): motors 4/17/26/21/27/18 · line tracker 19/16/20 ·
  switches 5/6/13 · I2C 2/3 · UART 14/15. Freed and out of scope: 12 (WS2812
  disconnected), 11/8 (ultrasonic disconnected).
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
  [observed]. **Sector angles are NOT MEASURED** (OI-02);
  `rasptank_sensors/param/scan_mask.yaml` is deliberately empty of numbers
  until the P1 static-bag measurement. The arm is a moving occluder when
  raised: arm motion is INTERLOCKED during mapping (D-07), not masked.
- **Namespacing**: this robot is `robot2` in the existing yahboomcar_multi
  scheme — namespace as a launch arg, frames `robot2/<frame>`, `map`
  unprefixed. No parallel scheme.

## Topic contract (planned — nothing publishes yet)

Onboard (Pi), namespace `robot2`:

| Direction | Topic | Type | Rate | QoS |
|---|---|---|---|---|
| pub | `robot2/scan` | `sensor_msgs/LaserScan` | ~10 Hz [vendor claim, MEASURE at P0] | BEST_EFFORT |
| pub | `robot2/scan_filtered` | `sensor_msgs/LaserScan` | = scan | BEST_EFFORT |
| pub | `robot2/imu` | `sensor_msgs/Imu` | 50–100 Hz [design target] | BEST_EFFORT |
| sub | `robot2/cmd_vel_raw` | `geometry_msgs/Twist` | ≤20 Hz | RELIABLE |
| local | `robot2/cmd_vel` | `geometry_msgs/Twist` | 20 Hz [estimate] | RELIABLE — governor→deadman→motor_bridge, does not need to cross the link |

Ground-station side (scan matcher `robot2/odom_laser`, EKF, TF): fleet repo,
`fleet_bringup`. The Pi broadcasts **no TF**.

The MicroROS BEST_EFFORT trap applies fleet-wide: a RELIABLE subscriber on a
BEST_EFFORT sensor topic silently receives nothing.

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
no-returns) are normalized there, never worked around downstream.

## Quickstart — simulation (works today; no hardware)

```bash test:lifecycle
# From the fleet workspace (ground_station/, the sole fleet environment —
# Amendment A2.3), on a scratch domain with the UDP-only DDS profile (OI-13):
export ROS_DOMAIN_ID=67 FASTDDS_DEFAULT_PROFILES_FILE=$PWD/fastdds_udp_only.xml
ros2 launch fleet_bringup robot2_sim_bringup_launch.py     # fake robot + REAL stack
```

```bash test:auto
./tools/check_rasptank_contract.py          # rates/QoS/frames vs the contract table
./tools/test_failsafe.py --domain 69        # deadman verdict suite, isolated domain
```

Measured in sim 2026-08-07: contract PASS (scan 10.0 Hz, imu 97.8 Hz,
BEST_EFFORT); failsafe verdict-class parity with the Yahboom suite MATCH
(latched runaway without deadman; 420–490 ms stops with it). Full tables:
fleet repo, `docs/research-plan.md`.

## Quickstart (bench — once P0 lands; today these are the intended commands)

```bash test:hardware
# On the Pi (needs the physical robot; brings up sensors + safety, motors gated)
ros2 launch rasptank_bringup onboard_launch.py
```

```bash test:hardware
# Ground station: check the link and the contract (needs the robot on the domain)
ros2 topic hz /robot2/scan          # expect ~10 Hz — record the real figure
ros2 topic hz /robot2/imu           # expect 50–100 Hz
```

Provisioning (blank SD → fleet-ready): `tools/provision_pi.py` — currently a
design stub **gated on OI-06** (Ubuntu 24.04 on the Zero 2W has conflicting
field reports; the flash-and-boot test decides the path).

## Style rules for this repo

- Evidence discipline is inherited from MicroROS and sharpened: bracket-tag
  every number; state negative results in bold; record rejected alternatives
  in the fleet repo's `docs/rejected-alternatives.md`.
- package.xml manifests tell the truth — the MicroROS vendor packages taught
  what lying manifests cost. Declared-ahead-of-implementation deps are marked
  as such in comments and pruned on divergence.
- Stubs fail loudly (`raise SystemExit('stub …')`) — a stub that silently
  does nothing is how a stub ends up in a launch file on a floor.
