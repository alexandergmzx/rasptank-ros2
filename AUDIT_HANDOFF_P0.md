# Adversarial audit handoff — P0 preparation session

Date: 2026-08-09  
Scope audited: research for OI-06/OI-09/C1 power, simulation rehearsals,
bench cards A1–A14/P1/P3, and the proposed P0 bench-day plan.  
Hardware status: no code has run on the physical RaspTank.

## Verdict

**The proposed P0 plan is not executable as written.**

The three highest-risk assumptions are:

1. The independent onboard deadman protects `/robot2/cmd_vel`; it currently
   watches `/cmd_vel` instead.
2. The freed ultrasonic 5 V tap can supply the C1 startup transient within the
   lidar's voltage/ripple limits; this is wholly unmeasured.
3. Ubuntu Server 24.04 arm64 can boot and survive provisioning/build pressure
   on the 512 MB Zero 2 W with the proposed zram setup; OI-06 remains open and
   the proposal does not match the provisioning script.

## BLOCKER findings

### B-01 — The deadman is disconnected from the motor command topic

Locations:

- `rasptank_bringup/systemd/rasptank-safety.service:18`
- `rasptank_safety/rasptank_safety/cmd_vel_deadman.py:2-7,33,47-49`
- `../../docs/bench-cards/A5.md:32-41`
- `../../docs/bench-cards/A13.md:22-29`

Claim:

> the deadman's stop mechanism is publishing a zero-velocity command on the
> same topic `motor_bridge` subscribes to

Why it fails: the service starts `cmd_vel_deadman` with no namespace. Its
relative `cmd_vel` therefore resolves to `/cmd_vel`; the namespaced motor
bridge subscribes to `/robot2/cmd_vel`. A13 can pass—unit alive, correct DDS
domain—while the safety function is completely disconnected.

Minimal fix: run the service under `/robot2`, then make A13 verify the actual
publisher/subscriber endpoints and demonstrate a bounded stop on
`/robot2/cmd_vel`, rather than checking only process survival.

### B-02 — A1–A5 can leave tracks energized without a local recovery path

Locations:

- `../../docs/bench-cards/A1.md:13-28`
- `../../docs/bench-cards/A2.md:14-24`
- `../../docs/bench-cards/A3.md:10-25`
- `../../docs/bench-cards/A4.md:12-27`
- `../../docs/bench-cards/A5.md:14-26,49-64`

Claim:

> does ANY path (deadman, systemd, or nothing) bring the tracks to a stop
> within a bounded time

Why it fails: A1–A4 lack `try/finally`; an interrupt or exception after
`set_tracks()` can skip `stop()` and `close()`. A5 deliberately SIGKILLs the
only process able to clear GPIO but gives no numeric cutoff time, local
observer, or explicit requirement that the power switch be immediately
reachable. “Bounded” is not falsifiable.

Minimal fix: require tracks clear, a local observer, accessible power cutoff,
a predeclared maximum exposure time, and exception-safe cleanup before any
motor is energized.

### B-03 — A12 starts motors during a sensor-only check

Location: `../../docs/bench-cards/A12.md:15-18`

Claim:

> `ros2 launch rasptank_bringup onboard_launch.py &`

Why it fails: `onboard_launch.py` defaults `motors:=true`, exposing the motor
bridge to commands on the fleet domain during a lidar/filter test.

Minimal fix: explicitly launch with `motors:=false` and keep the hardware
motor power gated throughout sensor tests.

### B-04 — A14 neither measures the power claim nor specifies a safe fallback

Location: `../../docs/bench-cards/A14.md:14-40`

Claims:

> no Pi reboot, no MPU6050 I2C bus errors coincident with lidar spin-up, no C1
> self-protection shutdown

> direct battery/BEC tap for the C1

Why it fails:

- Absence of a visible failure does not measure startup peak, duration, rail
  voltage, ripple, or tap margin.
- The card launches only the lidar, so `/robot2/imu/health` is not generated.
- The health topic is `Float32MultiArray`; it has no named `bus_errors` field.
- “Direct battery” is unsafe unless it means a verified regulated 5 V source
  within the C1's 4.8–5.2 V input envelope.

Minimal fix: require a current probe/shunt and oscilloscope at the C1 connector,
and permit only a verified regulated 5 V supply/BEC as the fallback.

### B-05 — P1 would close OI-02 without measuring the range bounds

Locations:

- `../../docs/bench-cards/P1-occlusion-bag.md:23-36,63-77`
- `rasptank_sensors/param/scan_mask.yaml:8-20`
- `tools/check_twin_occlusion.py:85-118`

Claims:

> retag `[sim-predicted] -> [bag-measured]`

> Replace every angle/range below with the `[bag-measured]` values ... close
> OI-02

Why it fails: the tool derives angular sectors by comparing median range with
the fixed `--self-range 0.30`. It never derives per-sector `range_min` or
`range_max`, so the 0.30 m configuration would remain sim-derived. Persistent
no-return beams are also treated as self-hits, which is not unique evidence of
a chassis occluder on real C1 data.

Minimal fix: keep OI-02 open until repeated hardware bags establish both the
angular and range bounds and document how real no-return/dropout beams are
handled.

### B-06 — Simulation noise is promoted to a hardware tolerance

Location: `../../docs/bench-cards/P1-occlusion-bag.md:56-66`

Claim:

> This is the real-world calibration for P1's tolerance judgment call: on
> hardware, expect sub-1° boundary noise

Why it fails: both compared datasets are from the same unchanged twin geometry.
Simulation-to-simulation quantization cannot establish C1 hardware
repeatability and may not be used to decide a hardware pass.

Minimal fix: retain the value only as `[sim-predicted]`; establish tolerance
from repeated stationary hardware bags.

### B-07 — P3 has no independent reference for the claimed drift metrics

Location: `../../docs/bench-cards/P3-teleop-mapping.md:85-90`

Claim:

> that computation happens from the REAL bag's matcher-vs-nothing comparison

Why it fails: a matcher compared with “nothing” supplies no independent
distance, rotation, or endpoint truth. Drift per metre and per 360° cannot be
calculated from matcher output alone, so this procedure could falsely close
OI-04 with unsupported values.

Minimal fix: require an independently surveyed loop/endpoint or external
motion reference and define the calculation before P3.

### B-08 — The OI-06 prerequisite has no executable measurement procedure

Locations:

- `../../docs/p0-session-plan.md:10-16`
- `tools/provision_pi.py:196-204`

Claim:

> Try Candidate 1 ... the measurement itself is what closes (or doesn't close)
> OI-06

Why it fails: there is no exact image URL/version/checksum, flash command,
first-boot observation, arm64 check, RAM/OOM record, or falsifiable pass
criterion. `phase_flash()` explicitly refuses to choose or flash an image.
OI-06 blocks every later step, so P0 cannot begin from this plan.

Minimal fix: add a dedicated OI-06 hardware card containing the exact artifact
and recorded boot/OOM criteria while preserving the rule that only hardware
measurement selects the image.

### B-09 — UART availability is falsely labelled hardware-verified

Locations:

- `CLAUDE.md:44-46`
- `tools/provision_pi.py:51-58,207-209`

Claim:

> `[verified] No serial console, no other UART users.`

Why it fails: no code has run on the Pi. Provisioning appends
`dtoverlay=disable-bt` and strips only two exact kernel tokens. It does not
verify or disable `serial-getty@ttyAMA0`, `hciuart`, other console spellings,
or confirm post-boot ownership of `/dev/ttyAMA0`.

Minimal fix: retag this as unverified and add post-boot service, command-line,
device, and ownership checks before A11.

## MAJOR findings

### M-01 — The research deliverable lacks exact links

Location: `../../docs/research-log.md:1-6`

Claim: `../../docs/oi06-flash-candidate-proposal.md:8` says to “follow the
links there.”

Why it fails: the source column contains bare domain/path text rather than
clickable exact URLs. The Adeept row cites only “web search” and unspecified
ManualsLib documents. Most access dates can be inferred from the section
header, but the exact retrieved artifacts cannot.

Minimal fix: attach exact URLs and access dates to each row and retain a hash
for downloaded PDFs.

### M-02 — OI-06 sources are mismatched, misquoted, or over-weighted

Locations:

- `../../docs/research-log.md:94-101`
- `../../docs/oi06-flash-candidate-proposal.md:13-22,72-89`

Claims:

> Three independent sources on Ubuntu 24.04 arm64 + Pi Zero 2W (512 MB)

> Zero 2 W was certified with Ubuntu 21.10/22.04-era server — predates Noble

> can turn 3h into 3 weeks ... cross-compile instead

Why they fail:

- [REP-2000](https://www.ros.org/reps/rep-2000.html) establishes the
  Noble/arm64 Jazzy platform, not Zero 2 W bootability or 512 MB sufficiency.
- The current [Canonical certification
  entry](https://ubuntu.com/certified/202201-29909) lists Ubuntu Core 24. Core
  24 is not Ubuntu Server 24.04 and does not close OI-06, but the description
  of the source is false.
- The current [Zbotic
  article](https://zbotic.in/raspberry-pi-ros2-ubuntu-vs-raspbian/) does not
  contain the quoted “3h into 3 weeks” phrase or explicit cross-compilation
  instruction.
- The cited [Linuxblog zram
  recipe](https://linuxblog.io/raspberry-pi-performance-add-zram-kernel-parameters/)
  is for a Pi 4 with 1 GB, not a 512 MB Zero 2 W.
- The [Raspberry Pi forum
  thread](https://forums.raspberrypi.com/viewtopic.php?t=371534) and
  [mvysny report](https://mvysny.github.io/ubuntu-rpi/) concern the exact board
  but remain single-user, undiagnosed field reports.

Minimal fix: correct the citations, count only exact-board evidence, and tag
all configuration/hardware transfer conclusions as estimates.

### M-03 — The Pi 5 build report does not make OI-09 low-risk on this robot

Location: `../../docs/research-log.md:29-37`

Claim:

> the build itself is low-risk on Jazzy/arm64 ... the build-correctness result
> should transfer

Why it fails: [issue
#54](https://github.com/Slamtec/sllidar_ros2/issues/54) is one Pi 5 build
report. It does not test the Zero 2 W's RAM, `/dev/ttyAMA0`, the C1 at runtime,
or the project's exact OS image. Successful compilation also does not establish
that warnings have no functional effect.

Minimal fix: treat the report as a weak estimate only. OI-09 correctly remains
open for the actual Pi/C1 build and run.

### M-04 — The claimed first-seconds lidar protection does not exist

Locations:

- `../../docs/research-log.md:38-42`
- `../../docs/bench-cards/A11.md:42-48`
- `rasptank_bringup/launch/onboard_launch.py:40-75`

Claim:

> the existing bring-up sequencing ... likely already absorbs it

Why it fails: lidar, filtering, governor, IMU, and motor bridge are launched
concurrently. There is no timer, lifecycle transition, or scan-validity gate.
[Issue #38](https://github.com/Slamtec/sllidar_ros2/issues/38) is itself one
unresolved user report with no maintainer response.

Minimal fix: do not claim existing coverage; keep the behavior unverified
until measured and explicitly gated.

### M-05 — The vendor frequency envelope was converted into an unsupported gate

Locations:

- `../../docs/research-log.md:49-56`
- `../../docs/bench-cards/A11.md:27-33`

Claim:

> 9.5-10.5 Hz ... the tighter <5%-fluctuation band around 10 Hz typical

Why it fails: the exact C1M1-R2 [Slamtec
datasheet](https://www.slamtec.ai/wp-content/uploads/2023/11/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf)
specifies 8–12 Hz, 10 Hz typical, and separately says stationary frequency
fluctuation is below 5%. It does not require every stationary unit to operate
within 5% of the typical value.

Minimal fix: use 8–12 Hz as the vendor gate and record stability around the
hardware's measured mean separately.

### M-06 — The zram proposal is unsupported and disagrees with provisioning

Locations:

- `../../docs/oi06-flash-candidate-proposal.md:39-49`
- `tools/provision_pi.py:60-65,212-220`

Claim:

> it is the right zram recipe regardless of which OS wins

Why it fails: that conclusion is transferred from different hardware. The
actual script uses `PERCENT=50`—approximately 256 MB on a 512 MB board
[calculated]—and none of the four proposed sysctls. It installs `zram-tools`
through apt before zram is active, contrary to the “before any package work”
wording. Candidate 2's purported service-stripping pass is not defined or
implemented.

Minimal fix: label the recipe as an estimate and make the procedure describe
the configuration that will actually run.

### M-07 — P1/P3 commands are not copy-paste executable

Locations:

- `../../docs/bench-cards/P1-occlusion-bag.md:19-26`
- `../../docs/bench-cards/P3-teleop-mapping.md:31-40`

Why they fail:

- `tools/check_twin_occlusion.py` and the fleet-level
  `tools/robot2_sim_gate.py` lack executable permission despite being invoked
  with `./...`.
- `--domain <scratch>` is a Bash syntax error.
- No single working directory makes both
  `../yahboomcar-ros2/tools/simctl` and `./tools/robot2_sim_gate.py` resolve.
- `simctl` exports the requested domain only to processes it starts; the bag
  recorder, gate, and map saver remain on the caller's domain unless the shell
  exports it.
- The recorder is backgrounded without retaining its PID. Ctrl-C at a later
  prompt does not reliably send SIGINT to that background process.

Minimal fix: state an exact working directory and numeric domain, propagate
`ROS_DOMAIN_ID`, invoke files through Python or correct their modes, and retain
the recorder PID for explicit SIGINT/finalization.

### M-08 — The required reference teleop bag is absent

Location: `../../docs/bench-cards/P3-teleop-mapping.md:3-5,53,63-67`

Claim:

> produces a comparison artifact (bag + saved map)

Why it fails: no `p3_rehearsal_bag` exists in the audited workspace, and the
run was scripted rather than teleop. Without the bag or signed metric output,
the rates, covariance, distance, and topic-count claims cannot be reproduced.

Minimal fix: preserve the reference bag outside Git with a durable location
and hash, or provide a reproducible artifact manifest.

### M-09 — ROS graph replay was not rehearsed

Locations:

- `../../docs/bench-cards/P1-occlusion-bag.md:23-26`
- `../../docs/bench-cards/P3-teleop-mapping.md:31-40`

Why it fails: P1 uses `rosbag2_py.SequentialReader`, for which QoS overrides,
`/clock`, and `use_sim_time` are correctly irrelevant. It therefore does not
test replay through `laser_filters`, the matcher, EKF, or SLAM. P3 supplies no
replay procedure, BEST_EFFORT QoS policy, `ros2 bag play --clock`, or
`use_sim_time` configuration.

Minimal fix: distinguish offline direct analysis from ROS middleware replay
and document the latter if the bag is intended to reproduce the pipeline.

### M-10 — A3/A4 failure actions do not match real parameters or semantics

Locations:

- `../../docs/bench-cards/A3.md:30-36`
- `../../docs/bench-cards/A4.md:29-44`
- `../../docs/p0-session-plan.md:81-87`

Claims:

> negate `wz` upstream of `drive.py`

> raise `DriveConfig.min_effort`

Why they fail: there is no upstream yaw-negation parameter, and negating a
REP-103 command in governor/teleop would hide an unresolved side/sign error.
`min_effort` is a motor-bridge parameter, but A4's direct `GpioHBridge` sweep
does not use `DriveConfig`; changing the class default is code, not the
claimed parameter flip. A4 also expects smooth rotation at every duty while
allowing a minimum duty below which the motor stalls.

Minimal fix: isolate A1/A2/frame causes before prescribing a yaw correction,
and apply any measured stiction threshold through the actual ROS parameter
path.

### M-11 — A7–A9 do not execute the claimed IMU validation

Locations:

- `../../docs/bench-cards/A7.md:13-38`
- `../../docs/bench-cards/A8.md:13-37`
- `../../docs/bench-cards/A9.md:13-43`

Why they fail:

- A7 uses an uninstrumented hand rotation and assumes yaw is sensor Z and
  gravity is +Z before OI-01 establishes the mount and axes.
- A8 refers to a “5 kHz effective ceiling”; the configured MPU6050 internal
  rate is 1 kHz. Five kilohertz is the C1 sample rate.
- “Within a few percent” and “no large gaps” are not numeric pass criteria.
- A8 can start a duplicate node if the A6 instance remains running.
- A9 does not tell the operator to terminate Part 1 before Part 2 and records
  only one stationary run, not the five-session repeatability required by the
  research plan.

Minimal fix: resolve OI-01 first, use an independent angular reference, define
numeric rate/gap limits, manage processes explicitly, and run the required
number of stationary captures.

### M-12 — A10 checks rosdep mapping, not arm64 installability

Location: `../../docs/bench-cards/A10.md:22-29`

Claim:

> both keys resolve to installable apt packages on the actual provisioned OS

Why it fails: `rosdep resolve` establishes the OS/distro mapping but not
architecture-specific package availability. `rosdep install --simulate`
prints installer actions; it is not an apt installability proof.

Minimal fix: separately verify that the selected packages have installable
arm64 candidates on the flashed image.

### M-13 — A11 is not an executable or diagnostic build card

Location: `../../docs/bench-cards/A11.md:12-48`

Claim: clone, build, launch, then run `ros2 topic hz`.

Why it fails: provisioning already clones the repository, so another clone
may fail. Neither path pins a commit despite a provisioning comment calling it
pinned. Dependencies, zram, UART permissions, and serial-console state are not
verified. The foreground `ros2 launch` prevents the following rate command in
the same shell. A build failure is prematurely attributed to RAM and routed to
cross-compilation despite other possible causes.

Minimal fix: use a pinned existing checkout, verify prerequisites first, run
launch/rate checks in explicitly separate processes, and branch failures using
observed evidence.

### M-14 — Functional code was written outside the stated scope

Locations:

- `tools/_bagread.py`
- `tools/check_mask_active.py`
- `tools/check_twin_occlusion.py`

Claim: the session scope was research, simulation rehearsal, cards, and a P0
proposal.

Why it fails: commit `9a0a0d5` added a new bag-reading module and materially
refactored two executable tools—134 inserted lines—with no tests for the new
bag path.

Minimal fix: record the scope deviation and require a separate reviewed
implementation task before treating the tooling as qualified.

### M-15 — Evidence tags are incomplete or outside the allowed taxonomy

Representative locations:

- `../../docs/research-log.md:29-30`
- `../../docs/bench-cards/A1.md:22-26`
- `../../docs/bench-cards/A5.md:17-26`
- `../../docs/bench-cards/A7.md:20-35`
- `../../docs/bench-cards/A10.md:3-25`
- `../../docs/bench-cards/README.md:9-13`

Defects:

- `[reported]`, `[assumed]`, `[provisional]`, `[design]`, `[kit docs]`, and
  `[mask-encoded]` are used instead of the required evidence categories.
- Pi 5 build time/package/warning counts and the C1 “1–2 s” report have only a
  check date, not an evidence tag.
- A1–A5 duties, rates, and exposure durations are untagged operational
  quantities.
- A7 hand-motion values, A8's “few percent,” A9's nudge time, A12 delays, P1
  duration/0.30 m threshold, and A13's 762 ms precedent lack compliant
  provenance at the point of use.
- A4's “thin high-pitched tone is normal” and smooth-operation expectation do
  not terminate in the cited vendor source.
- README says “No new tags are invented here,” contrary to the cards.

Minimal fix: tag every quantitative stimulus, threshold, result, and transfer
inference using the approved taxonomy and name the instrument for every
`[measured]` result.

## MINOR findings

### m-01 — Repeated values drift or contain arithmetic errors

Locations:

- `../../docs/bench-cards/P1-occlusion-bag.md:49-64`
- `../../docs/architecture.md:373-379`
- `../../docs/bench-cards/P3-teleop-mapping.md:44-57`

Defects:

- P1 says three of four sectors match to a tenth; only two are exact across
  all three columns.
- The displayed G3 widths sum to 46.9°, but the total is 46.8°; the related
  313.2°/313.1° FOV values drift between files.
- 12.279 m divided by 7.99 m is approximately 1.54×, not “~4×.”
- The retained PGM is 256×345, but contains 3,366 black and 56,565 free pixels;
  the table claims 3,308 and 56,561. A snapshot-time difference is possible,
  but the missing bag/log prevents verification.
- Baud 460800, RAM 512 MB, and the vendor 8–12/10 Hz figures are otherwise
  consistent.

Minimal fix: regenerate totals from retained artifacts and explicitly label
snapshot-time differences.

### m-02 — The bench-card index is stale

Location: `../../docs/bench-cards/README.md:35-53`

Claim: bench order follows “A1→A13,” while A14 has been added to P0.

Minimal fix: update the stated range and source-of-truth wording.

No NIT-only findings were identified.

## Per-card disposition

| Card | Audit result |
|---|---|
| A1–A4 | Commands are plausible after setup, but unsafe cleanup/cutoff and tag defects make them unsuitable for hardware execution. |
| A5 | Unsafe and non-falsifiable; also assumes a deadman connection that does not exist. |
| A6 | ROS syntax and identity logic are plausible; exact hardware identity remains unverified. |
| A7 | Does not isolate scale and assumes an unresolved IMU mounting/axis convention. |
| A8 | Contains the wrong 5 kHz claim, a nonnumeric criterion, and process-management gaps. |
| A9 | Does not perform five-session repeatability and risks duplicate node instances. |
| A10 | Commands are valid but do not establish arm64 package availability. |
| A11 | Foreground sequencing, source pinning, permissions, and failure diagnosis are broken. |
| A12 | Starts motors and treats sim-derived sectors as expected hardware truth. |
| A13 | Commands are valid, but its criterion misses the actual namespace failure. |
| A14 | Does not measure current/voltage and gives an unsafe fallback. |
| P1 | Direct bag reading correctly avoids replay QoS/clock requirements, but command execution, range derivation, and closure logic are broken. |
| P3 | Shell/path/domain/termination steps are broken; the bag and hardware ground truth are absent. |

## Checks that passed

- OI-06 and OI-09 remain open; neither is claimed closed by research or
  simulation.
- Wheel-command odometry, Docker, and MPU6050-as-heading were not reopened.
- Exact C1 vendor values—460800 baud, 8–12 Hz/10 Hz typical, 800 mA typical
  startup, and 230/260 mA steady—match the C1M1-R2 datasheet.
- `/robot2/...` topic names and global `/tf`/`/tf_static` names are consistent.
- P1's direct `SequentialReader` path genuinely does not need QoS overrides or
  simulated clock. It does not exercise graph replay.
- No card deliberately assigns a stop function to WiFi. The actual onboard
  deadman connection is nevertheless defective.

## Missing bench-day prerequisites and evidence

- Instrumented C1 startup current, transient duration, rail voltage, and
  ripple measurement against the tap's rating.
- `/dev/ttyAMA0` ownership, `dialout` membership, udev/device permissions, and
  UART logic-level checks.
- Full serial-console/getty/Bluetooth UART disablement and post-boot proof.
- Exact OI-06 image, checksum, flashing, boot, arm64, OOM, swap/zram, and result
  record.
- Asserted zram size/activity before the first apt/colcon memory-pressure
  operation.
- Zero 2 W thermal soak, frequency/temperature logs, undervoltage/throttling
  flags, and OOM evidence under sustained load.
- Chrony commands and a numeric clock-offset acceptance threshold.
- Propagation of `ROS_DOMAIN_ID` and the DDS profile to both Pi systemd units
  and all ground-station processes.
- Local power-switch operator and cutoff timing for every motor test.
- Hardware finite-return/scan-quality gate; A11 checks only rate.
- OI-01 mount/axis inspection before interpreting A7.
- Retained P1/P3 bags or hashes and raw instrument/log metadata supporting the
  tabulated results.

## Items requiring manual verification

- All physical behavior: no code has run on the robot.
- P1/P3 rehearsal metrics: the corresponding bags and raw logs are absent from
  the audited workspace.
- Historical Zbotic content, if the page changed before this audit; the current
  page does not support the quotation.
- The mvysny page's claimed last-update date, which is not visibly established
  by the current page.
- The exhaustive claim that no Adeept manual, schematic, BOM, or regulator
  document publishes a 5 V tap rating. Accessible material did not expose one,
  but the negative claim remains **NEEDS-MANUAL-CHECK**.
- Historical “never released into any rosdistro” claims for sllidar and rf2o.
  Current Jazzy package metadata shows no sllidar binary, but “never” requires
  a rosdistro-history audit.
- Exact Pi 5 architecture/image details beyond the issue reporter's text and
  every C1 runtime claim on Jazzy/arm64.

## Handoff rule

Do not execute P0 on hardware from the current cards. Resolve B-01 through
B-09, then re-audit the resulting cards before energizing motors or powering
the C1 from the ultrasonic tap. Research or simulation may refine estimates,
but only hardware measurement may close an open item.
