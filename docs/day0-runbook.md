# Day 0 runbook — blank SD to a robot that answers `ros2 topic hz`

Written 2026-08-17, **hardened 2026-08-18 after the first real bench session**
(which ended with a board that booted once and then went permanently dark —
see [day0-session-log.md](day0-session-log.md)). Branch
`twin-rebuild-2026-08-16` is the Pi's pinned deploy branch (see §0).

This document is the procedure that RESOLVES **OI-06** (does Ubuntu 24.04 boot
on the Zero 2W at all) and produces the first evidence for **OI-09**
(sllidar_ros2 on Jazzy/arm64). It ends exactly where CLAUDE.md's "Quickstart
(bench)" and the A1–A19 table begin — it does not duplicate them.

> [!IMPORTANT]
> **Read [hardware-rules.md](hardware-rules.md) before you power anything.**
> Rule **P1** (exactly one 5 V source — the Adeept HAT feeds 5 V through the
> GPIO header, and simultaneous `PWR IN` is the vendor-forbidden configuration)
> and rule **G1** (never wire a UART adapter to an unpowered Pi) are the two
> most likely causes of the 2026-08-17 board loss.

**OI-06 status update `[measured 2026-08-17]`**: booting is **PROVEN** —
Ubuntu Server 24.04 arm64 completed cloud-init in 288 s on a Zero 2 W with
WiFi, DHCP, zero OOM and zero undervoltage. What OI-06 still needs is the
other half of its verdict rule: **time-to-SSH and `free -m` after settle**.
§3 now carries the measured baseline so you can tell normal from wrong.

Tag legend is inherited from CLAUDE.md. **§10 is the printable master
checklist** — every check in this doc as a tick-box with a blank for the
measured value, plus a ledger accounting for every physical component
(checked, deferred, or disconnected by design).

Audit provenance: the 2026-08-09 adversarial audit (`AUDIT_HANDOFF_P0.md`,
repo root) found the then-current P0 plan non-executable. Everything it
blocked has since been remediated (fleet `docs/audit/2026-08-09-handoff.md`
has the triage table; the fleet bench cards A1–A14 carry the fixes) — the
last parked blocker, B-01, was resolved the day this runbook landed (§0.3).

---

## 0. Repo fixes this runbook demanded — FIXED 2026-08-17, verify present

Found by inspection 2026-08-17 (items 1–2) and by the 2026-08-09 audit
(item 3); all three are committed on `twin-rebuild-2026-08-16`. Before
leaving the desk, verify they're in the checkout you'll bootstrap from:

1. **`phase_src` clone owner + branch pin** (commit `9944a2d`): was the
   nonexistent `alexander-gomez` (the src phase would have 404'd on the
   Pi); now `REPO_URL`/`REPO_BRANCH` constants — `alexandergmzx`, pinned to
   `twin-rebuild-2026-08-16` so the Pi gets the rebuilt packages (G3' mask
   sectors). Flip `REPO_BRANCH` to `main` when the parked merge lands.
2. **`phase_build` memory governor** (same commit): `MAKEFLAGS=-j1` +
   `--executor sequential` in both build paths (full provision and
   `--update`). Default colcon parallelism on 512 MB while compiling
   sllidar_ros2 (C++) would very likely OOM even with zram
   `[estimate — the OI-09 build measurement decides]`. If it still OOMs,
   add a temporary 1 GB swapfile on the SD for the build only
   (`fallocate`/`mkswap`/`swapon`, remove after) — slow but bounded.
3. **B-01 — the deadman is namespaced** (commit `1820bb6`):
   `rasptank-safety.service` now starts `cmd_vel_deadman` with
   `--ros-args -r __ns:=/robot2`. Before this fix the deadman zeroed
   `/cmd_vel` while `motor_bridge` listens on `/robot2/cmd_vel` — the
   safety function deployed disconnected, and every motor item in this
   runbook (§6.4, checklists F–G) was forbidden by the audit handoff rule.
   §7's A13/A5 checks verify the actual endpoints on hardware.

Also pack for the bench: a known-good ≥3 A 5 V USB supply with micro-USB, an
SD reader, a spare SD card, and (contingency only) a 3.3 V USB-UART adapter.

---

## 1. Sequencing insight: batteries are the LAST thing you need

Everything through lidar + IMU verification runs on a **bare Pi powered from
USB** (`PWR IN` micro-USB). The Pi's 5 V header pins are tied to that input,
so the C1 (230 mA typ `[vendor claim]`) can be fed from pins 2/4 during the
USB-powered phase. The 18650s and the HAT's regulator are required only when
the **motors** turn (§7). Consequence: OI-06, provisioning, OI-09, the I2C
census, the IMU check and the lidar check all happen with zero 3-year-old
battery risk on the bench.

### 18650 checklist (before they go anywhere near the charger)

Cells stored ~3 years self-discharge and can drop below safe limits. Measure
open-circuit voltage per cell FIRST:

| OCV per cell | action |
|---|---|
| ≥ 3.0 V | normal charge, supervised first cycle |
| 2.5–3.0 V | low-current recovery charge, supervised, on a non-flammable surface |
| < 2.5 V | **do not recharge — recycle.** Deep over-discharge risks internal copper shorts; a later charge can vent or ignite |

Reject any cell with wrap damage, corrosion on the terminals, or that gets
warm at rest. Two healthy matched cells or none — the HAT runs them in
series. If both fail, motors wait for new cells; everything else in this
runbook still completes.

---

## 2. Wiring — the lidar tap `[verified, session: chat 2026-08]`

Pin map source of truth stays CLAUDE.md "Hard constraints". The physical tap
on the Zero 2W header (the circled cluster):

| C1 wire | signal | Pi physical pin | BCM |
|---|---|---|---|
| red | VCC 5 V | 2 (or 4) | — |
| black | GND | 6 | — |
| green | RX (into lidar) | 8 | GPIO 14 / TXD |
| yellow | TX (out of lidar) | 10 | GPIO 15 / RXD |

TX→RX cross over; a swap is harmless — if §6's raw-byte check is silent,
swap yellow/green before debugging anything else. With the HAT stacked these
pins are physically occupied: use a tall pass-through stacking header (or
solder under the Pi). **Do not connect green/yellow until §5 has run** — the
stock image owns GPIO14/15 as a serial console until `boot-cfg` strips it,
and during OI-06 diagnosis that console is your only window into a non-booting
Pi. Red/black may be connected any time, with the side effect that the C1
spins whenever the Pi has power.

---

## 3. OI-06: the flash-and-boot measurement

This is a measurement, not an install guide — the ladder is
architecture.md §9 and `phase_flash` refuses to pick an image until this
section's numbers exist. Field reports genuinely conflict (won't-boot vs
boots-then-OOMs vs works-fine), which is why we measure instead of reading
more forum threads.

**Ladder step 1 — Ubuntu Server 24.04.x LTS 64-bit** (the REP-2000 Tier 1
path; ros phase installs binary debs, no source build of ROS itself):

1. Raspberry Pi Imager → device *Zero 2 W* → OS *Ubuntu Server 24.04 LTS
   (64-bit)* → **Edit settings**: hostname `rasptank`, username **`rasptank`**
   (A13 hard-codes `/home/rasptank/rasptank_ws` in the systemd units — this is
   not a style choice), WiFi SSID + password, **2.4 GHz network only** (the
   Zero 2W radio has no 5 GHz), your SSH public key, SSH enabled.
   The Imager writes this as cloud-init `user-data`/`network-config` on the
   FAT boot partition — editable after flashing if something was mistyped.
2. First boot on **USB power, bare Pi, nothing attached** — no HAT, no chassis,
   nothing on the GPIO header (rules P1/G2). Patience budget: cloud-init
   generates host keys and creates the user on first boot; allow **up to 15
   minutes** before declaring failure, and **do not interrupt it** — Canonical
   warns that interrupting cloud-init means starting over.
3. Find it on the network — see §3.5, **not** `rasptank.local`.
4. Record, verbatim, into the table in §9: time-to-first-SSH, `free -m` after
   5 min idle, `systemd-analyze`, whether `apt-get update` completes.

### What normal looks like `[measured 2026-08-17 on hardware]`

The one successful boot this project has ever had, so you can tell normal from
wrong. All figures from that board's own logs.

| Quantity | Measured | Notes |
|---|---|---|
| Kernel → userspace ready | **9.8 s kernel + 4 min 39 s userspace = 4 min 49 s** | `systemd-analyze` |
| cloud-init total | **288 s** | datasource `NoCloud [seed=/dev/mmcblk0p1]`. ~2.5× Canonical's "typically under 2 min" — `cloud-init analyze blame` says why |
| WiFi association → DHCP | within the first boot | associated, then DHCP lease |
| avahi / `<host>.local` | **only at 12:34:41 — the LAST minute of first boot** | it is installed *by* cloud-init, so it cannot exist earlier. See §3.5 |
| OOM events | **zero** | on 512 MB, with no zram yet configured |
| Undervoltage warnings | **zero** | ⚠️ **not exculpatory** — the Zero range has *no undervoltage detector*, so it cannot report one |
| Kernel | `6.8.0-1047-raspi` | record yours; it identifies the image point-release |

> [!WARNING]
> Two traps in that table. **`<host>.local` cannot work until cloud-init
> finishes** — mDNS is a convenience, never a discovery method (§3.5). And
> **"zero undervoltage events" is not evidence of good power** on this board
> family; it is incapable of reporting it.

### 3.5 Finding the Pi — ranked, most robust first

| Rank | Method | Robustness | Notes |
|:-:|---|---|---|
| **1** | **DHCP reservation by MAC, made BEFORE first boot** | Highest | Deterministic, works from the first DHCP request, survives re-images, needs zero on-Pi config. Read the MAC off the board or the router lease |
| 2 | **USB gadget ethernet** — `modules-load=dwc2,g_ether` in `cmdline.txt` + `dtoverlay=dwc2,dr_mode=peripheral` | High, and **WiFi-independent** | Gives you a link-local path to a Pi whose WiFi config is wrong — exactly the 2026-08-17 failure class. Must use the port marked **`USB`**, not `PWR IN` |
| 3 | Static IP in cloud-init `network-config` | Medium | Reports exist of `network-config` being silently ignored on 24.04 Pi images — belt-and-braces, not primary |
| 4 | `nmap -sn <subnet>/24` then `arp -a`, grep Pi OUIs `b8:27:eb dc:a6:32 e4:5f:01 d8:3a:dd 28:cd:c1` | Medium | Good *confirmation*, poor *plan* — needs the subnet, can't tell two Pis apart |
| 5 | mDNS / `rasptank.local` | **Lowest — never depend on it** | Installed *by* cloud-init (needs network, which is what you're looking for); not seeded on Ubuntu Server; doesn't cross subnets |

**Verdict rules:**
- SSH within 15 min and >150 MB available after settle → OI-06 **RESOLVED,
  Ubuntu path**; implement `phase_flash` with these numbers.
- No SSH: reflash once (SD cards fail silently; try the spare card too). Still
  nothing — attach the USB-UART adapter to pins 8/10 (console is live on the
  stock image at 115200) and capture where boot stops. That capture is the
  OI-06 evidence either way.
- Boots but OOMs/thrashes → try `--only mem` (§5) immediately after SSH; if
  the system is unusable even reaching that point, fall to ladder step 2.

**Ladder step 2 (only on step-1 failure)** — Raspberry Pi OS Lite 64-bit +
ROS base from source/backport, exactly as architecture.md §9 states. Not
elaborated here; if we land there, that becomes its own session with its own
doc, because it invalidates A10 and the ros phase wholesale.

---

## 4. First SSH: stabilize memory before anything else

Order matters on 512 MB — zram goes in before any heavy apt work. The
bootstrap clone is **branch-pinned** for the same reason `phase_src` is
(§0.1): the default branch does not carry today's fixes.

```bash
ssh rasptank@<ip>
sudo apt-get update
git clone --depth 1 --branch twin-rebuild-2026-08-16 \
    https://github.com/alexandergmzx/rasptank-ros2.git ~/bootstrap
cd ~/bootstrap
sudo python3 tools/provision_pi.py --dry-run            # read every diff first
sudo python3 tools/provision_pi.py --only mem           # zram: zstd, 50 %
free -m                                                  # record: swap line now zram
```

### First-login verification block — run this before anything else

```bash
cloud-init status --wait --long     # want: status: done   (not degraded/error)
cloud-init analyze blame | head -20 # ranks the slow modules — names your 288 s
uname -r                            # record: the image point-release
free -m                             # record: available MB (OI-06 wants >150)
systemd-analyze                     # record: kernel + userspace time
sudo grep -iE 'warn|error' /var/log/cloud-init.log | head
```

`cloud-init status` values: `done` / `running` / `error` / `degraded` /
`disabled`. Anything but `done` is worth reading the log for before continuing.

> [!NOTE]
> **The boot-#2 trap**: cloud-init decides "is this a first boot?" by comparing
> `instance-id`. Editing `user-data` on the boot partition **without bumping
> `instance-id` silently does nothing** — it looks broken but is working as
> designed. Same class: hand-editing `/etc/netplan/50-cloud-init.yaml` gets
> reverted; write `/etc/netplan/99-robot2.yaml` plus
> `/etc/cloud/cloud.cfg.d/99-disable-network-config.cfg` containing
> `network: {config: disabled}` instead.
>
> `cloud-init clean` is a **bench tool, not a field tool** — it can overwrite
> SSH host keys and passwords.

The `--dry-run` first is not ceremony: `provision_pi.py` shows diffs before
writing and read-back-verifies after — use that. Disable the unattended
background jobs that eat a Zero 2W alive during a bench session:

```bash
sudo systemctl disable --now unattended-upgrades apt-daily.timer apt-daily-upgrade.timer
```

(Re-enabling is a policy decision for later; for bring-up they only add OOM
noise to every measurement.)

---

## 5. Remaining provisioning phases

> [!WARNING]
> **`boot-cfg` is the point of no return for debugging.** `dtoverlay=disable-bt`
> moves the PL011 to GPIO14/15 — the only UART pins on the header — and the
> phase strips the console tokens. There is **no configuration where a serial
> console and the RPLIDAR C1 both own that UART**. The moment this phase
> completes you have permanently given away your lowest-level debugging
> channel: the one you would want if the board ever goes dark.
>
> Think of the board as having two named states, and cross deliberately:
>
> | State | Config | Purpose |
> |---|---|---|
> | **`diag`** | console on serial0, no `disable-bt`, lidar unplugged | First boots, cloud-init watching, brick triage |
> | **`flight`** | `disable-bt`, console tokens stripped, `serial-getty@ttyAMA0` disabled **and masked** | Normal operation |
>
> Stay in `diag` until the board has booted cleanly at least **twice** and you
> have SSH. Only then cross to `flight`.

```bash
sudo python3 tools/provision_pi.py --only boot-cfg      # disable-bt, i2c on, console stripped
sudo reboot
# after reboot:
ls -l /dev/ttyAMA0                                       # must exist (PL011 on 14/15)
sudo systemctl status serial-getty@ttyAMA0 2>/dev/null   # must be absent/inactive
sudo systemctl status hciuart 2>/dev/null                # must be absent/inactive too —
#   boot-cfg does NOT disable getty/hciuart itself (B-09 gap, known): it only
#   appends disable-bt and strips two exact console tokens. If either unit is
#   active: systemctl disable --now it, reboot, re-check. Record what you found.
sudo usermod -aG dialout,i2c rasptank && exit            # re-login for groups
sudo python3 tools/provision_pi.py --only ros            # ros-jazzy-ros-base + deps (A10 check happens here)
sudo python3 tools/provision_pi.py --only src,build      # OI-09 measurement — record build time & peak memory
sudo python3 tools/provision_pi.py --only units          # systemd units enabled, NOT started
```

The `src,build` step is OI-09's evidence: **record** wall-clock time, whether
the swapfile fallback was needed on top of `-j1`, and any patch sllidar_ros2
needed on Jazzy/arm64 (expected: none — it built clean on x86 Jazzy
`[measured, sim workspace]`). Only after `boot-cfg` + reboot do the lidar's
green/yellow wires go on (§2's rule). After `units`, do NOT reboot into the
services yet — §6 and §7 want the hardware checked below ROS first.

---

## 6. Pre-ROS hardware checkout — the "old small programs", one subsystem at a time

The robot sat for 3 years; check each device at the lowest level before any
launch file touches it. All of this is still on USB power, robot elevated.

**6.1 I2C census (A6 evidence):**
```bash
sudo apt-get install -y i2c-tools
i2cdetect -y 1        # expect 0x40 (PCA9685), 0x68 (MPU6050), 0x3C (OLED)
```
A missing address is a connector/harness problem — fix before proceeding.
Record which addresses answered.

**6.2 MPU6050 alive (A6/A7 first contact):** `python3-smbus2` lands with the
ros phase (§5); if you're running this before that phase for any reason,
`sudo apt-get install -y python3-smbus2` alongside i2c-tools.
```bash
python3 - <<'EOF'
from smbus2 import SMBus
import time
with SMBus(1) as bus:
    who = bus.read_byte_data(0x68, 0x75)
    print(f'WHO_AM_I = 0x{who:02x} (expect 0x68)')
    bus.write_byte_data(0x68, 0x6B, 0)          # wake from sleep
    time.sleep(0.1)
    for _ in range(5):
        raw = bus.read_i2c_block_data(0x68, 0x43, 6)
        gx = int.from_bytes(raw[0:2], 'big', signed=True) / 131.0
        print(f'gyro x ~ {gx:+.2f} dps')        # ±250 dps scale [vendor datasheet]
        time.sleep(0.2)
EOF
```
Stationary gyro should read near zero and respond when you rotate the chassis
by hand. Numbers that never move = dead gyro (the `imu/health` variance tell,
observed manually).

**6.3 Lidar raw bytes (below sllidar, proves wiring + UART config):**
```bash
stty -F /dev/ttyAMA0 460800 raw
timeout 2 xxd -l 64 /dev/ttyAMA0 || echo "NO DATA — swap yellow/green first"
```
The C1 spins on power and streams once scanning; any bytes at all here means
the PL011 swap, the console strip, and the TX/RX orientation are all correct.

**6.4 Motors, one track at a time (A1/A2/A3 evidence — the first thing that
needs battery power).** Batteries passed §1, robot ELEVATED, tracks free,
hand on the HAT power switch. This mirrors `motor_hw.py`'s pin map exactly:

```bash
python3 - <<'EOF'
import RPi.GPIO as GPIO, time, sys
# [vendor source] right: EN4 IN26/21 · left: EN17 IN27/18 · fwd = IN1 H, IN2 L
TRACKS = {'right': (4, 26, 21), 'left': (17, 27, 18)}
name = sys.argv[1] if len(sys.argv) > 1 else 'right'
en, in1, in2 = TRACKS[name]
GPIO.setmode(GPIO.BCM); GPIO.setwarnings(False)
for p in (en, in1, in2): GPIO.setup(p, GPIO.OUT, initial=GPIO.LOW)
pwm = GPIO.PWM(en, 1000)                      # A4: soft PWM @ 1 kHz
try:
    print(f'{name}: traced-FORWARD at 25 % for 1 s'); pwm.start(25)
    GPIO.output(in1, GPIO.HIGH); GPIO.output(in2, GPIO.LOW); time.sleep(1)
    GPIO.output(in1, GPIO.LOW);  GPIO.output(in2, GPIO.LOW); time.sleep(0.5)
    print(f'{name}: traced-REVERSE at 25 % for 1 s')
    GPIO.output(in1, GPIO.LOW);  GPIO.output(in2, GPIO.HIGH); time.sleep(1)
finally:
    pwm.stop(); GPIO.cleanup()                # all pins LOW, whatever happened
EOF
```
Run as `python3 ... right`, then `left`. Record per track: does it spin, in
which physical direction on traced-FORWARD, any stall/whine at low duty (A4).
If a track runs backward on traced-FORWARD, that is a **params fix, never a
code edit**, exactly as A2 prescribes — and the parameter surface is
`motor_bridge_node.py` (not a launch arg; `base_launch.py` passes no params):
`forward_pins` swaps IN1/IN2 semantics for **both** motors at once,
`invert_left` / `invert_right` flip **one** track each. One reversed track
means `invert_*`; both reversed means `forward_pins:=in2`. Apply via
`--ros-args -p` at launch or `ros2 param set` on the running node, and
record the flip in §10 F.

**6.5 Servos/arm: deliberately deferred.** `arm_bridge` is a post-P4 stub and
OI-11's channel map is open; commanding a 3-years-stiff arm buys nothing
today and risks a stripped gear. The arm stays stowed (it is part of the
occlusion mask geometry anyway, OI-02).

---

## 7. Into ROS: the handoff point

From here CLAUDE.md's "Quickstart (bench)" takes over verbatim — this
runbook only sets the entry conditions:

```bash
export ROS_DOMAIN_ID=20         # D-09: hardware domain, never a scratch domain
ros2 launch rasptank_bringup onboard_launch.py imu:=false motors:=false  # lidar first
```

**Keep `motors:=false` explicit through every sensor phase** — a bare launch
defaults `motors:=true` (audit B-03: the bridge comes up gated behind the
governor, but up). Then from the ground station (`asustek`, domain 20):
`ros2 topic hz /robot2/scan` — the real number replaces `[vendor claim]`
~10 Hz. Enable `imu`, then `motors`, one flag per iteration, and proceed
into A1–A19 as the bench runbook. Bench-side numbers to know:

- The IMU **parameter** is `rate_hz:=75.0`; 76.9 Hz is the divider's achieved
  rate — expect ~76.9 on the wire.
- Run the contract check as `./tools/check_rasptank_contract.py --imu-hz 77`:
  its default `--imu-hz 100` with ±25 % tolerance passes 76.9 by only
  ~1.9 Hz — a marginally slow Pi would fail the gate for the wrong reason.
- A13 is an **endpoint** check now, not unit survival (B-01's lesson):
  ```bash
  ROS_DOMAIN_ID=20 ros2 node info /robot2/cmd_vel_deadman   # must exist NAMESPACED
  ROS_DOMAIN_ID=20 ros2 topic info /robot2/cmd_vel --verbose # deadman pub + motor_bridge sub, same topic
  ```

First services boot (`systemctl start rasptank-safety rasptank-bringup`)
comes only after the manual launches behave; A13's check (kill bringup,
deadman survives **and the endpoints above still hold**) closes the day.

---

## 7.5 Ending a session — the step that cost us a board

> [!CAUTION]
> The 2026-08-17 session ended by **cutting power without a shutdown**, and the
> board never booted again. Yanking power is the documented cause of "booted
> once, never again."

| # | Step | Why |
|---|---|---|
| 1 | `sudo poweroff` over SSH, **wait for the LED to settle** | Flushes the card; avoids the corruption class entirely |
| 2 | Only then remove power — **upstream**, at the wall or an inline switch, never by unplugging the Pi's micro-USB | Repeated replugging lifts the `PWR IN` pads (rule P2) |
| 3 | Revert any debug instrumentation (`BOOT_UART`, `uart_2ndstage`) | It collides with the lidar's UART (rule G4) |
| 4 | Record numbers + anything left in a non-default state in [day0-session-log.md](day0-session-log.md) | An undocumented state change is the thing you'll disbelieve tomorrow |

If the Pi is unreachable and you *must* cut power, write down that you did —
it changes how the next boot's evidence should be read.

## 8. Abort criteria

Stop the session, write the handoff note, power down — do not improvise past
any of these: a cell below 2.5 V or warm at rest · magic smoke / hot smell
from HAT or motors · the Pi OOM-killing during builds after the swapfile
mitigation · a motor that runs with EN at 0 % duty (H-bridge fault — A5's
worst case is live) · lidar draws power but never spins (do not force the
rotor).

---

## 9. Evidence to bring home (the doc's deliverable)

| # | measurement | closes / feeds |
|---|---|---|
| E1 | image + boot verdict, time-to-SSH, free -m after settle | **OI-06 → RESOLVED**, phase_flash gets implemented |
| E2 | sllidar_ros2 build result on Pi (time, flags, patches) | **OI-09** |
| E3 | i2cdetect roster | A6 |
| E4 | gyro hand-rotation witness | A7 (first half) |
| E5 | raw ttyAMA0 bytes y/n | precondition for A11 |
| E6 | per-track spin + direction + acoustics | A1/A2/A3/A4 — tags flip to `[measured]` or params flip |
| E7 | `/robot2/scan` and `/robot2/imu` hz from the GS | topic contract rates, A8/A11 |
| E8 | battery OCVs and disposition | bench log |

Every number lands tagged `[measured 2026-08-XX]` in CLAUDE.md /
architecture.md; anything not reached stays open and says so.

---

## 10. Master hardware checklist — print this, tick at the bench

One line per check, in execution order, with the expected result and a blank
to record the real one. Section references point back into this doc. A box
that cannot be ticked is not skipped silently — it gets a note and stays open.

### A0 — hardware rules (every session, no exceptions)
- [ ] [hardware-rules.md](hardware-rules.md) read — P1 (one 5 V source) and
      G1 (no UART on an unpowered Pi) understood
- [ ] Board bare / off the chassis for all OS bring-up work
- [ ] Power switched **upstream**, never at the Pi's micro-USB (P2)
- [ ] Multimeter in the **voltage** jack (M1)
- [ ] Session log open, ready to record

### A — before leaving the desk
- [ ] `provision_pi.py` clone owner + `--branch twin-rebuild-2026-08-16` pin
      present (§0.1, commit `9944a2d`) — verify in the checkout you bootstrap from
- [ ] `phase_build`/`phase_update` memory governor present (§0.2, same commit)
- [ ] `rasptank-safety.service` ExecStart carries `-r __ns:=/robot2`
      (§0.3, B-01, commit `1820bb6`)
- [ ] All three commits are on `origin/twin-rebuild-2026-08-16` — the Pi
      clones from GitHub, not from this laptop
- [ ] Packed: 5 V ≥3 A USB supply + micro-USB, SD reader, spare SD, multimeter,
      3.3 V USB-UART adapter (contingency), tall stacking header
- [ ] SSH keypair on the laptop that will drive the session

### B — power & batteries (§1)
- [ ] Cell 1 OCV measured → ____ V · Cell 2 OCV → ____ V
- [ ] Both ≥ 2.5 V, no wrap damage/corrosion/warmth — else recycle, motors wait
- [ ] Supervised first charge done on non-flammable surface, cells stayed cool
- [ ] Batteries set ASIDE — nothing until phase F needs them

### C — OS boot, OI-06 (§3)
- [ ] **Exactly ONE 5 V source** — HAT off / board bare, nothing on GPIO (P1/G2)
- [ ] DHCP reservation created for the board's MAC **before** first boot (§3.5)
- [ ] SD flashed: Ubuntu Server 24.04 arm64, hostname `rasptank`, user
      `rasptank`, 2.4 GHz WiFi, SSH key seeded
- [ ] Bare Pi, USB power, first boot ≤ 15 min to SSH → time: ____ min
      (baseline: cloud-init 288 s, ~4 min 49 s to userspace)
- [ ] `cloud-init status --wait --long` → **done**? ____
- [ ] `uname -r` → ____ · `systemd-analyze` → ____
- [ ] `free -m` after 5 min settle → available: ____ MB (want > 150)
- [ ] `apt-get update` completes without OOM
- [ ] **Second cold boot also reaches SSH** → ____ (one boot is not "boots")
- [ ] (only on failure) reflash tried · spare card tried · UART console capture
      taken → verdict: ____

### D — provisioning (§4–§5)
- [ ] Bootstrap clone used `--branch twin-rebuild-2026-08-16` (§4)
- [ ] `--dry-run` read in full, diffs sane
- [ ] `mem`: `zramctl` shows zstd zram → size: ____ MB
- [ ] unattended-upgrades + apt timers disabled for the session
- [ ] `boot-cfg` + reboot: `/dev/ttyAMA0` exists, serial-getty absent
- [ ] `hciuart` absent/inactive (B-09 gap — boot-cfg does not handle it) → ____
- [ ] `rasptank` in `dialout` and `i2c` groups (re-login done)
- [ ] `ros`: `ros-jazzy-ros-base` installed; A10 rosdep keys resolved on noble/arm64
- [ ] `src`: both clones land under `/home/rasptank/rasptank_ws/src`, repo on
      branch `twin-rebuild-2026-08-16`
- [ ] `build` (OI-09): completes → wall time: ____ min · swapfile needed on
      top of `-j1`? __ · patches: ____
- [ ] `units`: both services enabled, NOT started

### E — buses & sensors, still USB power (§2, §6.1–6.3)
- [ ] Lidar red/black on pins 2(4)/6 — green/yellow still OFF until this line:
- [ ] boot-cfg verified above → green→pin 8, yellow→pin 10 connected
- [ ] `i2cdetect -y 1` → 0x40 __ · 0x68 __ · 0x3C __ (all three answer)
- [ ] MPU6050 WHO_AM_I = 0x68 → __
- [ ] Gyro ~0 dps at rest, responds to hand rotation, values move → __
- [ ] C1 rotor spins on power (audible), does NOT stall → __
- [ ] `xxd` on ttyAMA0 shows bytes → __ (silent: swap yellow/green, retry once)

### F — motors, batteries in, robot ELEVATED, hand on switch (§6.4)
- [ ] Tracks free, arm stowed, nothing near the sprockets
- [ ] RIGHT traced-FORWARD spins → physical direction: ____ (A2)
- [ ] RIGHT traced-REVERSE spins opposite → __
- [ ] LEFT traced-FORWARD → ____ · LEFT traced-REVERSE → __
- [ ] Direction verdict: params flipped? __ — which (`forward_pins` = both /
      `invert_left`/`invert_right` = per-track, §6.4): ____ (A2/A3)
- [ ] No stall/whine pathology at 25 % duty (A4) → notes: ____
- [ ] 5 V rail during motor run → ____ V (multimeter on pins 2–6; C1 floor is
      4.8 V `[vendor claim]` — sag below it explains any lidar dropout)
- [ ] Script `finally` confirmed: all pins LOW after every run, tracks stop

### G — ROS contract, domain 20 (§7)
- [ ] `onboard_launch.py` lidar-only (`imu:=false motors:=false` explicit) →
      GS `ros2 topic hz /robot2/scan`: ____ Hz
- [ ] `check_mask_active.py` run against the real scan → survivors: ____ (OI-02 feed)
- [ ] +imu → `/robot2/imu`: ____ Hz (A8) · `/robot2/imu/health` sane
- [ ] `check_rasptank_contract.py --imu-hz 77` from the GS → PASS __ (§7 note)
- [ ] +motors → gentle `/robot2/cmd_vel_raw` twitch, governed pipe responds
- [ ] A13 endpoint check: `/robot2/cmd_vel_deadman` exists namespaced; deadman
      pub + motor_bridge sub share `/robot2/cmd_vel` (§7) → __
- [ ] A5: `kill -9` motor_bridge mid-command → tracks stop in ____ ms (deadman)
- [ ] Services first boot: both active, sensors publish, NOTHING commands motion
- [ ] A13: kill bringup service → deadman survives, endpoints still hold → __

### Z — ending the session (§7.5)
- [ ] `sudo poweroff` issued, LED settled **before** power removed
- [ ] Power removed upstream, not at the Pi's connector
- [ ] Debug instrumentation reverted (`BOOT_UART` / `uart_2ndstage`)
- [ ] All measured numbers written into the session log with evidence tags
- [ ] Anything left in a non-default state recorded

### H — coverage ledger: every part of the robot, accounted for

| component | disposition on Day 0 | where |
|---|---|---|
| Pi Zero 2W (boot, RAM, thermals) | **checked** | C, D |
| SD card | **checked** (boot + build survives) | C, D |
| WiFi link (2.4 GHz) | **checked** (SSH + topic hz across it) | C, G |
| HAT 5 V regulator | **checked** (rail under motor load) | F |
| RPLIDAR C1 + UART path | **checked** | E, G |
| MPU6050 | **checked** (identity + live gyro; A7's scan-witness half lands at P0) | E, G |
| DC motors + H-bridge, both tracks | **checked** | F |
| Track mechanics | visual + acoustic only — full tension/wear check is P0's floor prep | F |
| 18650 cells + charger | **checked** (OCV gate) | B |
| Deadman / safety pair on hardware | **checked** (A5 + A13 kills + endpoints) | G |
| PCA9685 @0x40 | census only — **deferred**, arm is post-P4 (OI-11 arm half) | E |
| Servos ×5 (2 MG946R + 3 AD002) | **deferred with the arm** — 3-years-stiff, no benefit today | §6.5 |
| OLED @0x3C | census only — no node exists, cosmetic | E |
| Pi Camera | **out of scope** — not in the topic contract; Ubuntu libcamera friction expected; revisit if the fleet ever wants it | — |
| Ultrasonic sensor | **disconnected by design** (D-08, blind zone ACCEPTED) — port now feeds the lidar 5 V | §2 |
| WS2812 LEDs | **disconnected** (GPIO 12 freed) | — |
| Line tracker (19/16/20) | present, unused — no check, no node | — |
| Switch ports (5/6/13) | present, unused — no check | — |

Every **deferred** / *unused* row is a deliberate scope decision restated from
CLAUDE.md, not an omission — if one of them surprises you on the bench (e.g. a
servo buzzing at power-on), that's a note in the session log, not an invitation
to expand the day.

---

## References (the "existing internet" this plan is based on)

- Ubuntu Raspberry Pi install + supported-boards docs (cloud-init seed on the
  boot partition; first-boot behavior; GPIO UART console):
  https://ubuntu.com/download/raspberry-pi ·
  https://ubuntu.com/hardware/docs/boards/how-to/ubuntu_supported/raspberry-pi/
- ROS 2 Jazzy deb install (noble/arm64 Tier 1): https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
- SLAMTEC driver + C1 electrical specs: https://github.com/Slamtec/sllidar_ros2 ·
  SLAMTEC C1 datasheet/user manual (5 V, 230 mA typ, 3.3 V UART @ 460800,
  red/yellow/green/black = VCC/TX/RX/GND); fleet copy at
  `robot-fleet/docs/datasheets/RPLIDAR_C1_datasheet.pdf`
- Pin-map source of truth: frozen vendor fork
  https://github.com/alexandergmzx/Adeept_RaspTankPro (`server/move.py`,
  `server/ultra.py`)
- Raspberry Pi UART configuration (mini-UART vs PL011, `disable-bt`):
  https://www.raspberrypi.com/documentation/computers/configuration.html
- Deploy pin: the Pi clones `twin-rebuild-2026-08-16` (owner decision
  2026-08-17); `provision_pi.py`'s `REPO_BRANCH` constant is where that
  changes when the merge to main lands.
