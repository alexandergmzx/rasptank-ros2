# Day 0 session log — 2026-08-17 (attended, operator at the bench)

Running record of **everything actually done to the physical robot2 Pi**, in
order. Companion to `docs/day0-runbook.md`: the runbook is the procedure, this
file is the history — what was done, what it measured, and what is owed back.

**First hardware session in this project's life.** Every number below is the
first of its kind; before today the repo contained no hardware measurement
except the 2026-08-11 hand-tape geometry.

---

## State at a glance

| Question | Answer |
|---|---|
| `provision_pi.py` phases run on the Pi | **NONE.** Not one. The card holds a stock Imager+cloud-init install |
| Runbook progress | §1–§3 done (§3 = the OI-06 flash-and-boot measurement, INCOMPLETE); §4 never started |
| OI-06 | **OPEN, with strong positive evidence** — it boots (see E1a); missing the SSH + `free -m` half |
| OI-09 | untouched (no build has run on the Pi) |
| Blocking issue | **Second power-on: ACT LED completely dark, no boot.** Diagnosis in progress |
| Card modifications owed a revert | **2 — see Revert ledger.** Both must be undone before the lidar owns GPIO14 |

---

## 1. SD card imaging — ~06:05 local

- **Image**: Ubuntu Server 24.04 LTS arm64 (preinstalled), written with
  Raspberry Pi Imager. Exact point release not recorded at write time —
  the running kernel identifies it as **`6.8.0-1047-raspi`**
  `[measured 2026-08-17, read from the card's own kern.log]`.
- **Imager customization** (cloud-init seed on the FAT `system-boot`
  partition): hostname `rasptank`, WiFi SSID `IZZI_5052.5` (2.4 GHz),
  timezone `America/Mexico_City`, SSH enabled with password auth, avahi in
  `packages:`, regulatory domain MX (lands in cmdline as
  `cfg80211.ieee80211_regdom=MX`).
- **One correction applied before flashing**: the draft cloud-config created
  user `alex`. Changed to **`rasptank`** — assumption A13 hard-codes
  `/home/rasptank/rasptank_ws` in both systemd units, so a different username
  fails silently at the `units` phase. Verified applied: `/home/rasptank`
  exists on the card, no `/home/alex`.
- Deliberately NOT pre-applied: `dtoverlay=disable-bt`, console strip, any
  overlay change. Those belong to `provision_pi.py --only boot-cfg` (runbook
  §5) and the stock serial console is the diagnostic window until then.

## 2. First boot — 12:10:30–12:35:50 local (18:10:30–18:35:50 UTC)

Bare Pi, USB power, HDMI attached. **Fully successful.** All of the following
are `[measured 2026-08-17 on hardware, from the card's own logs]`:

| Quantity | Value |
|---|---|
| Kernel boot → userspace ready | 9.8 s kernel + 4 min 39.3 s userspace = **4 min 49.1 s** (`systemd-analyze`) |
| cloud-init total | **288 s** ("Up 288.21 seconds", datasource `NoCloud [seed=/dev/mmcblk0p1]`) |
| WiFi | associated `IZZI_5052.5` (BSSID b8:fb:b3:8c:3b:dc), **DHCP `192.168.1.125`**, gw .254 |
| mDNS | `avahi-daemon`: "Host name is rasptank.local", installed 12:34:41 — **the last minute of first boot** |
| OOM events | **ZERO** (grep of syslog + kern.log) |
| Undervoltage warnings | **ZERO** |
| apt activity | only the cloud-init `avahi-daemon` install, 18 s. The "many packages updating" seen on screen was the image's own 2026-02-10 build-time history, not a live upgrade |

Operator observations: console scroll visible on HDMI, then the **monitor went
dark mid-session** (unexplained; research says likely console blanking/DPMS —
parked, the robot is headless by design). The Pi was **never reached over
SSH** — `rasptank.local` was tried before avahi existed, and the DHCP table
was not checked against `.125`.

**Session ended by cutting power — no clean shutdown.** Logs stop abruptly at
18:35:50 UTC.

## 3. Second power-on — FAILED

ACT LED **completely dark**. No DHCP lease, no mDNS, no response on `.125`;
a full `nmap -sn 192.168.1.0/24` sweep plus Raspberry Pi MAC-OUI matching,
repeated over ~6 minutes, found nothing. Operator note: the ACT LED was
**also dark before the re-imaging** (with the original 3-year-old card).

## 4. Card forensics — from 13:08 local, laptop USB reader, read-only

Card mounted at `/dev/sdf` (`system-boot` + `writable`). Findings:

- **Boot #2 never started** `[measured]`: zero syslog/kern.log entries after
  18:35:50Z, exactly one `Booting Linux` in kern.log, no wtmp reboot records.
  The failure is **pre-kernel** — nothing about the OS is implicated.
- **Media healthy** `[measured]`: all 371 files on `system-boot`
  read-verified (md5 pass), **zero I/O errors**; `bootcode.bin`, all
  `start*.elf`/`fixup*.dat`, and the Zero 2 W DTB present.
- `config.txt` stock (`enable_uart=1` already set); `cmdline.txt` sane and
  still carrying `console=serial0,115200` — **our provisioning has not
  stripped it**, so the kernel serial console is available for debugging.
- **Kernel is `6.8.0-1047-raspi`** — at/after the fix for Launchpad #2060942
  (ACTPWR trigger built as a module; released 2026-02-04 in 6.8.0-1047.51).
  Consequence: on this image a booted, idle Zero 2 W shows a **steady-ON**
  LED, so "completely dark" genuinely means *not booted*. The LED is a
  trustworthy witness on this board.
- **netplan `50-cloud-init.yaml` correct** `[measured]`: `wifis: wlan0:` with
  `access-points:`, `dhcp4: true`, `optional: true`. Rules out the known
  Imager bug that produces WiFi-on-first-boot-only.
- **Filesystem check** (read-only, `fsck.vfat -n` / `dumpe2fs -h`):
  FAT = 373 files, 192376/1032408 clusters, **no chain/orphan/cross-link
  errors**; only the dirty bit set and a boot-sector-vs-backup difference at
  offset 65 — which is that same dirty flag (`01` primary / `00` backup),
  self-declared "mostly harmless". ext4 = `state: clean` (journal replayed by
  our laptop mount). **Nothing here can cause a dark LED**; the Pi firmware
  ignores the dirty bit. `fsck -a` deliberately NOT run — no diagnostic gain,
  and it would write to our only known-good boot medium.

## 5. Debug instrumentation applied to the card — 13:29 local

Purpose: with stock config the Zero 2 W emits **nothing** on serial or HDMI
before the kernel (ROM → `bootcode.bin` → `start.elf` all live on the card and
drive no LED), so "ROM never read the card" and "firmware ran, kernel stage
failed" are indistinguishable — both are silence. These two edits make the
pre-kernel stages talk.

1. **`bootcode.bin`**: `BOOT_UART=0` → `BOOT_UART=1`. Byte-exact patch via
   Python (not `sed`, which appends a newline to binaries): **exactly one
   byte** changed at offset 39562 (`0x30`→`0x31`), size unchanged at 52476,
   read-back verified. md5 `f776bda3…` → `fcdc63bf…`.
   **Backup: `bootcode.bin.orig`, on the card itself.**
2. **`config.txt`**: added `uart_2ndstage=1` (start.elf firmware-stage debug
   to GPIO14 @115200) inside a marked
   `TEMPORARY DEBUG INSTRUMENTATION` block that states the revert obligation.

Post-edit re-verify: all 371 files still read clean, zero errors.

---

## Revert ledger — DEBT, do not lose

| # | Change | Where | Revert |
|---|---|---|---|
| R1 | `bootcode.bin` BOOT_UART=1 | card `system-boot/` | `cp bootcode.bin.orig bootcode.bin` |
| R2 | `config.txt` `uart_2ndstage=1` | card `system-boot/` | delete the marked block |

**Why this matters**: both send firmware chatter out **GPIO14**, which is the
RPLIDAR C1's RX line (CLAUDE.md: "UART is the lidar's"). Leaving them in place
would inject bytes at the lidar during every boot. Revert before runbook §5's
lidar wiring, i.e. before `boot-cfg`.

## Evidence banked toward the runbook §9 table

| # | Status |
|---|---|
| E1a — image boots on this hardware | **YES** `[measured]` — Ubuntu Server 24.04 arm64, kernel 6.8.0-1047-raspi, cloud-init 288 s, WiFi+DHCP, no OOM, no undervoltage |
| E1b — time-to-first-SSH | **NOT MEASURED** (never reached SSH) |
| E1c — `free -m` after 5 min settle | **NOT MEASURED** (>150 MB criterion untested) |
| E2–E8 | not reached |

**OI-06 stays OPEN.** Booting is proven; the runbook's verdict rule also
requires SSH and the memory figure. It cannot close until the board boots
repeatably and we log in.

## Hypotheses — ruled out vs still live

**Ruled out by evidence**: OS/image fault (boot #2 never reached the kernel);
card data corruption (media reads perfectly, filesystems structurally clean);
WiFi/netplan persistence bug (stanza correct); power-cut damage (research
found no reported case of this image failing at bootloader stage from an
unclean shutdown; dirty bit is ignored by firmware); LED misreading (this
kernel has the ACTPWR fix, so dark = not booted).

**Still live**: SD slot contacts on a 3-year-stored board · 5 V path,
especially the Zero's micro-USB PWR-IN solder joints (documented to fail on
mechanical cycling — "worked an hour earlier" fits) · card-in-slot
marginality (a card can read perfectly in a USB reader, which has its own
controller and fresh contacts, yet fail the Pi's direct 3.3 V SD interface) ·
dead SoC/board.

## Next — Phase 1, one instrumented cold power-on

Bare Pi off the chassis, card seated firmly, USB-UART on pins 6 (GND) /
8 (GPIO14 TXD → adapter RX) / 10 (GPIO15 RXD → adapter TX) at 115200 8N1,
HDMI attached, **eyes on the ACT LED from t=0**. Lidar wires stay off (they
contend for the same pins). Outcomes: UART banner within ~1 s = ROM read the
card, fault is later · rainbow/partial = firmware ran, decode where it stops ·
total silence + dark = ROM never loaded `bootcode.bin` → contacts → USB
`lsusb 0a5c:2764` board-aliveness test → multimeter on pins 2/6 → freshly
flashed spare card.

Full ladder and rationale: the session plan at
`~/.claude/plans/help-me-plan-to-piped-candy.md`.
