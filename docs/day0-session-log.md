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

- **No second KERNEL ever ran** `[measured]`: zero syslog/kern.log entries
  after 18:35:50Z, exactly one `Booting Linux` in kern.log, no wtmp reboot
  records. The failure is **pre-kernel** — nothing about the OS is implicated.
  **Qualification (2026-08-17 23:00)**: this is *non-discriminating* evidence.
  A failure at or before `bootcode.bin` writes nothing to the media, so this
  observation is produced equally by every hypothesis (no power, dead PMIC,
  SoC held in reset, card not read). It says the OS is innocent; it says
  nothing about *which* pre-kernel stage failed. Earlier wording in this log
  overstated it.
- **Media healthy** `[measured]`: all 371 files on `system-boot`
  read-verified (md5 pass), **zero I/O errors**; `bootcode.bin`, all
  `start*.elf`/`fixup*.dat`, and the Zero 2 W DTB present.
- `config.txt` stock (`enable_uart=1` already set); `cmdline.txt` sane and
  still carrying `console=serial0,115200` — **our provisioning has not
  stripped it**, so the kernel serial console is available for debugging.
- **Kernel is `6.8.0-1047-raspi`** — at/after the fix for Launchpad #2060942
  (ACTPWR trigger built as a module; released 2026-02-04 in 6.8.0-1047.51).
  **RETRACTED 2026-08-17 23:00 — the inference drawn from this was WRONG.**
  This log originally concluded "a booted idle Zero 2 W shows a steady-ON LED,
  so completely dark genuinely means not-booted; the LED is a trustworthy
  witness." That is a **category error**: the ACT LED at power-on (GPIO29) is
  driven by **GPU firmware** — dt-blob `pins_pi02w`, `pin@p29` — *before any
  kernel exists*, so a kernel-side LED fix cannot govern the observation
  window. Worse, there is **no positive control**: this board has never once
  been observed with a lit ACT LED (it was dark before the re-image, and its
  state during the one successful boot was never recorded). **The LED evidence
  is void and must not be used to argue the board was already failing** — a
  Zero with no bootable card shows no light at all, which fully explains the
  pre-re-image darkness.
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

## 6. Serial capture attempt — 22:38–22:50, result NULL and UNINTERPRETABLE

FTDI USB-UART on `/dev/ttyUSB0` (kernel-detected `ftdi_sio`, world-readable
node), configured 115200 8N1 raw, held exclusively, adapter stable throughout
(no re-enumeration in dmesg during the window). **10-minute capture: 0 bytes.**

**This null does NOT establish "the ROM never read the card"** — confidence it
is valid evidence for that specific claim ≈ **10%**; confidence it is simply
uninterpretable ≈ **85%**. Two independent defeaters:

1. **Non-identification.** Pre-Pi4 silicon has **no mask-ROM UART**. The first
   possible byte requires `bootcode.bin` to have been read AND executed, so
   silence covers the whole union: no 5 V, dead PMIC, SoC in reset, SoC not
   clocking, card not selected, card not read. "ROM never read the card" is a
   strict *subset* of what silence means.
2. **No positive control.** No byte has ever transited this adapter → this
   wiring → this terminal from this board. A TX↔TX swap is silent; a HAT-
   connected C1 loading GPIO14 is silent; and it was never confirmed the board
   was even powered during the window.

Instrumentation validity itself checks out *in principle*: the `BOOT_UART`
sed-patch is the officially documented technique, field-confirmed on a Zero
2 W (KittenLabs 2024); firmware stage uses **PL011 at a firmware-fixed
115200**, so the mini-UART/core-clock instability does not apply and a baud
mismatch would give garbage, not silence; Bluetooth is irrelevant pre-kernel,
so the missing `disable-bt` is not a factor; and our `uart_2ndstage=1` landed
in the `[all]` section (verified) so the conditional-filter trap does not
apply. One counter-precedent exists: raspberrypi/documentation#1357, a
byte-correct patch on a Pi 3B+ producing nothing, closed unexplained.

**Gate before this test is repeated**: FTDI loopback self-test (jumper the
adapter's own TX→RX, type, see echo). PASS ⇒ null survives as a datum.
FAIL ⇒ strike the capture from the record entirely.

## 7. Card 1 RE-IMAGED — 23:10, operator decision

Operator re-flashed card 1 with Raspberry Pi Imager (observed in progress,
PID 952468). Consequences:
- **Revert ledger R1/R2 CLEARED** — the `bootcode.bin` patch and
  `uart_2ndstage=1` are wiped with the re-image. No debt outstanding.
- **Firmware-stage UART instrumentation is GONE.** Any further boot attempt
  on this card emits nothing before the kernel; re-instrument if that
  visibility is wanted again.
- Card 1's forensic contents are overwritten. All extracted findings above
  were already recorded here before the flash; a file-level evidence copy was
  attempted at 23:10 but refused because Imager held the device exclusively.

## 8. NEW HAZARDS identified by research — read before the next power-on

1. **⚠ FTDI back-feed may itself be causing the darkness.** A 3.3 V adapter's
   TX idles HIGH; with the Pi unpowered this back-feeds through the GPIO
   clamp diode into the 3V3 rail and is a **documented cause of a Pi that
   never starts until the wire is removed**. Rule: **GND first, Pi powered
   first, adapter USB last** — and test at least once with the adapter
   fully disconnected.
2. **⚠ Adeept HAT dual-source.** The RaspTank HAT powers the Pi **via the
   GPIO header**, and Adeept's own docs forbid simultaneous USB + Vin. A Pi
   on the HAT while fed at PWR IN is that forbidden configuration — a
   documented killer of the 3V3 regulator. Never run any test with two
   sources live.
3. **Never hot-replug at the Pi's micro-USB to power-cycle** — that is the
   exact mechanical action suspected of lifting the PWR-IN pads. Switch
   power upstream (inline switch / at the wall).
4. **Underside test pads (CORE, 1V8, RUN) are ~1 mm and close-spaced** — a
   slipped probe permanently kills the SoC. Prefer header pins 1/2/4/6.
5. **DMM in the 10 A jack used for a voltage reading = dead short.** Check
   the jack before probing.

---

## Revert ledger — CLEARED 2026-08-17 23:10 by the card re-image

| # | Change | Where | Revert |
|---|---|---|---|
| R1 | `bootcode.bin` BOOT_UART=1 | card `system-boot/` | `cp bootcode.bin.orig bootcode.bin` |
| R2 | `config.txt` `uart_2ndstage=1` | card `system-boot/` | delete the marked block |

**Why this mattered**: both send firmware chatter out **GPIO14**, the RPLIDAR
C1's RX line (CLAUDE.md: "UART is the lidar's") — left in place they would
inject bytes at the lidar every boot. **Both are now gone with the re-image;
no debt outstanding.** Re-read this ledger if the instrumentation is ever
re-applied.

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

## 9. Session end — 2026-08-17 ~23:40

| Test | Result | Weight |
|---|---|---|
| Plain boot, card re-imaged | still dark | — |
| USB device-boot enumeration, SD removed | **nothing enumerated** | ⚠️ see below |
| Cable proof: same micro-USB cable enumerated a Logitech G915 keyboard | **cable carries data** ✅ | high |
| Multimeter rail check | **NOT RUN** | — |

> [!WARNING]
> **The USB negative is not yet valid.** It was run without excluding false
> negative **F1** — whether the connection grounded the OTG **ID pin**. A cable
> proven data-capable on another device is fully compatible with an **OTG
> adapter** that forces the SoC into *host* mode, where it will never enumerate
> as a device. A plain micro-B **cable** is required, and it must go into the
> **middle** port marked `USB`, not `PWR IN`.
>
> Until that clean re-run, **"dead SoC" is unsupported by the evidence.**
> Discovered in the 2026-08-18 research pass, after the session ended.

**Where it stands**: undetermined. Two observations carry weight zero on this
board family (dark LED, silent UART — see the triage doc's "two facts"), one
observation is invalid pending a re-run, and the decisive rail measurement was
never taken.

## Next — the procedure now lives in [pi-hardware-triage.md](pi-hardware-triage.md)

The ladder, test procedures, false-negative list and truth table that used to
be written out here have been **promoted into
[pi-hardware-triage.md](pi-hardware-triage.md)** so there is exactly one
canonical copy that cannot drift. The rules they implied are in
[hardware-rules.md](hardware-rules.md).

**Tomorrow, in order**: clean **T2** (plain micro-B cable, `USB` port, no SD,
nothing in `PWR IN`, board bare off the HAT) → **T3** rail voltages (pin 2 =
5 V, pin 1 = 3.3 V, black on pin 6) → verdict from the truth table.

<details>
<summary>Superseded — the 2026-08-17 23:15 version of this plan (kept for provenance)</summary>

## Superseded — REVISED 2026-08-17 23:15 after the validity research

The old plan (instrumented UART power-on) is superseded: the instrumentation
is gone with the re-image, and the research showed that test cannot identify
the fault anyway (§6). Revised order, cheapest and most-decisive first:

1. **Power on with the FTDI COMPLETELY DISCONNECTED**, Pi bare off the HAT,
   nothing on the GPIO header. Hazard 1 in §8 says the adapter itself can be
   holding the board off. Free; do this before anything else.
2. **FTDI loopback self-test** — the gate that makes any future serial null
   meaningful.
3. **rpiboot / USB device-mode enumeration** — *the highest-information
   action*. SD card OUT, Pi bare, nothing on GPIO, data-capable micro-USB
   cable into the Pi's **centre `USB` (OTG)** port — NOT `PWR IN` — direct to
   a laptop port, no hub. Watch `lsusb`/`dmesg` for **`0a5c:2764` (BCM2710
   Boot)**, allow 30 s, repeat 3 power cycles before calling it negative.
   - **PASS** (enumerates; a loop on "Sending bootcode.bin" still counts):
     SoC, boot ROM, PMIC, core rails, oscillator and USB PHY are all ALIVE —
     the board is not dead. It also **powers through OTG, bypassing the
     suspect PWR-IN joint**, so it tests the top hypothesis in the same
     action. Follow with: retry a normal PWR-IN boot bare (still dark ⇒
     PWR-IN connector/cable confirmed), and `rpiboot -d
     mass-storage-gadget` (card never appears while the laptop reader reads
     it fine ⇒ **SoC alive, SD interface dead**, no desoldering needed).
   - **NEGATIVE** after all gotchas cleared: SoC is not executing its boot
     ROM. Confirm with the DMM — 5 V at header pin 2, 3V3 at pin 1, black on
     pin 6. **5 V present + 3V3 absent is the decisive board-death
     signature** ⇒ replace the board. 5 V absent ⇒ power path, not yet a
     board verdict.

### Posterior ranking of why the board is dark (research, 2026-08-17)

The decisive prior: **it booted completely, minutes earlier.** That kills the
storage-degradation and always-bad-slot narratives. The only events between
working and dark were a yanked power cable and re-application of power.

| Rank | Hypothesis | P |
|---|---|---|
| 1 | micro-USB **PWR-IN joint / cable / power path** — the only physical action taken was pulling the plug, the exact mechanism that lifts the Zero's PWR-IN pads | ~0.27 |
| 2 | **HAT / chassis interference** (GPIO-fed dual-source, FTDI/C1 back-feed, RUN pad) | ~0.22 |
| 3 | **SD not read** (slot contacts/seating) — signature matches, but the card was *not* removed between the good boot and the first dark power-on | ~0.18 |
| 4 | **Dead SoC / PMIC / rail short** | ~0.15 |
| — | boot files unreadable by the Pi's SD controller though clean in a reader; board booting but invisible | ~0.08 |

## Superseded — Phase 1, one instrumented cold power-on

Bare Pi off the chassis, card seated firmly, USB-UART on pins 6 (GND) /
8 (GPIO14 TXD → adapter RX) / 10 (GPIO15 RXD → adapter TX) at 115200 8N1,
HDMI attached, **eyes on the ACT LED from t=0**. Lidar wires stay off (they
contend for the same pins). Outcomes: UART banner within ~1 s = ROM read the
card, fault is later · rainbow/partial = firmware ran, decode where it stops ·
total silence + dark = ROM never loaded `bootcode.bin` → contacts → USB
`lsusb 0a5c:2764` board-aliveness test → multimeter on pins 2/6 → freshly
flashed spare card.

Full ladder and rationale: **[pi-hardware-triage.md](pi-hardware-triage.md)**
(promoted 2026-08-18 from the out-of-repo session plan, so the procedure lives
in version control alongside the code it serves).

</details>
