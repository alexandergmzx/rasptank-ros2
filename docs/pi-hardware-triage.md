# Pi Zero 2 W won't boot — non-invasive triage to a verdict

Scope: **non-invasive only.** Multimeter, USB cable, swaps, eyes. No soldering,
no component-level work. Ends in a keep / power-path-fix / replace verdict.

Written 2026-08-17 after a board booted once and then went permanently dark.
Sources are official Raspberry Pi documentation and the community Boot Problems
Sticky; every claim is linked at the bottom.

> [!IMPORTANT]
> **Read [hardware-rules.md](hardware-rules.md) first.** Rule P1 (exactly one
> 5 V source) and rule G1 (never wire a UART to an unpowered Pi) are the two
> that most often *cause* the symptom you are about to debug.

---

## The two facts that change everything

Most Pi troubleshooting advice on the internet is written for a Pi 3/4/5 and
**is actively misleading on a Zero 2 W**. Internalise these before you start:

| # | Fact | Consequence |
|---|---|---|
| **1** | The Zero's single green LED is driven by **GPIO29 from firmware loaded off the SD card**. There is **no rail-driven power LED** at all. | A dark LED is consistent with *every* failure hypothesis — no power, dead SoC, dead regulator, unreadable card, dead slot. **It discriminates nothing. Weight it at zero.** |
| **2** | The SoC mask ROM has **no UART output** on pre-Pi4 silicon. The first byte you can ever see requires `bootcode.bin` to already be **read AND executing** — and `bootcode.bin` lives on the SD card. | A silent serial console — *even fully instrumented* — is consistent with every hypothesis too. **Also weight it at zero.** |

Corollary that catches people: the Zero range has **no undervoltage detector**,
so a log showing "zero undervoltage events" is *not* evidence of a healthy
supply. The board is simply incapable of reporting it.

**What does discriminate: the USB liveness test (T2) and the rail voltages
(T3).** Everything below is organised around getting to those cleanly.

---

## Boot stages — what is observable, and when

Every stage's code lives **on the SD card**. Nothing is in on-board flash;
there is no EEPROM bootloader on this board.

| # | Stage | Runs on | ACT LED | HDMI | UART (stock) | UART (instrumented) | Failure here looks like |
|:-:|---|---|---|---|---|---|---|
| 0 | **SoC mask ROM** | VPU, on-die | **Dark** — ROM never drives GPIO29 | Nothing | Silent | **Silent** — instrumentation lives in `bootcode.bin`, which hasn't loaded | Board looks 100% dead. Only tells: **USB enumeration**, rail voltages, current draw |
| 1 | **SD probe** (ROM reads `bootcode.bin`) | VPU ROM | Dark | Nothing | Silent | Silent | **5 s timeout**, then falls through to USB boot. Externally identical to stage 0 |
| 2 | **`bootcode.bin`** — brings up SDRAM | VPU | **First LED activity** | Nothing yet | Silent | ✅ `BOOT_UART=1` → immediate output @115200 8N1 on GPIO14 | 0L/8S SDRAM failure · 0L/9S insufficient SDRAM |
| 3 | **`start.elf`** — parses `config.txt`, inits HDMI, loads kernel | VPU | Activity flicker; **blink codes come from here** | ✅ **Rainbow splash** — best "firmware got this far" marker | Silent | ✅ `uart_2ndstage=1` | 0L/4S `start*.elf` not found · 0L/3S generic · 2L/1S–2L/3S partition · 0L/7S kernel not found |
| 4 | **Kernel** | Arm A53 ×4 | Flashes **OFF** on SD activity (Zero polarity is inverted vs big Pis) | Console | ✅ `console=serial0,115200` (drop `quiet` for the full scroll) | ✅ | Panic or silent hang. **Card corruption usually lands here**, not earlier |

> [!NOTE]
> The rainbow splash is drawn by `start.elf` — so *any* rainbow means the
> firmware chain reached stage 3. A black screen means nothing on its own,
> because there is no BIOS and nothing to display until the card is read.

## LED blink codes

Pattern = long flashes, then short, repeating after a ~2 s pause. **Every code
below is emitted by firmware already loaded from the card** — so *no code at
all* is its own diagnosis (stage 0 or 1), not an absence of information.

| Long | Short | Meaning | Applies to Zero 2 W? |
|:-:|:-:|---|:-:|
| 0 | 3 | Generic boot failure | ✅ |
| 0 | 4 | `start*.elf` not found | ✅ |
| 0 | 7 | Kernel image not found | ✅ |
| 0 | 8 | SDRAM failure | ✅ |
| 0 | 9 | Insufficient SDRAM | ✅ |
| 0 | 10 | HALT state | ✅ |
| 2 | 1 | Partition not FAT | ✅ |
| 2 | 2 | Failed to read from partition | ✅ |
| 2 | 3 | Extended partition not FAT | ✅ |
| 4 | 4 | Unsupported board type | ✅ |
| 4 | 5 | Fatal firmware error | ✅ |
| 4 | 6 / 7 | Power failure type A / B | ✅ |
| 1 | 2 | SD card overcurrent | ❌ Pi 4/5 |
| 2 | 4 | File signature/hash mismatch | ❌ Pi 4/5 |
| 3 | 1–4 | SPI EEPROM / I2C / secure-boot errors | ❌ Pi 4/5 — no boot EEPROM here |
| 4 | 3 | RP1 not found | ❌ Pi 5 only |

> [!WARNING]
> The Boot Problems Sticky carries an **older, conflicting** short-flash-only
> set where 3 = `start.elf` not found and 4 = `start.elf` corrupt. On a
> pre-Pi4 board, read 3-vs-4 short flashes as **"the firmware chain broke
> around `start.elf`"** and don't over-read the distinction. 7 and 8 agree in
> both tables and are reliable.

---

## Decision tree

Printable version first — Mermaid doesn't render in VS Code preview or on paper.

```text
START — Zero 2 W will not boot
│
├─[0] CLEAR THE FIXTURE  (most one-shot failures die right here)
│     • Board OUT of the chassis, HAT REMOVED
│     • EXACTLY ONE 5 V source (rule P1). Nothing on the GPIO header (G1/G2)
│     • Known-good ≥2 A supply, short thick cable. No SD. No HDMI.
│
├─[1] ⭐ USB DEVICE-BOOT LIVENESS  ← ALWAYS FIRST. Nothing else identifies.
│     Preconditions, ALL mandatory (see False Negatives — most "dead board"
│     verdicts are one of these):
│       (a) NO SD card inserted
│       (b) NOTHING in PWR IN — the host powers the board
│       (c) plain micro-B DATA CABLE into the port marked "USB" (the MIDDLE
│           one) — NOT an OTG adapter, NOT charge-only
│       (d) straight into the host, no hub
│     Watch:  dmesg -w   |   lsusb        for  0a5c:2764  "BCM2710 Boot"
│     Allow 10 s. Retry once after a 60 s power-off.
│     │
│     ├── ENUMERATES ──────────► SoC + ALL RAILS ARE ALIVE.  Go to [2]
│     │                          Dead-power / dead-regulator / dead-SoC are
│     │                          ALL eliminated in one shot.
│     │
│     └── NOTHING ─────────────► Go to [5]  (do NOT conclude "dead" yet)
│
├─[2] SoC IS ALIVE — the fault is in the storage chain
│     ├─[2a] Known-good card in the suspect Pi
│     │       ├── boots ─────────► ROOT CAUSE: bad card / bad image.  DONE
│     │       └── no boot ───────► [2b]
│     └─[2b] Suspect card in a known-good Pi (or a USB reader)
│             ├── reads/boots ───► card is fine ⇒ SUSPECT THE SLOT
│             │                    inspect the holder under magnification:
│             │                    bent or recessed contacts, cracked plastic
│             └── fails ─────────► CARD IS DEAD. Replace.  DONE
│
├─[5] NO ENUMERATION — exclude every false negative BEFORE blaming silicon
│     F1 OTG adapter grounding the ID pin?   F2 wrong micro-USB port?
│     F3 charge-only cable?                  F4 card still inserted?
│     F5 hub in the path?                    F6 weak host port (<350 mA)?
│     ANY unresolved ──────────► fix it and RETURN TO [1]
│     ALL excluded ────────────► [6]
│
├─[6] RAIL MEASUREMENTS  (DMM in the VOLTAGE jack; black on pin 6)
│     ├── 5 V absent or sagging
│     │      ────────────────► (A) DEAD POWER PATH — RECOVERABLE
│     │                        • suspect the PWR IN connector / cable
│     │                        • a blown polyfuse SELF-RECOVERS over DAYS —
│     │                          park the board 72 h and retest before
│     │                          condemning it
│     ├── 5 V ✅ but 3V3 absent/low
│     │      ────────────────► (B) DEAD REGULATOR — RETIRE THE BOARD
│     └── 5 V ✅ and 3V3 ✅
│            ────────────────► [7]
│
└─[7] RAILS GOOD, STILL NO ENUMERATION
      ├─ Current draw: ~0 mA into good rails = SoC not clocking
      │                ≫350 mA into a dark board = internal short
      ├─ Heat test: SoC hot within 30 s = LATCH-UP / ESD damage, fatal
      └─ Cross-swap: same PSU + cable + card in a known-good Zero 2 W
         ═══════════════════════════════════════════════════════════
          (C) DEAD SoC — verdict valid ONLY after [5] and [6] both clear
         ═══════════════════════════════════════════════════════════
```

```mermaid
flowchart TD
    S[Zero 2 W will not boot] --> F[Clear the fixture:<br/>HAT off, one 5V source,<br/>nothing on GPIO, no SD]
    F --> T2{{"T2: USB liveness<br/>lsusb for 0a5c:2764"}}
    T2 -->|Enumerates| ALIVE[SoC + rails ALIVE<br/>fault is in the storage chain]
    T2 -->|Nothing| FN{All false negatives<br/>F1-F6 excluded?}
    FN -->|No| FIX[Fix the setup] --> T2
    FN -->|Yes| T3{{"T3: rail voltages<br/>pin 2 = 5V, pin 1 = 3V3"}}
    ALIVE --> SW{Known-good card boots<br/>in the suspect Pi?}
    SW -->|Yes| VCARD[VERDICT: bad card or image<br/>reimage and continue]
    SW -->|No| VSLOT[VERDICT: SD slot or contacts<br/>board otherwise healthy]
    T3 -->|No 5V| VPWR[VERDICT: power path<br/>RECOVERABLE - connector or cable<br/>polyfuse self-heals over days]
    T3 -->|5V yes, no 3V3| VREG[VERDICT: dead regulator<br/>RETIRE]
    T3 -->|Both present| VSOC[VERDICT: dead SoC<br/>RETIRE - only valid after<br/>false negatives excluded]
    style VCARD fill:#1a7f37,color:#fff
    style VSLOT fill:#9a6700,color:#fff
    style VPWR fill:#9a6700,color:#fff
    style VREG fill:#cf222e,color:#fff
    style VSOC fill:#cf222e,color:#fff
    style T2 fill:#0969da,color:#fff
    style T3 fill:#0969da,color:#fff
```

---

## Test procedures

### T2 — USB device-boot liveness ⭐ the decisive test

No SD card needed, and it **powers the board through the OTG port, bypassing
the `PWR IN` connector entirely** — so it tests the SoC and the most common
power-path fault in one action.

| | |
|---|---|
| **Setup** | Board bare (no HAT, no chassis). **No SD card.** **Nothing in `PWR IN`.** Plain micro-B data cable from the port marked `USB` (the middle connector, between mini-HDMI and PWR IN) straight into a host USB port — no hub |
| **Watch** | `dmesg -w` in one terminal, or poll `lsusb` |
| **Expect** | `0a5c:2764` — product string `BCM2710 Boot` — within ~1 s (empty slot) or ~6 s (card inserted, after the SD timeout). **Budget 10 s.** Retry once after a 60 s power-off |
| **PASS** | **The SoC, boot ROM, PMIC, all core rails, oscillator and USB PHY are alive. The board is NOT dead.** Go to the storage chain |
| **FAIL** | Only meaningful once every false negative below is excluded |

> [!NOTE]
> `0a5c:2763` / `BCM2708 Boot` is the **Pi 1 / Zero v1.3 / Zero W** value. Much
> community advice quotes 2763. On a **Zero 2 W it is `0a5c:2764`**.
>
> A unit that enumerates and then stalls on "Sending bootcode.bin" is a
> documented Zero 2 W quirk and **still counts as PASS** — it enumerated.

### ⛔ False negatives — read before trusting any T2 failure

| # | False negative | Why it defeats the test | Risk |
|:-:|---|---|:-:|
| **F1** | **OTG adapter, or anything grounding the ID pin** | The SoC reads OTGID to pick host-vs-device mode. Grounded ID ⇒ it tries to boot *from* USB and **never enumerates as a device**. An OTG adapter deliberately grounds ID — and is fully "data-capable", so proving the cable on another device does **not** exclude this | 🔴 |
| **F2** | **Wrong micro-USB port** (`PWR IN` instead of `USB`) | `PWR IN` has no D+/D− lines at all. Total silent false negative | 🔴 |
| **F3** | Charge-only cable | No data conductors | 🟠 |
| **F4** | A bootable SD card still inserted | SD boot wins; device mode is never reached | 🟠 |
| **F5** | USB hub in the path | Documented source of enumeration and back-powering failures. Test host-direct | 🟠 |
| **F6** | Weak host port | Zero 2 W typical active draw is **350 mA**. A shared/weak port can brown it out. Prefer a rear desktop port, short thick cable | 🟠 |

### T3 — Rail voltages (the confirmation)

DMM in the **voltage** jack. Black probe on **header pin 6** (GND) for both.

| Probe | Header pin | Expect | If wrong |
|---|:-:|---|---|
| 5 V input | **2** (or 4) | 5.0 – 5.2 V | Absent/sagging ⇒ **power path** — connector, cable, or supply. **Recoverable** |
| 3.3 V rail | **1** | ~3.3 V | Absent while 5 V is present ⇒ **dead regulator. Retire the board** |

**5 V present + 3.3 V absent is the decisive board-death signature.**
Both absent means the fault is upstream of the board and may just be a cable.

> [!CAUTION]
> Stay on the header pins. The underside test pads (CORE, 1V8, RUN, OTG) are
> ~1 mm and close-spaced — one slipped probe shorts CORE or 1V8 and kills the
> SoC permanently. They are documented in the official Zero 2 W test-pad
> drawing if you ever need them, but they are **out of scope for non-invasive
> triage**.

### T1 / T4 / T5 — cheap supporting reads

| ID | Test | Setup | Read |
|:-:|---|---|---|
| T1 | Bare-board LED | No SD, no HAT, known-good supply | Dark / solid / patterned. **Remember: dark proves nothing** |
| T4 | Current draw | Inline USB power meter on `PWR IN`, no SD | Live board pulls ≳100 mA (typical active 350 mA). ~0 mA = nothing running. ≫500 mA into a dark board = short or latch-up |
| T5 | Heat | Powered 30 s, finger on the SoC | Cold = fine. **Rapidly hot = latch-up / ESD damage, fatal** |

### T6 — FTDI loopback (only if you intend to trust a serial result)

Jumper the adapter's **own TX to its own RX**, open a terminal at 115200 8N1,
type. Characters must echo; remove the jumper and they must stop.

**PASS** ⇒ adapter, cable, driver and terminal are exonerated. **FAIL** ⇒ any
serial result you have collected is void and must be struck from the record.

Remember fact #2 above: even a *passing* loopback doesn't make serial silence
diagnostic, because nothing speaks before stage 2.

---

## Truth table — hypothesis vs observation

✅ present/normal · ❌ absent · ⚠️ abnormal · — uninformative

| Hypothesis | T1 LED | **T2 USB** | **T3 5 V** | **T3 3V3** | T4 current | T5 heat | Verdict |
|---|:-:|:-:|:-:|:-:|:-:|:-:|---|
| **A. Dead power path** (connector, cable, fuse) | ❌ | ❌ | ❌/⚠️ | ❌ | ~0 mA | cold | **Recoverable** — reseat/replace cable; polyfuse self-heals over days |
| **B. Dead regulator** | ❌ | ❌ | ✅ | ❌/⚠️ | low | cold | **Retire** |
| **C. Dead SoC** (latch-up/ESD) | ❌ | ❌ | ✅ | ✅ | ~0 or ≫ | **hot** | **Retire** — only after F1–F6 cleared |
| **D. Dead SD slot / contacts** | ❌ | ✅ | ✅ | ✅ | normal | cold | Board alive; slot suspect |
| **E. Bad card or image** | ❌ | ✅ | ✅ | ✅ | normal | cold | Reimage; swap-test to separate from D |
| **F. HAT / dual-source conflict** | ❌/erratic | ✅ *(HAT off)* | ⚠️ | ⚠️ | erratic | cold | **Symptom disappears with one power source.** Fix the wiring |
| **G. Healthy board, unbootable card** | ❌ | ✅ | ✅ | ✅ | normal | cold | Reimage. The sticky's *default* assumption |

**Three collapsing rules:**

1. **T2 positive ⇒ A, B and C are all eliminated at once.** That is why it runs first.
2. A silent instrumented UART is consistent with *every* row. Weight it at zero.
3. A dark LED is consistent with *every* row. Weight it at zero.

---

## Appendix — the 2026-08-17 board

What is actually known about *this* unit, and what is not.

| Evidence | Status |
|---|---|
| Booted Ubuntu 24.04 completely, once — cloud-init 288 s, WiFi, DHCP, no OOM | `[measured 2026-08-17]` |
| Power cut without clean shutdown at the end of that boot | `[session]` |
| Card media reads perfectly in a USB reader; filesystems clean; netplan correct | `[measured 2026-08-17]` |
| Every power-on since: dark LED, no HDMI, no serial (instrumented) | `[session]` — **weight zero**, per facts 1 and 2 |
| No USB enumeration, SD removed, on a cable proven data-capable on a keyboard | `[session]` — **NOT yet conclusive**, see below |

> [!WARNING]
> **The T2 result from 2026-08-17 is not yet valid.** It was run without
> checking false negative **F1** — whether the connection grounded the OTG ID
> pin. A cable "proven data-capable on another device" is fully compatible
> with an OTG adapter that forces the SoC into *host* mode, where it will
> never enumerate. **Re-run T2 with a plain micro-B cable before concluding
> anything.** Until then, "dead SoC" is unsupported by the evidence.

Posterior ranking before the clean T2 re-run:

| Rank | Hypothesis | P | Reasoning |
|:-:|---|:-:|---|
| 1 | micro-USB **PWR-IN path** | ~0.27 | The only physical event between working and dark was the power cable being pulled — the exact mechanism that lifts these pads |
| 2 | **HAT / dual-source** | ~0.22 | Adeept's HAT feeds 5 V via GPIO; simultaneous `PWR IN` is the vendor-forbidden config |
| 3 | **SD slot contacts** | ~0.18 | Signature matches, but the card was *not* removed between the good boot and the first dark power-on |
| 4 | **Dead SoC / regulator** | ~0.15 | Fits "worked once, then never", but a power removal is a low-energy event |

**Tomorrow's order:** clean T2 (plain cable, ID verified) → T3 rails → verdict.

---

## Sources

- Boot sequence (legacy, BCM2837 — this board): [bootflow-legacy.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/bootflow-legacy.adoc)
- LED warning flash codes: [led_blink_warnings.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/configuration/led_blink_warnings.adoc) · [rendered](https://www.raspberrypi.com/documentation/computers/configuration.html#led-warning-flash-codes)
- Power supplies, back-powering, undervoltage detector absent on the Zero range: [power-supplies.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc)
- Boot diagnostics screen is **Pi 4+ only**: [boot-eeprom-diagnostics.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/boot-eeprom-diagnostics.adoc)
- OTP bits / USB boot defaults: [otp-bits.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/otp-bits.adoc) · [boot-msd.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/boot-msd.adoc)
- Zero 2 W test pads + schematic: [raspberry-pi-schematics.adoc](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/raspberry-pi-schematics.adoc)
- `rpiboot` / mass-storage-gadget: [raspberrypi/usbboot](https://github.com/raspberrypi/usbboot)
- Boot Problems Sticky (decision structure, cross-swap protocol, shutdown hygiene): [forums.raspberrypi.com t=58151](https://forums.raspberrypi.com/viewtopic.php?t=58151)
- Zero 2 W dual-source power conflict, reproduced: [forums.raspberrypi.com t=365038](https://forums.raspberrypi.com/viewtopic.php?t=365038)
- "Is my Pi Zero dead?" (USB liveness test, port identification): [Adafruit](https://learn.adafruit.com/raspberry-pi-zero-creation/is-my-pi-zero-dead)

**Related in-repo**: [hardware-rules.md](hardware-rules.md) · [day0-runbook.md](day0-runbook.md) · [day0-session-log.md](day0-session-log.md) · fleet bench cards `../../../docs/bench-cards/` (A14 rail margin under lidar spin-up · A5/A13 deadman and units · A11 UART contention).
