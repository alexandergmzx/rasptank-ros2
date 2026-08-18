# Hardware rules — read before touching the robot

Short by design. Every rule here was **earned**, not imagined: either by the
2026-08-17 bench session (which ended with a Pi that booted once and never
again) or by vendor documentation found while diagnosing it.

Origin tags: `[session]` = learned the hard way on 2026-08-17 · `[vendor doc]`
= official Raspberry Pi / Adeept documentation · `[community]` = reproduced
field report.

> [!WARNING]
> The Pi Zero range has **no undervoltage detector** and **no power LED**
> `[vendor doc]`. It cannot tell you it is browning out, and a dark board
> looks identical whether it has no power, a dead SoC, or an unreadable card.
> Never infer board health from the LED or from a clean log.

---

## 1. Power — the rules that kill boards

| # | Rule | Why | If broken |
|---|---|---|---|
| P1 | **Exactly ONE 5 V source at any instant.** HAT-on-GPIO **XOR** micro-USB `PWR IN` **XOR** host-USB via the `USB` port. Never two. | The Adeept HAT feeds 5 V **through the GPIO header**, which lands *downstream* of the Pi's input protection — the same class of bypass the vendor calls back-powering `[vendor doc]`. On a Zero 2 W, a second source with something on the data port **reproducibly prevents boot** `[community]` | Board won't boot; at worst the 3V3 regulator dies. **Leading theory for the 2026-08-17 failure** |
| P2 | **Never hot-replug at the Pi's micro-USB to power-cycle.** Switch upstream — inline switch or at the wall | The micro-USB pads on a Zero lift under repeated mechanical stress; this is the #1 mechanical failure on a cable-stressed board `[community]` | Intermittent, then permanent, dead power path |
| P3 | Use a **short, thick** cable and a supply rated ≥ 2 A (project standard: ≥ 3 A) | Long thin cables drop enough voltage to stop boot; the board can't warn you (see the callout above) | Random boot failures that look like a dead board |
| P4 | Unplug **all** peripherals when diagnosing power | Any device can sink current or back-power | False readings, wasted hours |

## 2. GPIO and UART — the rule that may have caused tonight

| # | Rule | Why | If broken |
|---|---|---|---|
| G1 | **Never connect a 3.3 V USB-UART to an unpowered Pi.** Order: GND first → power the Pi → adapter USB last | The adapter's TX idles HIGH; into an unpowered board it back-feeds the 3V3 rail through the GPIO clamp diode. Documented cause of a Pi that will not start **until the wire is removed** | Board sits dark and looks dead while being perfectly healthy |
| G2 | Nothing on the GPIO header during OS bring-up unless the step needs it | Same back-feed class, plus HAT conflicts (P1) | Unexplained no-boot |
| G3 | **GPIO14/15 belong to the RPLIDAR C1** (`dtoverlay=disable-bt`, 460800 baud) | CLAUDE.md hard constraint: "UART is the lidar's" | Lidar contention |
| G4 | If you enable firmware-stage debug (`BOOT_UART=1` in `bootcode.bin`, `uart_2ndstage=1` in `config.txt`), **remove it before reconnecting the lidar** | 115200 debug traffic collides with the C1's 460800 claim on the same pins | Corrupt lidar stream, mystery scan failures |

## 3. Shutdown — where tonight's failure began

| # | Rule | Why |
|---|---|---|
| S1 | **Always `sudo poweroff`** (or `sudo shutdown -h now`) and wait for the LED to settle before removing power | Yanking power is the documented cause of "booted once, never again" `[community]` — it corrupts the **card**. Note it does *not* explain a board that fails the USB liveness test; keep the two separate |
| S2 | On the robot, prefer a clean shutdown over the power switch whenever the Pi is reachable | Same reason, and the robot will be switched off at the battery often |
| S3 | Record what you did at session end in `day0-session-log.md` | An undocumented state change is the thing you will disbelieve tomorrow |

## 4. Probing and measurement

| # | Rule | Why |
|---|---|---|
| M1 | **Check the DMM is in the voltage jack**, not the 10 A current jack, before touching anything | Meter in the current jack across a supply = dead short |
| M2 | Prefer **header pins 1 / 2 / 6** over the underside test pads for routine checks | The pads are ~1 mm and close-spaced; one slip shorts CORE or 1V8 and kills the SoC permanently |
| M3 | Reference every reading to a **GND pad or header pin 6**, and say which pin a number came from | A voltage without a reference point is not a measurement |

## 5. SD card handling

| # | Rule | Why |
|---|---|---|
| C1 | Reseat **deliberately and log it**, don't cycle casually | Every insertion wears a friction-fit holder — and if slot contacts are the hypothesis, each cycle changes the system under test |
| C2 | A card that reads perfectly in a **USB reader is not exonerated** | Readers have their own SD controller and fresh contacts; the Pi's slot is direct 3.3 V SD-mode with conservative timing. A card can pass one and fail the other |
| C3 | Never re-image the card that holds evidence — flash the spare | Re-imaging destroys logs and discriminates nothing when the media already reads clean |

## 6. Absolute prohibitions

> [!CAUTION]
> These are irreversible or destructive. No exceptions.

| ⛔ Never | Why |
|---|---|
| Run `program_usb_boot_mode=1` on any board here | OTP is **permanent and cannot be undone**. The Zero 2 W already ships with both USB-boot bits set, so there is zero benefit and permanent risk — on a 3A+ it *permanently* disables USB device-mode boot |
| Connect two 5 V sources simultaneously (rule P1) | Bypasses input protection; reproducibly prevents boot |
| Energise motors with the robot on its tracks | Floor rules — robot elevated, hand on the switch (D-08 consequence) |
| Wait for the Pi 4/5 HDMI diagnostic screen on a Zero 2 W | **It does not exist** on pre-Pi4 hardware — no EEPROM bootloader. Pure wasted bench time |
| Conclude "dead board" from a dark LED or a silent UART | Neither observable discriminates anything on a Zero 2 W — see [pi-hardware-triage.md](pi-hardware-triage.md) |

---

## Session-start checklist

- [ ] Robot bare / off the chassis if this is board-level work
- [ ] Exactly one 5 V source identified and confirmed (P1)
- [ ] Nothing on the GPIO header that this step doesn't need (G2)
- [ ] Power switched upstream, not at the Pi's connector (P2)
- [ ] Multimeter in the **voltage** jack (M1)
- [ ] Session log open, ready to record

## Session-end checklist

- [ ] `sudo poweroff`, LED settled, **then** remove power (S1)
- [ ] Debug instrumentation reverted if any was applied (G4)
- [ ] Numbers recorded with their evidence tags in the session log (S3)
- [ ] Anything left in a non-default state written down

---

**See also**: [pi-hardware-triage.md](pi-hardware-triage.md) when a board won't
boot · [day0-runbook.md](day0-runbook.md) for provisioning ·
[day0-session-log.md](day0-session-log.md) for the history that produced these
rules.
