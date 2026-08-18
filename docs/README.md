# robot2 hardware docs

Bench documentation for the physical RaspTank (robot2). System-level design
lives in the fleet repo (`robot-fleet/docs/architecture.md`); the robot's hard
truth is `../CLAUDE.md`. These four files are the *hands-on-hardware* layer.

| Doc | What it is | Read it when |
|---|---|---|
| **[hardware-rules.md](hardware-rules.md)** | The short "never do this" card — power, GPIO, shutdown, probing. Every rule earned the hard way | **Before touching hardware. Every session.** |
| **[day0-runbook.md](day0-runbook.md)** | Blank SD → a robot answering `ros2 topic hz`. Procedure, in order, with a printable checklist (§10) | Provisioning a board |
| **[pi-hardware-triage.md](pi-hardware-triage.md)** | Non-invasive Zero 2 W boot-failure triage → keep / fix / replace verdict | A Pi won't boot |
| **[day0-session-log.md](day0-session-log.md)** | What actually happened, with measurements and retractions | Checking history, or writing up a session |

## Start here

**Provisioning a board?** → [hardware-rules.md](hardware-rules.md) §1–§2, then
[day0-runbook.md](day0-runbook.md) from §1. Print §10 as your checklist.

**A board won't boot?** → [pi-hardware-triage.md](pi-hardware-triage.md).
Run test **T2** (USB liveness) before anything else — on a Zero 2 W the LED and
the serial console discriminate *nothing*, and T2 is the only test that
identifies the failing stage.

**Recording results?** → append to [day0-session-log.md](day0-session-log.md)
with evidence tags from CLAUDE.md's legend. A number without provenance is a bug.

## What is and isn't covered here

| Topic | Lives in |
|---|---|
| Power path, boot failure, LEDs, SD slot, board verdicts | **here** — `pi-hardware-triage.md` |
| Provisioning phases, OS install, first SSH, ROS bring-up | **here** — `day0-runbook.md` |
| Motors, IMU, lidar, rosdep, systemd units, rail margin under lidar spin-up | fleet repo `docs/bench-cards/` (A1–A14) |
| Assumptions table A1–A19, topic contract, hard constraints | `../CLAUDE.md` |
| Decisions D-nn, open items OI-nn | fleet repo `docs/architecture.md` |

## Status — 2026-08-18

| Item | State |
|---|---|
| OI-06 (does Ubuntu 24.04 boot on a Zero 2 W?) | **Booting PROVEN** `[measured 2026-08-17]` — cloud-init 288 s, WiFi, DHCP, zero OOM. Still OPEN: time-to-SSH and `free -m` were never reached |
| OI-09 (sllidar_ros2 on Jazzy/arm64) | Untouched — no build has run on a Pi |
| `provision_pi.py` phases run on hardware | **None yet** |
| First board (2026-08-17) | Dark after one successful boot. Triage incomplete — see triage doc appendix |
