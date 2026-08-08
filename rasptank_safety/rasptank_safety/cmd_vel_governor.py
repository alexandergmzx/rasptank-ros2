"""cmd_vel_governor — STUB, design only. Runs on the Pi.

Port of yahboomcar_safety's governor PATTERN (topic flow identical):

    teleop/Nav2 (ground station) --> <ns>/cmd_vel_raw --> [governor] --> <ns>/cmd_vel --> motor_bridge
                                              ^                              ^
                                    <ns>/scan_filtered            [cmd_vel_deadman] (sub AND pub)

Why it lives on the Pi and not the ground station (decision D-02, same rule as
MicroROS): no safety function may depend on the link. The governor consumes the
LOCAL filtered scan and gates the LOCAL motor topic; a WiFi drop starves
`cmd_vel_raw`, the cmd_timeout path stops the robot on the Pi, with no radio in
the loop. On the Yahboom that stop was impossible (firmware across WiFi, no
watchdog — measured 45 s of driving after publisher death). Here it is the
design's whole point, and it makes the RaspTank fail-closed where the Yahboom
is fail-open.

Changes from the yahboomcar original, per the reuse audit
(docs/research-plan.md):
- Topics come from parameters/namespace — the original hard-codes /cmd_vel,
  /cmd_vel_raw, /scan; that is the one real porting friction it has.
- Subscribes the FILTERED scan (post/arm sectors masked, P1) so a post at a
  fixed bearing doesn't read as a permanent 0.1 m obstacle.
- Every tuned constant (stop/slow distance, sector half-angle, max speed, yaw
  caps, reverse cap, scan/cmd timeouts) is [estimate] for this chassis until
  the P2 measurements; the yahboomcar values are priors, not answers — tracks
  are not wheels, and this robot's braking has never been measured.
- Keep: taper, fail-closed stale-scan/stale-cmd stops, reverse-is-blind cap,
  bypass detection naming offending nodes in an ERROR log, zero-on-exit.
"""


def main() -> None:
    raise SystemExit(
        'rasptank_safety.cmd_vel_governor is a stub — not implemented. '
        'Port gate is research-plan P2 (measured stop, not a demo).')
