"""cmd_vel_deadman — STUB, design only. Runs on the Pi, as a SEPARATE process.

Port of yahboomcar_safety's deadman PATTERN:

    sub+pub  <ns>/cmd_vel   — kept alive by traffic on the topic itself; if the
    last observed command was a move and nobody has spoken for > timeout, latch
    and republish zeros. Separate process specifically so it outlives a
    governor crash (measured on the Yahboom: 693/762 ms stop where the
    unprotected car drove forever).

Changes from the original: parameterised topic/namespace; timeout re-derived
for this system at P2 — the Yahboom's 0.5 s was chosen against measured WiFi
jitter, but here BOTH endpoints are on the Pi, so the loop has no radio hop
and a tighter timeout may hold without spurious trips. [estimate until
measured.]

Keep: fail-closed NaN handling (NaN counts as moving), zero-epsilon release
logic, zero on every exit path. SIGKILL of the deadman itself remains
uncovered by software — that is what the P2 kill-test measures around, and why
the power switch rule carries over from MicroROS unchanged.
"""


def main() -> None:
    raise SystemExit(
        'rasptank_safety.cmd_vel_deadman is a stub — not implemented. '
        'Port gate is research-plan P2.')
