"""Decision logic for the RaspTank command deadman.

Port of the yahboomcar_safety deadman PATTERN (same maintainer, MIT). Kept
free of ROS types so it can be unit-tested without a robot — same split as
governor.py / cmd_vel_governor.py.

WHY THIS EXISTS HERE
--------------------
On the Yahboom the motivation was a firmware with no command watchdog,
measured to hold a speed forever. The RaspTank's motor layer is first-party
(rasptank_base.motor_bridge), so a watchdog COULD live there — but it does
not exist yet (the bridge is a stub, hardware-gated), and the deadman's
argument is independent of it: no publisher can be relied on to clean up
after itself, because SIGKILL cannot be caught. A separate watching process
is the only software mitigation that survives the governor dying, whatever
the motor layer eventually does. The simulator models a latching motor layer
(the conservative case) so this can be exercised now.

Unlike the Yahboom, everything here runs ON THE ROBOT: deadman, governor and
motor bridge share the Pi, so a WiFi drop does not sever the deadman from
the motors (decision D-02). What it still cannot cover is its own death —
that is systemd's job (rasptank-safety.service, Restart=always) and, on a
floor, the power switch's.
"""
from dataclasses import dataclass


@dataclass
class DeadmanConfig:
    # [estimate]: Yahboom prior. Its 0.5 s was chosen against measured WiFi
    # jitter on the command path; here the watched topic is Pi-local, so a
    # tighter timeout may hold without spurious trips. P2 decides.
    timeout: float = 0.5        # s: no cmd this recent, after a move -> intervene
    hold: float = 2.0           # s: keep sending zeros this long once triggered
    zero_epsilon: float = 1e-6  # below this a command counts as a stop


def is_moving_command(vx, vy, wz, cfg):
    """Did this command ask the robot to move?

    Non-finite values count as moving: a NaN reaching the motor layer is not
    something to assume is harmless, and intervening on it is the fail-closed
    choice.
    """
    for v in (vx, vy, wz):
        if v != v:                      # NaN
            return True
        if abs(v) > cfg.zero_epsilon:
            return True
    return False


def should_intervene(last_was_moving, age, cfg):
    """True when the robot was last told to move and nobody has spoken since.

    `age` is seconds since the last command, or None if none has ever
    arrived. A silent topic with no history is NOT an intervention case —
    nothing has been commanded, so there is nothing latched to expire.
    """
    if not last_was_moving:
        return False                    # last word was "stop"; already handled
    if age is None:
        return False
    return age > cfg.timeout
