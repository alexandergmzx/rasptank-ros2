"""Speed-limiting logic for the RaspTank lidar safety governor.

Port of the yahboomcar_safety governor PATTERN (same maintainer, MIT), per the
fleet reuse audit: the decision logic is unchanged — it was measured and
audited on the Yahboom — while every tuned constant below is re-labelled for
what it now is: a PRIOR from a different chassis, [estimate] here until the
P2 measurements on the RaspTank's own tracks.

Kept free of ROS types on purpose, so the decision function can be unit-tested
exhaustively without a robot, a simulator, or a running ROS graph.
`cmd_vel_governor.py` is the thin ROS wrapper around it.

Design stance, inherited: this is a FILTER, not a behaviour. It never invents
motion, it only reduces what was asked for. Fail-closed everywhere: missing,
stale, malformed data and NaNs all mean stop.

What is DIFFERENT from the Yahboom original:
  * Nothing in the decision function. The differences live in the wrapper
    (parameterised topics — the original hard-codes /cmd_vel, /cmd_vel_raw,
    /scan) and in the constants' provenance, stated above.
  * The scan it judges is the FILTERED scan (occlusion sectors masked, OI-02):
    a post at a fixed bearing must not read as a permanent 0.1 m obstacle.
"""
import math
from dataclasses import dataclass

# Nodes that are SUPPOSED to publish the governed cmd topic alongside the
# governor. The deadman's whole job is to publish zeros there when a driver
# dies; flagging it as a bypass would make a mandatory safety launch fail its
# own preflight (found by external audit on the Yahboom).
EXPECTED_PUBLISHERS = ('cmd_vel_deadman',)


def bypassing_nodes(publishers, me, expected=EXPECTED_PUBLISHERS):
    """Split governed-topic publishers into (unexpected, expected_seen).

    Matched on node name rather than full path so a namespaced deadman still
    counts. Anything calling itself cmd_vel_deadman is trusted — acceptable,
    because a hostile publisher on this graph can simply drive the robot
    anyway; there is no authorisation boundary.
    """
    unexpected, seen = [], []
    for full in publishers:
        if full == me:
            continue
        (seen if full.rsplit('/', 1)[-1] in expected else unexpected).append(full)
    return unexpected, seen


@dataclass
class GovernorConfig:
    # ALL VALUES [estimate]: Yahboom-measured priors, NOT RaspTank measurements.
    # Tracks are not wheels; braking on this chassis has never been measured.
    # P2 replaces each of these with a number earned on this robot.
    stop_distance: float = 0.35      # m: hard stop inside this
    slow_distance: float = 0.90      # m: begin scaling down here
    sector_half_angle: float = 0.785  # rad (45 deg)
    max_speed: float = 0.35          # m/s: absolute cap on forward speed
    max_yaw: float = 1.5             # rad/s: absolute cap on yaw
    # Rotation near an obstacle sweeps the footprint CORNERS past what the
    # forward sector can see. Gated rather than forbidden: rotating in place
    # is how the operator escapes a stop. Note skid-steer rotates by design —
    # this cap will matter more here than on the Yahboom.
    max_yaw_near: float = 0.4        # rad/s: cap on yaw inside stop_distance
    # Reverse is entirely sensor-blind: the C1 faces forward-mounted but the
    # REAR sector is occluded by the chassis body [observed, unquantified
    # until P1]. "Unprotected" should not also mean "at full speed".
    max_reverse_speed: float = 0.10  # m/s
    # Tracks cannot strafe. Zeroed here rather than trusting the bridge to
    # drop it.
    allow_lateral: bool = False
    scan_timeout: float = 0.5        # s: no lidar this recent -> stop
    cmd_timeout: float = 0.3         # s: no operator input this recent -> stop.
    #                                  On the RaspTank this is also the LINK-LOSS
    #                                  stop: cmd_vel_raw arrives over WiFi, and
    #                                  its silence is how a dead link presents
    #                                  (decision D-02).
    min_valid_range: float = 0.02    # m: below this the reading is noise


@dataclass
class Decision:
    vx: float
    vy: float
    wz: float
    reason: str          # why the output differs from the request; '' when untouched
    limited: bool
    min_range: float     # nearest obstacle seen in the forward sector, inf if none


def forward_min_range(ranges, angle_min, angle_increment, cfg):
    """Nearest valid return within +/- sector_half_angle of straight ahead.

    Returns inf when the sector holds no valid reading. Callers must treat inf
    as "unknown", not "clear" — an empty sector can equally mean a blind lidar
    or (here) a fully-masked one.
    """
    if not ranges or angle_increment == 0:
        return math.inf
    nearest = math.inf
    for i, r in enumerate(ranges):
        if r is None:
            continue
        if not math.isfinite(r) or r < cfg.min_valid_range:
            continue
        angle = angle_min + i * angle_increment
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if abs(angle) <= cfg.sector_half_angle:
            nearest = min(nearest, r)
    return nearest


def decide(vx, vy, wz, min_range, scan_age, cmd_age, cfg):
    """Body twist + lidar state -> the twist that may actually be sent.

    Rules in priority order; earlier rules win, so a stale scan cannot be
    overridden by a comfortable-looking range. Semantics identical to the
    audited Yahboom implementation.
    """
    # 1. No recent lidar means no basis for any forward motion.
    if scan_age is None or scan_age > cfg.scan_timeout:
        return Decision(0.0, 0.0, 0.0, 'scan stale or missing', True, min_range)

    # 2. No recent operator input: assume the operator (or the link) is gone.
    if cmd_age is None or cmd_age > cfg.cmd_timeout:
        return Decision(0.0, 0.0, 0.0, 'command stale', True, min_range)

    # 3. Garbage in the request is not something to pass through.
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return Decision(0.0, 0.0, 0.0, 'non-finite command', True, min_range)

    reasons = []
    out_vx, out_vy, out_wz = vx, vy, wz

    # 4. Lateral motion: tracks cannot strafe, and the forward sector could
    #    not vouch for sideways clearance even if they could.
    if not cfg.allow_lateral:
        if out_vy != 0.0:
            reasons.append('lateral zeroed')
        out_vy = 0.0
    elif abs(out_vy) > cfg.max_speed:
        out_vy = math.copysign(cfg.max_speed, out_vy)
        reasons.append('lateral capped')

    # 5. Absolute caps, independent of obstacles.
    if out_vx > cfg.max_speed:
        out_vx = cfg.max_speed
        reasons.append('speed capped')
    elif out_vx < -cfg.max_reverse_speed:
        out_vx = -cfg.max_reverse_speed
        reasons.append('reverse capped (rear is sensor-blind)')
    if abs(out_wz) > cfg.max_yaw:
        out_wz = math.copysign(cfg.max_yaw, out_wz)
        reasons.append('yaw capped')

    # 6. Rotation near an obstacle, whether or not also translating.
    if math.isfinite(min_range) and min_range <= cfg.stop_distance \
            and abs(out_wz) > cfg.max_yaw_near:
        out_wz = math.copysign(cfg.max_yaw_near, out_wz)
        reasons.append(f'yaw gated at {min_range:.2f} m')

    # 7. Obstacle rules apply to FORWARD motion only. Every stop path zeroes
    #    BOTH translation axes (a Yahboom audit finding: linear.y once leaked
    #    through an obstacle stop).
    if out_vx > 0.0:
        if min_range == math.inf:
            return Decision(0.0, 0.0, out_wz,
                            '; '.join(reasons + ['no valid lidar returns']),
                            True, min_range)
        if min_range <= cfg.stop_distance:
            return Decision(0.0, 0.0, out_wz,
                            '; '.join(reasons + [f'obstacle at {min_range:.2f} m']),
                            True, min_range)
        if min_range < cfg.slow_distance:
            span = cfg.slow_distance - cfg.stop_distance
            scale = (min_range - cfg.stop_distance) / span if span > 0 else 0.0
            scale = max(0.0, min(1.0, scale))
            out_vx *= scale
            reasons.append(f'slowed to {scale:.2f} at {min_range:.2f} m')

    return Decision(out_vx, out_vy, out_wz, '; '.join(reasons), bool(reasons), min_range)
