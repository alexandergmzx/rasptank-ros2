"""cmd_vel -> track efforts, ROS-free — same split as governor.py.

Open-loop by construction: there are NO encoders (D-05), so effort is a
normalized fraction of an [estimate] top speed, not a closed-loop velocity.
The mapping is deliberately the simplest thing that is honest:

    forward_effort = vx / max_speed          (clamped to [-1, 1])
    yaw_effort     = wz / max_yaw            (clamped to [-1, 1])
    left  = forward_effort - yaw_effort      (clamped, trimmed)
    right = forward_effort + yaw_effort

REP-103 signs [provisional until hardware]: +x forward, +z yaw CCW (a left
turn), so +wz speeds up the RIGHT track. The P0 bench check (tracks free)
verifies both track directions and the yaw sense before the robot meets a
floor; `invert_left`/`invert_right` absorb a backwards motor without code
changes.

Every constant is [estimate] until P2 measures this chassis; max_speed and
max_yaw default to the governor's caps so the bridge's clamp is congruent
with (and strictly redundant to) the governor above it — the bridge clamps
AGAIN because it is the last writer before hardware and trusts nobody.
"""
import math
from dataclasses import dataclass


@dataclass
class DriveConfig:
    # Defaults mirror GovernorConfig's caps [estimate — Yahboom priors].
    max_speed: float = 0.35      # m/s at effort 1.0
    max_yaw: float = 1.5         # rad/s at yaw effort 1.0
    # Stiction floor: efforts below this move nothing but heat [estimate — the
    # vendor demo drives at duty 60/100; 0.0 disables until P2 measures].
    min_effort: float = 0.0
    trim_left: float = 1.0       # per-track gain match [estimate until P2]
    trim_right: float = 1.0
    invert_left: bool = False    # flipped by P0 if a motor runs backwards
    invert_right: bool = False


@dataclass
class TrackCommand:
    left: float
    right: float
    dropped_lateral: bool        # vy was nonzero and discarded
    fault: str                   # non-finite input etc.; '' when clean


def _clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


def mix(vx: float, vy: float, wz: float, cfg: DriveConfig) -> TrackCommand:
    """Body twist -> (left, right) efforts in [-1, 1]. Fail-closed on garbage."""
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return TrackCommand(0.0, 0.0, False, 'non-finite command -> zeroed')

    dropped = vy != 0.0          # tracks cannot strafe; loudness is the node's job

    f = _clamp(vx / cfg.max_speed) if cfg.max_speed > 0 else 0.0
    y = _clamp(wz / cfg.max_yaw) if cfg.max_yaw > 0 else 0.0

    left = _clamp((f - y) * cfg.trim_left)
    right = _clamp((f + y) * cfg.trim_right)

    if cfg.min_effort > 0.0:
        if 0.0 < abs(left) < cfg.min_effort:
            left = math.copysign(cfg.min_effort, left)
        if 0.0 < abs(right) < cfg.min_effort:
            right = math.copysign(cfg.min_effort, right)

    if cfg.invert_left:
        left = -left
    if cfg.invert_right:
        right = -right

    return TrackCommand(left, right, dropped, '')
