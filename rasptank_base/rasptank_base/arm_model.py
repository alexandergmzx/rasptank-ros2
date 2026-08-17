"""The arm contract's shared logic, ROS-free — same split as governor/drive.

ONE implementation of the interlock state machine, command validation,
rate-limited first-order command shaping, and mimic expansion, consumed by
three thin frontends that must never diverge:

    rasptank_sim   fake_arm         (2d backend — kinematic echo)
    rasptank_twin  twin_arm_agent   (Isaac backend — feeds the articulation)
    rasptank_base  arm_bridge       (the Pi, post-P4 — writes PCA9685 counts)

Everything here speaks RADIANS and JOINT NAMES. The PCA9685 channel/count
mapping (OI-11 arm half, OPEN) belongs exclusively to the hardware bridge's
private calibration table — it appears nowhere in this module.

Interlock semantics (D-07's refuse-motion rule, sim-rehearsed by gate G8):
    1. Starts DISABLED. Commands while disabled are DROPPED, never queued;
       the echo keeps broadcasting the held pose so TF never lies.
    2. enable(True): subsequent commands track through the shaper.
    3. enable(False) mid-motion: FREEZE at the current shaped setpoint. Not
       return-to-stow — an interlock that moves the arm violates
       refuse-motion by construction, and a servo holding position at zero
       commanded motion is the least-action safe state.
    4. Re-enable without a fresh command: NO motion (the dropped command is
       never resurrected — the runaway-from-stale-command pattern).
    5. No arm deadman: positions latch and motion ceases when the shaper
       converges; a link drop cannot produce continuing motion.

Shaping [estimate until a bench servo step-response replaces them with
[measured] fits, post-P4]: per-joint rate limit RATE_MAX 3.5 rad/s [derived
from the MG946R 0.17 s/60deg vendor claim] and a first-order lag TAU 0.08 s
— an honest stand-in for a hobby servo's slew, not a claim about it.
"""
import math
from dataclasses import dataclass, field

# Canonical joint order — the wire order of every echo and servo_target.
# Limits [vendor source, Adeept_RaspTankPro server/servo.py:25-47 count
# travel x 2.556 counts/deg — unverified on hardware, OI-11]; they are
# cross-checked against the URDF by rasptank_description's test suite.
JOINT_LIMITS = {
    'arm_base_joint': (-1.024, 1.024),
    'shoulder_joint': (-0.956, 1.229),
    'elbow_joint': (-1.366, 1.366),
    'gripper_joint': (0.0, 0.70),
    'camera_tilt_joint': (-1.366, 1.366),
}
JOINT_ORDER = list(JOINT_LIMITS)
MIMIC_JOINT = 'gripper_mimic_joint'          # = -gripper_joint, expanded
MIMIC_SOURCE = 'gripper_joint'               # in software: RSP and the
MIMIC_MULTIPLIER = -1.0                      # importer need no mimic support

RATE_MAX = 3.5    # rad/s  [derived from vendor claim]
TAU = 0.08        # s      [estimate]


@dataclass
class CommandResult:
    accepted: bool
    reason: str = ''
    unknown_names: tuple = ()


@dataclass
class ArmModel:
    """State machine + shaper. Feed absolute times (seconds); the model
    never reads a clock — frontends own time, which keeps every clause
    unit-testable."""
    initial: dict = field(default_factory=dict)

    def __post_init__(self):
        pose = {n: 0.0 for n in JOINT_ORDER}
        for n, v in self.initial.items():
            if n in pose:
                pose[n] = self._clamp(n, float(v))
        self._shaped = dict(pose)    # what the echo reports
        self._target = dict(pose)    # what the shaper chases
        self.enabled = False         # clause 1: starts DISABLED

    @staticmethod
    def _clamp(name, value):
        lo, hi = JOINT_LIMITS[name]
        return min(hi, max(lo, value))

    # ---- contract entry points -------------------------------------
    def handle_enable(self, enable):
        """SetBool. Disabling freezes at the current shaped setpoint
        (clause 3) and discards any un-reached target (clause 4)."""
        if not enable:
            self._target = dict(self._shaped)
        self.enabled = bool(enable)
        return self.enabled

    def handle_command(self, names, positions):
        """JointState in: name-addressed, partial subsets allowed, unknown
        names dropped, values clamped to limits. Refused while disabled
        (clause 1) — dropped, not queued."""
        if len(names) != len(positions):
            return CommandResult(False, 'names/positions length mismatch')
        unknown = tuple(n for n in names if n not in JOINT_LIMITS)
        known = [(n, p) for n, p in zip(names, positions) if n in JOINT_LIMITS]
        if not known:
            return CommandResult(False, 'no known joints in command', unknown)
        if not self.enabled:
            return CommandResult(False, 'arm disabled (interlock)', unknown)
        for n, p in known:
            self._target[n] = self._clamp(n, float(p))
        return CommandResult(True, unknown_names=unknown)

    def step(self, dt):
        """Advance the shaper: first-order lag toward the target, slew
        clamped to RATE_MAX. Returns the new shaped setpoint dict."""
        if dt <= 0.0:
            return dict(self._shaped)
        alpha = 1.0 - math.exp(-dt / TAU)
        max_step = RATE_MAX * dt
        for n in JOINT_ORDER:
            err = self._target[n] - self._shaped[n]
            move = alpha * err
            move = math.copysign(min(abs(move), max_step), move) if move else 0.0
            self._shaped[n] += move
        return dict(self._shaped)

    # ---- outputs ----------------------------------------------------
    def echo(self):
        """(names, positions) for <ns>/arm/joint_state — canonical order
        plus the software-expanded mimic jaw."""
        names = JOINT_ORDER + [MIMIC_JOINT]
        pos = [self._shaped[n] for n in JOINT_ORDER]
        pos.append(MIMIC_MULTIPLIER * self._shaped[MIMIC_SOURCE])
        return names, pos

    def servo_target(self):
        """Canonical fixed-order positions for the sim-internal seam
        (<ns>/arm/servo_target) — no mimic; the consumer mirrors it."""
        return [self._shaped[n] for n in JOINT_ORDER]

    def settled(self, tol=1e-4):
        return all(abs(self._target[n] - self._shaped[n]) <= tol
                   for n in JOINT_ORDER)
