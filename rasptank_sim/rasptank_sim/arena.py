"""The RaspTank test room as line segments, a C1-shaped lidar that sees it,
and the occlusion machinery.

ROS-free so the geometry is testable against known answers. The room/raycast
approach is ported from yahboomcar_sim.arena (same maintainer, MIT), which
measured that a bare 4x4 m room is NOT degenerate for scan matching (median
isotropy 0.914) — the finding this fleet's occlusion work (P1) will re-check
under a masked FOV.

C1 SHAPE — every number [vendor claim] until P0 measures the real device:
  * 5000 samples/s and a 12 m range are stated on Slamtec's product page
    (research-log 2026-08-07). The page does NOT state a scan rate; ~10 Hz is
    the commonly quoted figure, giving 5000/10 = 500 beams/rev. All three are
    parameters on the sim node, so P0's measured values drop in without a
    code change.
  * range_min 0.05 m is the stated blind range.

OCCLUSION: the real C1 sits among 3 arm-support posts, plus the stowed arm
[observed; angles NOT measured — OI-02]. `apply_occluders` models them as
angular sectors with a fixed occluder range: the raw scan sees the occluder
(near-range returns), the filtered scan has those beams removed — mirroring
what the laser_filters LaserScanSectorFilter chain will do on the real Pi.
The default sector list is EMPTY: numbers appear when P1 measures them, in
param/scan_mask.yaml and mirrored into the sim's parameter.
"""
import math

import numpy as np

# [vendor claim] — see module docstring. Parameters on the node; these are defaults.
C1_BEAMS = 500
C1_RANGE_MIN = 0.05
C1_RANGE_MAX = 12.0
C1_SCAN_HZ = 10.0

# The test arena. Same 4x4 m footprint as the Yahboom sim's measured-sane
# default; independent instance (independent arenas are accepted this phase —
# the shared two-robot arena is the P5-sim milestone).
ROOM_W = 4.0
ROOM_H = 4.0
BOX_SIZE = 0.4


def segments_room(w=ROOM_W, h=ROOM_H):
    hw, hh = w / 2, h / 2
    return [((-hw, -hh), (hw, -hh)), ((hw, -hh), (hw, hh)),
            ((hw, hh), (-hw, hh)), ((-hw, hh), (-hw, -hh))]


def segments_box(cx, cy, s=BOX_SIZE):
    h = s / 2
    c = [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]
    return [(c[i], c[(i + 1) % 4]) for i in range(4)]


def default_arena(boxes=((-1.2, 0.8), (0.9, -1.1), (1.2, 1.0))):
    """4x4 room with boxes: something for the governor to stop for, and
    something to break the rotational symmetry a square room offers a lost
    matcher. Box positions differ from the Yahboom arena on purpose — two
    robots' sims sharing coordinates by copy-paste would hide a namespace
    leak between them (a robot mapping the OTHER robot's arena would look
    correct)."""
    segs = list(segments_room())
    for cx, cy in boxes:
        segs += segments_box(cx, cy)
    return segs


def raycast(origin, yaw, segs, n_beams=C1_BEAMS,
            r_min=C1_RANGE_MIN, r_max=C1_RANGE_MAX):
    """One scan. Ranges in the SENSOR frame, ordered from angle_min = -pi.

    Beams that hit nothing within range are +inf — what a real driver reports
    and what scan_to_xy() drops. Returning r_max instead would invent a
    cylindrical wall at 12 m that a matcher would happily match against.
    """
    ox, oy = origin
    out = np.full(n_beams, np.inf)
    step = 2 * math.pi / n_beams
    for i in range(n_beams):
        a = yaw - math.pi + i * step
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for (x1, y1), (x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
            u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
            if r_min < t < best and 0.0 <= u <= 1.0:
                best = t
        if best <= r_max:
            out[i] = best
    return out


def parse_sectors(flat):
    """[s1,e1,r1, s2,e2,r2, ...] (degrees, degrees, metres) -> list of triples.

    Flat because ROS 2 parameters cannot carry nested lists. Degrees because
    that is how P1's measurement will be recorded in scan_mask.yaml. A
    malformed length is an error, not a truncation — a silently half-applied
    mask is worse than none.
    """
    if len(flat) % 3 != 0:
        raise ValueError(
            f'occlusion_sectors needs flat triples [start_deg, end_deg, range_m], '
            f'got {len(flat)} values')
    return [(float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
            for i in range(0, len(flat), 3)]


def _sector_mask(n_beams, start_deg, end_deg):
    """Boolean mask of beams inside [start, end] degrees, sensor frame,
    angle_min = -180. Handles sectors crossing the +/-180 seam."""
    step = 360.0 / n_beams
    angles = -180.0 + np.arange(n_beams) * step
    s, e = start_deg, end_deg
    if s <= e:
        return (angles >= s) & (angles <= e)
    return (angles >= s) | (angles <= e)        # wraps the seam


def apply_occluders(ranges, sectors, mode):
    """Model the posts/arm in a scan.

    mode='raw':      beams inside a sector return the occluder range when the
                     world behind it is farther — what the C1 physically sees.
    mode='filtered': those beams become +inf (removed), mirroring the
                     LaserScanSectorFilter chain's output on the real Pi.
                     (The chain marks removed points non-finite; consumers
                     drop non-finite either way.)
    """
    out = np.array(ranges, dtype=float, copy=True)
    n = len(out)
    for start_deg, end_deg, r_occ in sectors:
        m = _sector_mask(n, start_deg, end_deg)
        if mode == 'raw':
            out[m] = np.minimum(out[m], r_occ)
        elif mode == 'filtered':
            out[m] = np.inf
        else:
            raise ValueError(f'unknown occluder mode {mode!r}')
    return out
