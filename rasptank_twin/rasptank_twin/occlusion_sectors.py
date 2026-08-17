"""Self-hit sector accumulation + comparison, ROS-free.

Extracted at the rebuild (2026-08-16) from tools/check_twin_occlusion.py so
the SAME logic serves: G3'/P1 (the live/bag instrument), G9 (per-arm-pose
envelope mapping), and G10 (mesh-vs-primitives intrusion diff). The audit's
M-14 lesson applies: this module exists so the logic is unit-tested instead
of living untested in a tools script.

Conventions (unchanged from the gated instrument):
- Beam angles rounded to 0.01 deg keys.
- No-returns normalized to a -1.0 marker: real drivers + the 2d sim publish
  +inf, Isaac FlatScan publishes -1.0 [measured 2026-08-08], and both count
  as candidate self-hits on a static robot in a WALLED arena.
- A beam is a self-hit when its MEDIAN recorded range is below self_range
  (the -1.0 marker always is).
- Contiguous sectors split on gaps > gap_deg (2.0).
"""
import math
from collections import defaultdict


def new_accumulator():
    return defaultdict(list)


def accumulate(beams, angle_min_rad, angle_increment_rad, ranges, range_min):
    """Fold one scan into the accumulator (mutates and returns it)."""
    inc = math.degrees(angle_increment_rad)
    a0 = math.degrees(angle_min_rad)
    for i, r in enumerate(ranges):
        a = round(a0 + i * inc, 2)
        if not math.isfinite(r) or r < range_min:
            beams[a].append(-1.0)
        else:
            beams[a].append(r)
    return beams


def _med(values):
    s = sorted(values)
    return s[len(s) // 2]


def sectors_from_beams(beams, self_range=0.30, gap_deg=2.0):
    """-> list of sector dicts: start/end/width (deg), median/min range (m,
    -1.0 = below range_min), beams (count)."""
    hits = sorted((a, _med(rs), min(rs)) for a, rs in beams.items()
                  if _med(rs) < self_range)
    if not hits:
        return []
    groups, cur = [], [hits[0]]
    for h in hits[1:]:
        if h[0] - cur[-1][0] <= gap_deg:
            cur.append(h)
        else:
            groups.append(cur)
            cur = [h]
    groups.append(cur)
    return [{
        'start_deg': g[0][0],
        'end_deg': g[-1][0],
        'width_deg': round(g[-1][0] - g[0][0], 2),
        'median_range_m': _med([b[1] for b in g]),
        'min_range_m': min(b[2] for b in g),
        'beams': len(g),
    } for g in groups]


def total_occluded_deg(sectors):
    return round(sum(s['width_deg'] for s in sectors), 2)


def compare_sectors(reference, candidate, edge_tol_deg=0.75,
                    total_tol_deg=1.5):
    """G10 verdict: does `candidate` (mesh build) reproduce `reference`
    (primitives build)? Sector COUNT must match exactly (a new sector = the
    mesh intruding into the scan plane); matched sectors' edges must agree
    within edge_tol_deg (1 beam at ~500 beams/rev); total masked width
    within total_tol_deg (2 beams). Sectors are matched greedily by nearest
    start edge. Returns a dict with pass/fail + per-check detail."""
    detail = []
    ok = True
    if len(reference) != len(candidate):
        ok = False
        detail.append(f'sector count {len(candidate)} != reference '
                      f'{len(reference)} — new/lost occluder')
        return {'pass': False, 'detail': detail}
    remaining = list(candidate)
    for ref in reference:
        best = min(remaining,
                   key=lambda c: abs(c['start_deg'] - ref['start_deg']))
        remaining.remove(best)
        for edge in ('start_deg', 'end_deg'):
            delta = abs(best[edge] - ref[edge])
            if delta > edge_tol_deg:
                ok = False
                detail.append(f'{edge} {best[edge]:.2f} vs {ref[edge]:.2f} '
                              f'(|d|={delta:.2f} > {edge_tol_deg})')
    dt = abs(total_occluded_deg(reference) - total_occluded_deg(candidate))
    if dt > total_tol_deg:
        ok = False
        detail.append(f'total width delta {dt:.2f} > {total_tol_deg}')
    if ok:
        detail.append('all edges within tolerance')
    return {'pass': ok, 'detail': detail,
            'total_reference_deg': total_occluded_deg(reference),
            'total_candidate_deg': total_occluded_deg(candidate)}
