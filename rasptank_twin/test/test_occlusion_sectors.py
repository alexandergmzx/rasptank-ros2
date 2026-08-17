"""Unit tests for the extracted occlusion-sector logic — the twin package's
first unit suite (the tools script carried this logic untested; M-14)."""
import math

from rasptank_twin.occlusion_sectors import (
    accumulate, compare_sectors, new_accumulator, sectors_from_beams,
    total_occluded_deg,
)


def scan(ranges, angle_min_deg=-180.0, inc_deg=1.0, range_min=0.05):
    b = new_accumulator()
    return accumulate(b, math.radians(angle_min_deg), math.radians(inc_deg),
                      ranges, range_min)


def test_inf_and_negative_normalize_to_marker():
    b = scan([float('inf'), -1.0, 2.0])
    assert b[-180.0] == [-1.0]
    assert b[-179.0] == [-1.0]      # Isaac's -1.0 is below range_min
    assert b[-178.0] == [2.0]


def test_below_range_min_is_marker():
    b = scan([0.01])
    assert b[-180.0] == [-1.0]


def test_median_decides_self_hit():
    b = new_accumulator()
    for r in (0.1, 0.1, 5.0):       # median 0.1 -> self-hit
        accumulate(b, 0.0, 0.0, [r], 0.05)
    secs = sectors_from_beams(b, self_range=0.30)
    assert len(secs) == 1 and secs[0]['beams'] == 1


def test_gap_splits_sectors():
    b = new_accumulator()
    for a in (0.0, 1.0, 2.0, 10.0, 11.0):
        b[a] = [-1.0]
    secs = sectors_from_beams(b)
    assert len(secs) == 2
    assert secs[0]['start_deg'] == 0.0 and secs[0]['end_deg'] == 2.0
    assert secs[1]['start_deg'] == 10.0 and secs[1]['end_deg'] == 11.0
    assert total_occluded_deg(secs) == 3.0


def test_far_beams_are_not_self_hits():
    b = scan([5.0, 6.0, 7.0])
    assert sectors_from_beams(b) == []


def _sec(start, end):
    return {'start_deg': start, 'end_deg': end,
            'width_deg': round(end - start, 2),
            'median_range_m': -1.0, 'min_range_m': -1.0, 'beams': 1}


def test_compare_identical_passes():
    ref = [_sec(10.0, 17.0), _sec(160.0, 178.0)]
    v = compare_sectors(ref, [dict(s) for s in ref])
    assert v['pass']


def test_compare_within_one_beam_passes():
    ref = [_sec(10.0, 17.0)]
    v = compare_sectors(ref, [_sec(10.7, 17.5)])
    assert v['pass'], v['detail']


def test_compare_new_sector_fails():
    v = compare_sectors([_sec(10.0, 17.0)],
                        [_sec(10.0, 17.0), _sec(0.0, 1.0)])
    assert not v['pass']
    assert 'count' in v['detail'][0]


def test_compare_shifted_edge_fails():
    v = compare_sectors([_sec(10.0, 17.0)], [_sec(12.0, 17.0)])
    assert not v['pass']


def test_compare_matches_nearest_start():
    ref = [_sec(-139.0, -132.5), _sec(131.0, 138.2)]
    cand = [_sec(131.2, 138.0), _sec(-138.8, -132.6)]   # order scrambled
    assert compare_sectors(ref, cand)['pass']
