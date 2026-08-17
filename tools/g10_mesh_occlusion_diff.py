#!/usr/bin/env python3
"""G10 — the mesh-intrusion gate. RTX lidar raycasts RENDER geometry, so a
cosmetic chassis mesh crossing the z=0.10 scan plane would silently corrupt
the twin's sensor truth. This gate runs BEFORE any G3' sectors are banked.

    # after check_twin_occlusion --json against BOTH arena builds:
    ./tools/g10_mesh_occlusion_diff.py \
        --primitives g10_primitives.json --mesh g10_mesh.json

Pass (rasptank_twin.occlusion_sectors.compare_sectors): identical sector
COUNT; every matched edge within 0.75 deg (1 beam @ ~500/rev); total masked
width delta <= 1.5 deg (2 beams). Fail -> fix or strip the mesh; NEVER
widen the mask to absorb cosmetic geometry.

Appends a labelled row to rasptank_twin/g10_mesh_intrusion.json
(g4_results-style: history preserved, rows dated by the caller's label).
"""
import argparse
import json
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'rasptank_twin'))
from rasptank_twin.occlusion_sectors import compare_sectors   # noqa: E402

OUT = os.path.join(REPO, 'rasptank_twin', 'g10_mesh_intrusion.json')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--primitives', required=True,
                    help='check_twin_occlusion --json output, primitives arena')
    ap.add_argument('--mesh', required=True,
                    help='check_twin_occlusion --json output, mesh arena')
    ap.add_argument('--label', default='unlabelled')
    args = ap.parse_args()

    ref = json.load(open(args.primitives))
    cand = json.load(open(args.mesh))
    verdict = compare_sectors(ref['sectors'], cand['sectors'])

    print(f'G10 mesh-intrusion: primitives {len(ref["sectors"])} sectors '
          f'({ref["total_occluded_deg"]:.1f} deg) vs mesh '
          f'{len(cand["sectors"])} sectors ({cand["total_occluded_deg"]:.1f} deg)')
    for line in verdict['detail']:
        print(f'  {line}')
    print('RESULT:', 'PASS' if verdict['pass'] else
          'FAIL — fix/strip the mesh, never widen the mask')

    rows = []
    if os.path.exists(OUT):
        rows = json.load(open(OUT))
    rows.append({'label': args.label, 'verdict': verdict,
                 'primitives': ref, 'mesh': cand})
    json.dump(rows, open(OUT, 'w'), indent=2)
    print(f'row appended -> {OUT}')
    return 0 if verdict['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
