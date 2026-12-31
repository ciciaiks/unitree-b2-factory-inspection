"""Check the existing fixed patrol against a registered trinary PGM/YAML map."""
import argparse
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label
import yaml

PKG = Path(__file__).resolve().parents[1] / 'src' / 'b2_gazebo'
sys.path.insert(0, str(PKG / 'scripts'))
from plant_geometry import DOCK, plant_route


def reference(south_b=False):
    """Optional alternative between the two meter stops via the surveyed south aisle."""
    for step in plant_route():
        if south_b and step[5]=='B' and step[1]==12.5:
            yield (step[0],7.,*step[2:])
        else:
            yield step


def check(path, transform, radius, south_b=False, steps=None):
    meta = yaml.safe_load(path.read_text(encoding='utf-8'))
    if meta.get('mode', 'trinary') != 'trinary' or meta['negate'] != 0:
        raise ValueError('Expected trinary PGM with negate=0')
    res = float(meta['resolution'])
    if not 0 < res or not 0 < radius:
        raise ValueError('Positive resolution and radius required')
    with Image.open(path.parent / meta['image']) as image:
        pixels = np.flipud(np.asarray(image.convert('L')))
    free = (1 - pixels / 255.) < meta['free_thresh']
    clearance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * res
    regions, _ = label(clearance > radius)
    # First register world coordinates to the saved map, then undo map origin.
    dx, dy, angle = transform
    ox, oy, yaw = meta['origin']

    def rotation(a):
        return np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])

    def cells(points):
        local = (points @ rotation(angle) + [dx-ox, dy-oy]) @ rotation(-yaw)
        x, y = np.floor(local / res).astype(int).T
        valid = (x >= 0) & (x < free.shape[1]) & (y >= 0) & (y < free.shape[0])
        return y.clip(0, free.shape[0]-1), x.clip(0, free.shape[1]-1), valid

    y, x, valid = cells(np.array([DOCK[:2]]))
    root = regions[y[0], x[0]] if valid[0] else 0
    failures = {}
    minimum = math.inf
    start = np.array(DOCK[:2])
    for step in reference(south_b) if steps is None else steps:
        end = np.array(step[:2])
        n = math.ceil(np.linalg.norm(end-start) / min(.01, res/2)) + 1
        pts = np.linspace(start, end, n)
        y, x, valid = cells(pts)
        distance = np.where(valid, clearance[y, x], 0.)
        minimum = min(minimum, distance.min())
        bad = ~valid | (distance <= radius) | (regions[y, x] != root)
        if bad.any():
            idx = bad.argmax()
            failures.setdefault(step[5], tuple(pts[idx].round(2)))
        start = end
    print(f'{path.name}: dock_component={root}, minimum_grid_clearance={minimum:.3f} m')
    for phase, xy in failures.items():
        print(f'CHECK {phase}: first affected world point {xy}')
    return bool(root) and not failures


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('yaml', type=Path)
    parser.add_argument('--world-to-map', type=float, nargs=3, required=True,
                        metavar=('DX_M', 'DY_M', 'YAW_RAD'))
    parser.add_argument('--radius', type=float, default=.80)
    parser.add_argument('--south-b',action='store_true')
    parser.add_argument('--candidate',type=Path,help='Validated variant of the waypoint list (JSON)')
    args = parser.parse_args()
    import json
    steps = json.loads(args.candidate.read_text(encoding='utf8')) if args.candidate else None
    passed = check(args.yaml, args.world_to_map, args.radius, args.south_b,steps)
    print('PASS' if passed else 'FAIL')
    sys.exit(0 if passed else 1)
