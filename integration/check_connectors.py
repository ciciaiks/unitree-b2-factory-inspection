"""Check the four approaches modified for the obstacle trial on both maps."""
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from PIL import Image
import yaml
from cycle_model import experiment, connector
from mission import ROOT, MAP, length

TRIAL = [('B','BASE'),('C','BASE'),('B','D'),('A','D')]


def obstacles(path):
    meta = yaml.safe_load(path.read_text(encoding='utf8'))
    array = np.asarray(Image.open(path.parent/meta['image']))[::-1]
    cells = np.argwhere(array < 230)[:,::-1]
    return cKDTree(np.array(meta['origin'][:2])+(cells+.5)*meta['resolution'])


def lower_bound(points, tree):
    # The distance function is 1-Lipschitz. Keep the rounding allowance.
    xy = np.vstack([np.linspace(a,b,1+max(1,int(np.ceil(np.linalg.norm(np.subtract(a,b))/.002))))
                    for a,b in zip(points,points[1:])])
    return float(tree.query(xy)[0].min()-.001)


def verify():
    m = experiment('scored')
    maps = [obstacles(p) for p in (MAP/'coverage_plant_lio.yaml',
                                   ROOT/'src/b2_gazebo/maps/coverage_plant.yaml')]
    rows = []
    for a,b in TRIAL:
        m.ga.pos = a
        pts = connector(m,b)
        lo,hi = (lower_bound(pts,tree) for tree in maps)
        if min(lo,hi) < .8:
            raise ValueError(f'Invalid clearance: {a}-{b} {lo}, {hi}')
        rows.append(dict(edge=a+'-'+b,prior_m=m.ga.roads[a,b],trial_m=round(length(pts),4),
                         lio_lower_m=round(lo,4),gazebo_lower_m=round(hi,4)))
    return rows


if __name__=='__main__':
    for row in verify():
        print(row)
