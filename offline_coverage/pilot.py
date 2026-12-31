"""Offline, static 2-D visibility experiment for factory_v2. No ROS calls."""
import csv
import json
from functools import lru_cache
from itertools import permutations
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage, sparse

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent / 'results'
MAP = ROOT / 'src/b2_gazebo/maps/factory_v2.yaml'
POINTS = ROOT / 'src/b2_patrol/config/waypoints.yaml'
# Analysis windows in metres, not site permissions or equipment labels.
ZONES = {'A': (-28, -8, 5.5, 19), 'B': (8, 28, 6, 19), 'C': (8, 27, -20, -6)}
RADII = (3, 4, 5)
METHODS = ('original', 'spread', 'greedy', 'budget')
CONFIG = json.loads((ROOT/'offline_ga/config.json').read_text(encoding='utf-8'))
PITCH = 0.25


class Yard:
    def __init__(self, map_path=MAP):
        meta = yaml.safe_load(map_path.read_text(encoding='utf-8'))
        self.res = meta['resolution']
        self.origin = np.array(meta['origin'][:2])
        assert meta['origin'][2] == 0 and self.res == .05 and not meta['negate']
        with Image.open(map_path.parent / meta['image']) as im:
            self.free = np.flipud(np.asarray(im) == 254)
        self.clearance = ndimage.distance_transform_edt(self.free) * self.res
        # Conservative centre mask, 0.1 m graph. Disallow diagonal corner cutting.
        ok = self.clearance[::2, ::2] >= .80
        ids = np.arange(ok.size).reshape(ok.shape)
        edges = []
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            src, dst = ids[:ok.shape[0]-dy], ids[dy:]
            if dx == 1:
                src, dst = src[:, :-1], dst[:, 1:]
            elif dx == -1:
                src, dst = src[:, 1:], dst[:, :-1]
            mask = ok.flat[src] & ok.flat[dst]
            if dx and dy:
                mask &= ok.flat[src+dx] & ok.flat[dst-dx]
            edges.append((src[mask], dst[mask], np.full(mask.sum(), .10*np.hypot(dx, dy))))
        u, v, w = map(np.concatenate, zip(*edges))
        graph = sparse.csr_matrix((w, (u, v)), shape=(ok.size, ok.size))
        self.graph = graph + graph.T
        self.shape = ok.shape
        components = sparse.csgraph.connected_components(self.graph)[1]
        start = self.nodes([[0, 0]])[0]
        assert ok.flat[start]
        self.reachable = components == components[start]

    def pixels(self, xy):
        return np.floor((np.asarray(xy)-self.origin)/self.res + 1e-8).astype(int)

    def nodes(self, xy):
        x, y = (self.pixels(xy)//2).T
        return np.ravel_multi_index((y, x), self.shape)

    @lru_cache(maxsize=64)
    def distances(self, node):
        return sparse.csgraph.dijkstra(self.graph, indices=int(node))


def grid(box, step, offset):
    x0, x1, y0, y1 = box
    x, y = np.meshgrid(np.arange(x0+offset, x1, step), np.arange(y0+offset, y1, step))
    return np.column_stack([x.ravel(), y.ravel()])


def sight_ranges(yard, stops, targets):
    """Approximate planar LOS. Blocked or out-of-range targets get infinity."""
    result = np.full((len(stops), len(targets)), np.inf)
    t = np.linspace(0, 1, int(np.ceil(max(RADII)*2/yard.res))+1)
    tx, ty = yard.pixels(targets).T
    for i, p in enumerate(stops):
        dist = np.linalg.norm(targets-p, axis=1)
        idx = np.flatnonzero(dist <= max(RADII))
        x, y = yard.pixels(p)
        # Interpolate between pixel centres on the original uninflated map.
        xx = np.rint(x + np.outer(tx[idx]-x, t)).astype(int)
        yy = np.rint(y + np.outer(ty[idx]-y, t)).astype(int)
        clear = yard.free[yy, xx].all(axis=1)
        result[i, idx[clear]] = dist[idx[clear]]
    return result


def select(stops, seen, method, budget=4):
    chosen = [0]  # retain the original inspection pose
    while method != 'original' and len(chosen) < budget:
        if method == 'spread':
            scores = np.linalg.norm(stops[:, None]-stops[chosen], axis=2).min(axis=1)
        elif method == 'greedy':
            missing = ~seen[chosen].any(axis=0)
            scores = (seen & missing).sum(axis=1)
        else:
            raise ValueError(method)
        scores[chosen] = -1
        if scores.max() <= 0:
            break
        chosen.append(int(scores.argmax()))
    return chosen


def limited(yard, tables, last):
    """Insert stops in round-robin order, sharing remaining metres across slots."""
    path = [(z, s[0]) for z, (s, _) in tables.items()]
    path = [('start', CONFIG['start']), *path, ('D', last), ('base', CONFIG['charger'])]
    chosen = {z: [0] for z in tables}
    slots = list(tables)*3
    for step, zone in enumerate(slots):
        nodes = yard.nodes([p for _, p in path])
        costs = [yard.distances(u)[v] for u, v in zip(nodes, nodes[1:])]
        allowance = (CONFIG['max_distance_m']-sum(costs))/(len(slots)-step)
        stops, seen = tables[zone]
        candidates = yard.nodes(stops)
        detours, indices = [], []
        for i, cost in enumerate(costs):
            if zone in (path[i][0], path[i+1][0]):
                detours.append(yard.distances(nodes[i])[candidates]
                               + yard.distances(nodes[i+1])[candidates] - cost)
                indices.append(i+1)
        extra = np.min(detours, axis=0)
        gains = (seen & ~seen[chosen[zone]].any(axis=0)).sum(axis=1)
        gains[chosen[zone]] = -1
        possible = np.flatnonzero((extra <= allowance+1e-8) & (gains > 0))
        if not len(possible):
            raise ValueError(f'No feasible insertion for {zone} under the allocated metres')
        pick = max(possible, key=lambda k: (gains[k], -extra[k]))
        path.insert(indices[np.argmin(np.asarray(detours)[:, pick])], (zone, stops[pick]))
        chosen[zone].append(pick)
    return chosen


def route(yard, groups, last):
    # Same A -> B -> C -> D order for every comparison. Optimise within zones.
    xy = np.vstack(([CONFIG['start']], *groups, [last, CONFIG['charger']]))
    nodes = yard.nodes(xy)
    assert yard.reachable[nodes].all()
    cost = np.array([yard.distances(n)[nodes] for n in nodes])
    paths = {0: (0., [0])}
    first = 1
    for group in [*groups, [last]]:
        best = {}
        for seq in permutations(range(first, first+len(group))):
            for prev, (total, path) in paths.items():
                size = total + cost[[prev, *seq[:-1]], list(seq)].sum()
                if seq[-1] not in best or size < best[seq[-1]][0]:
                    best[seq[-1]] = (size, path+list(seq))
        paths = best
        first += len(group)
    distance, order = paths[len(xy)-2]
    return distance, distance+cost[-2,-1], xy[order[1:]]


def draw(data, totals):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.lines import Line2D
    from matplotlib.colors import ListedColormap
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    font = next((f for f in ['Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei'] if f in fonts), None)
    def lang(zh, en):
        return zh if font else en
    plt.rcParams.update({'font.family': font or 'DejaVu Sans', 'font.size': 12})
    fig, axes = plt.subplots(3, 4, figsize=(15.2, 10))
    fig.subplots_adjust(left=.09, right=.985, top=.804, bottom=.08, hspace=.25, wspace=.08)
    fig.text(.03, .954, lang('B2 厂区巡检  /  增加停车位，能多看见多少区域？',
             'B2   /   How much more area can extra stops reveal?'), fontsize=21, weight='bold', color='#152e46')
    fig.text(.03, .913, lang('V2 静态地图    ·    4 m 假设半径    ·    仅在停车位环视    ·    各区独立统计二维可见率',
             'V2 static map    /    4 m assumed radius    /    360° at stops only    /    planar visibility by zone'), color='#526379')
    names = [lang('现有点位','Original'), lang('最远点采样','Farthest first'),
             lang('贪心最大覆盖','Greedy coverage'), lang('限里程贪心','Budgeted greedy')]
    zones = [lang('酸罐区','Acid tanks'), lang('变电站','Substation'), lang('制氧站','Oxygen')]
    palette = ['#354555', '#f4dfbd', '#61c5b2']
    for i, (zone, box) in enumerate(ZONES.items()):
        x0, x1, y0, y1 = box
        for j, method in enumerate(METHODS):
            ax = axes[i, j]
            pts, seen, stops = data[zone, method]
            raster = np.zeros((round((y1-y0)/PITCH), round((x1-x0)/PITCH)), int)
            c, r = ((pts-[x0, y0])/PITCH).astype(int).T
            raster[r, c] = 1 + seen.astype(int)
            ax.imshow(raster, origin='lower', extent=box, cmap=ListedColormap(palette),
                      vmin=0, vmax=2, interpolation='nearest')
            ax.scatter(*stops[0], s=65, c='#cb4128', edgecolors='white', zorder=3)
            ax.scatter(*stops[1:].T, s=60, c='#2352bb', edgecolors='white', clip_on=False)
            ax.set_xticks([])
            ax.set_yticks([])
            for spine in ax.spines.values():
                spine.set_visible(False)
            ax.text(.5, 1.018, f'{seen.mean():.1%}', transform=ax.transAxes, ha='center', va='bottom',
                    color='#526379', fontsize=11)
            if i == 0:
                ax.set_title(f'{names[j]}   {totals[method]:.1%}', pad=25, color='#152e46', weight='bold')
            if j == 0:
                ax.text(-.06,.5, zone+'\n'+zones[i], ha='right', va='center', transform=ax.transAxes, color='#152e46')
    labels = [lang('占用或未知','Blocked'), lang('未覆盖','Unseen'), lang('二维可见','Visible'),
              lang('保留点位','Existing'), lang('新增点位','Added')]
    handles = [Line2D([], [], color=c, marker='s' if i < 3 else 'o', ms=10, ls='none', label=labels[i])
               for i, c in enumerate(palette+['#cb4128', '#2352bb'])]
    fig.legend(handles=handles, loc='lower center', ncol=5, frameon=False, bbox_to_anchor=(.53,.007))
    fig.savefig(OUT/'comparison.png', dpi=150)
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    yard = Yard()
    wp = yaml.safe_load(POINTS.read_text(encoding='utf-8'))['waypoints']
    anchors = {p['name'][0]: [p['x'], p['y']] for p in wp}
    data, totals, plans, counts, zones = {}, {}, {}, {}, {}
    for zone, box in ZONES.items():
        pts = grid(box, PITCH, PITCH/2)
        x, y = yard.pixels(pts).T
        pts = pts[yard.free[y, x]]
        candidates = grid(box, .5, 0)
        valid = yard.reachable[yard.nodes(candidates)] & np.any(candidates != anchors[zone], axis=1)
        stops = np.vstack([anchors[zone], candidates[valid]])
        zones[zone] = pts, stops, sight_ranges(yard, stops, pts)
    for radius in RADII:
        tables = {z: (stops, ranges <= radius) for z, (_, stops, ranges) in zones.items()}
        budgeted = limited(yard, tables, anchors['D'])
        for zone, (stops, seen) in tables.items():
            pts = zones[zone][0]
            for method in METHODS:
                idx = budgeted[zone] if method == 'budget' else select(stops, seen, method)
                mask = seen[idx].any(axis=0)
                plans.setdefault((radius, method), []).append(stops[idx])
                counts.setdefault((radius, method), []).append((mask.sum(), len(mask)))
                if radius == 4:
                    data[zone, method] = pts, mask, stops[idx]
    with (OUT/'metrics.tsv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f, delimiter='\t')
        writer.writerow(['radius_m','method','stops_incl_D','A_pct','B_pct','C_pct',
                         'visible_samples','all_samples','total_pct','grid_m_to_D','grid_m_incl_base'])
        for key, groups in plans.items():
            radius, method = key
            length, full, ordered = route(yard, groups, anchors['D'])
            if method == 'budget':
                assert full <= CONFIG['max_distance_m'] + 1e-8
            visible, samples = np.sum(counts[key], axis=0)
            row = [radius, method, len(ordered), *[round(100*a/b, 2) for a,b in counts[key]],
                   visible, samples, round(100*visible/samples, 2), round(length, 1), round(full, 1)]
            writer.writerow(row)
            print(*row)
            if radius == 4:
                totals[method] = visible/samples
                if method not in ('greedy', 'budget'):
                    continue
                poses = []
                for i, (x, y) in enumerate(ordered):
                    original = next((p for p in wp if [x,y] == [p['x'],p['y']]), None)
                    poses.append(original or dict(name=f'{list(ZONES)[i//4]}_scan_{i+1:02}',
                                 x=float(x), y=float(y), yaw=0., dwell=2., spin=True))
                filename = 'budget_sim.yaml' if method == 'budget' else 'pilot_sim.yaml'
                (OUT/filename).write_text(yaml.safe_dump(dict(frame_id='map', waypoints=poses),
                    allow_unicode=True, sort_keys=False), encoding='utf-8')
    draw(data, totals)


if __name__ == '__main__':
    main()
