"""Bundle the paired Gazebo studies as a portable, self-contained report."""
import base64
import json
from pathlib import Path

import numpy as np
from study import STUDY, MAP, CASES, gaps


def photo(path):
    mime = 'jpeg' if path.suffix=='.jpg' else 'png'
    return f'data:image/{mime};base64,' + base64.b64encode(path.read_bytes()).decode()


def bundle(folder,reference):
    data = json.loads((folder/'summary.json').read_text(encoding='utf8'))
    data['reference'] = reference
    data['gallery'] = []
    for v in data['observations']:
        p = folder/v['archive']
        for row in (p/'images.jsonl').read_text(encoding='utf8').splitlines():
            frame = json.loads(row)
            file = p/(frame['subject']+'.png')
            if file.is_file():
                data['gallery'].append([v['seq'],frame['subject'],
                      round(frame['stamp']-data['epoch'],3),photo(file)])
    m = np.loadtxt(folder/'motion.tsv',skiprows=1)
    m[:,0] -= data['epoch']
    data['track'] = m[::4,:4].round(3).tolist()
    cart,box = gaps(m)
    for r in data['encounters']:
        static = r['kind']=='box'
        elapsed = m[:,0]-r['start_s']
        mask = (elapsed>=-3)&(m[:,0]<=r['release_s']+(23 if static else 11))
        r['curve'] = np.column_stack([elapsed,m[:,8],m[:,10],box if static else cart])[mask].round(4).tolist()
        side = 'west' if static else 'east'
        frames = [(p,float(p.stem.split('-')[-1])-data['epoch']) for p in folder.glob(side+'-*.jpg')]
        if frames:
            target = r['start_s']+(6 if static else max(.5, r['waiting_s']-2.1))
            p,ts = min(frames,key=lambda v:abs(v[1]-target))
            if abs(ts-target)<5:
                r['frame'] = [photo(p),round(ts,2)]
    return data


def build():
    windows = json.loads((STUDY/'windows/summary.json').read_text(encoding='utf8'))
    grid = json.loads((MAP/'transfers.json').read_text())
    data = dict(grid='data:image/png;base64,'+grid['png'],
                **{key:bundle(STUDY/key,windows[key]) for key in CASES})
    template = Path(__file__).with_name('study_report.html').read_text(encoding='utf8')
    html = template.replace('__EXPERIMENT__', json.dumps(data,ensure_ascii=False,
                         separators=(',',':'),allow_nan=False).replace('<',r'\u003c'))
    (STUDY/'report.html').write_text(html, encoding='utf8',newline='\n')


if __name__=='__main__':
    build()
