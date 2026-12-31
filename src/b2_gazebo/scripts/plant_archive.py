"""Optional local evidence folder for one fixed circuit."""
import json
from pathlib import Path
import tempfile


class PlantArchive:
    def __init__(self,root):
        from PIL import Image
        self.image = Image
        root = Path(root).expanduser()
        root.mkdir(parents=True,exist_ok=True)
        self.path = Path(tempfile.mkdtemp(prefix='patrol-',dir=root))
        self.saved = set()
        self.complete = False

    def frame(self,survey,rgb,head,stamp):
        phase = survey.phase
        key = None
        if survey.hits.get(phase)==3:
            key = phase
        elif phase=='B':
            for i,value in enumerate(survey.readings,1):
                name = 'M0'+str(i)
                if value and name not in self.saved:
                    key = name
                    break
        elif survey.tank>0 and head[1]>.61 and survey.current[:survey.floor_n].any():
            key = 'A-ground-'+str(survey.tank)
        elif survey.tank<0 and abs(head[1])<.15:
            key = 'C-ring-'+str(-survey.tank)
        if key and key not in self.saved:
            self.image.fromarray(rgb).save(self.path/(key+'.png'),compress_level=1)
            self.saved.add(key)
            with (self.path/'images.jsonl').open('a',encoding='utf-8') as f:
                print(json.dumps(dict(subject=key,stamp=stamp,head=head)),file=f)

    def status(self,data):
        if self.complete:
            return
        with (self.path/'patrol.jsonl').open('a',encoding='utf-8') as f:
            print(json.dumps({k:v for k,v in data.items() if k not in ('camera','lines')}),file=f)
        self.complete = data['phase']=='DONE'
