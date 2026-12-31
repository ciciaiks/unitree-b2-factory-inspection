"""Generate the ROS package's static AB test world with serviceable tank aisles."""
import xml.etree.ElementTree as ET
from zone_optics import SOURCE, OUT, wider_world, exporter
from gen_factory_v2 import Asset

# Order a,b,c,d,e,f,g. The inspection node receives no readings from this file.
GLYPHS = ["abcdef","bc","abdeg","abcdg","bcfg","acdfg","acdefg","abc","abcdefg","abcdfg"]


def instrument(w, x, text, name):
    a = Asset(w, name, x, 9.85)
    a.box(.01, 0, 1.83, .022, .505, .32, '081825')
    for i, char in enumerate(text):
        for seg,(dy,dz) in zip("abcdefg",[(0,1),(1,.5),(1,-.5),(0,-1),(-1,-.5),(-1,.5),(0,0)]):
            if seg in GLYPHS[int(char)]:
                a.box(.025, (i-1)*.145+dy*.047, 1.83+dz*.099, .006,
                      .090 if dy==0 else .021, .021 if dy==0 else .087,'30ff98')
                ET.SubElement(a.link[-1].find('material'),'emissive').text = '0.03 0.98 0.38 1'


def main():
    OUT.mkdir(exist_ok=True)
    tree = ET.parse(wider_world().with_suffix('.world'))
    w = tree.find('world')
    w.set('name','coverage_ab')
    w.find('gui/camera/pose').text = '-19 -7 19 0 0.72 1.570796'
    instrument(w,14.995,'236','meter_w')
    instrument(w,23.795,'418','meter_e')
    # A thin painted band on each base identifies the surface under inspection.
    for i in range(1,5):
        p = w.find(f"model[@name='acid_tank_{i}']/pose").text.split()
        a = Asset(w,'tank_band_'+str(i),float(p[0]),float(p[1]))
        a.cyl(0,0,.30,2.502,.052,'f2b832')
        a.cyl(0,0,1.96,2.36,.070,'19877f')
    path = SOURCE/'worlds/coverage_ab.world'
    ET.indent(tree)
    tree.write(path,encoding='utf-8',xml_declaration=True)
    exporter.main(['--world',str(path),'--out-dir',str(SOURCE/'maps'),
                   '--name',path.stem,'--resolution','0.05'])


if __name__ == '__main__':
    main()
