"""Extend the AB fixture without changing the original scenes or maps."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]/'src/b2_gazebo'
sys.path[:0] = [str(ROOT/'tools'),str(ROOT/'scripts')]
from gen_factory_v2 import Asset
import gen_map_from_world as grid
from plant_geometry import DOCK, C_BANK, D_BANK


def charger(world):
    a = Asset(world,'b2_charge_station',*DOCK[:2])
    a.box(0,0,.019,1.82,2.04,.012,'234353')
    for x in (-.83,.83):
        a.box(x,0,.031,.065,1.92,.014,'55f2c0')
        a.box(x,-1.03,.30,.12,.20,.60,'f8aa32',True)
    for y in (-.92,.92):
        a.box(0,y,.033,1.7,.05,.016,'55f2c0')
    a.box(0,-1.33,.10,1.46,.53,.20,'203544',True)
    a.box(0,-1.33,.84,1.12,.39,1.55,'e7f0f2',True)
    a.box(0,-1.33,1.64,1.23,.49,.14,'177c75',True)
    a.box(0,-1.125,1.30,.90,.04,.42,'183338')
    for i in range(5):
        a.box(-.32+i*.16,-1.096,1.30,.115,.026,.21,'23ecc3')
    for x in (-.19,.19):
        a.box(x,-1.105,.36,.21,.10,.16,'ffb323')
    a.box(0,-1.10,.82,.50,.05,.08,'178a81')
    a.box(0,-1.10,.82,.08,.05,.50,'178a81')
    for y in (-.25,.22):
        a.box(0,y,.036,.41,.09,.018,'ffb333',yaw=.64)
    a.box(0,0,.037,.48,.09,.018,'ffb333',yaw=-.60)


def main():
    tree = ET.parse(ROOT/'worlds/coverage_ab.world')
    world = tree.find('world')
    world.set('name','coverage_plant')
    world.find('gui/camera/pose').text = '-1 1 5.4 0 .62 -2.18'
    # V2 placed these south-side cylinders under the static fence link.
    for item in world.find("model[@name='substation_fence']/link"):
        pose = item.find('pose')
        vals = pose.text.split()
        x,y = map(float,vals[:2])
        if (x in C_BANK and y==-19) or (x in D_BANK and y==-18.6):
            vals[1] = '-20.35' if y==-19 else '-19.6'
            pose.text = ' '.join(vals)
    for i in range(3):
        pose = world.find(f"model[@name='stores_{i}']/pose")
        pose.text = f'{-23.8+i*1.58:.2f} -6.12 0 0 0 0'
        # In V2 the red valve disc intersects the riser. Seat the rear face
        # against the north tangent, facing the camera along the pump aisle.
        pump = world.find(f"model[@name='water_pump_{i+1}']/link")
        disc = next(pose for pose in pump.findall('visual/pose')
                    if pose.text.startswith('0.55 0 1.77 '))
        disc.text = '0.55 0.204 1.77 1.5708 0 0'
    charger(world)
    ET.indent(tree)
    path = ROOT/'worlds/coverage_plant.world'
    tree.write(path,encoding='utf-8',xml_declaration=True)
    grid.main(['--world',str(path),'--out-dir',str(ROOT/'maps'),'--name',path.stem,'--resolution','.05'])


if __name__ == '__main__':
    main()
