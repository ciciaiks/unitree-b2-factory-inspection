"""Build an obstacle trial on top of the unchanged FAST-LIO survey world."""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def obstacle(name, pose, geometry, motion=''):
    static = 'false' if motion else 'true'
    return ET.fromstring(f"""
    <model name="{name}">
      <pose>{pose}</pose><static>{static}</static>
      <link name="body">
        <gravity>false</gravity><kinematic>true</kinematic>
        <collision name="body"><geometry>{geometry}</geometry></collision>
        <visual name="paint"><geometry>{geometry}</geometry>
          <material><diffuse>0.98 0.31 0.08 1</diffuse></material></visual>
      </link>{motion}
    </model>""")


if __name__ == '__main__':
    tree = ET.parse(ROOT/'src/b2_gazebo/worlds/coverage_plant.world')
    world = tree.find('world')
    world.find('physics/real_time_update_rate').text = '1500'
    world.append(obstacle('new_crate', '-11 0 0.7 0 0 0', '<box><size>0.7 0.7 1.4</size></box>'))
    world.append(obstacle('crossing_cart', '11.5 -2.1 0.8 0 0 1.57079632679',
                          '<cylinder><radius>0.32</radius><length>1.6</length></cylinder>',
                          """<plugin name="shuttle" filename="libb2_shuttle.so">
                          <length>4.2</length><speed>0.65</speed>
                          <wait>6</wait><reverse>1</reverse></plugin>"""))
    world.append(ET.fromstring("""<plugin name="audit" filename="libgazebo_ros_state.so">
        <ros><namespace>/gazebo</namespace></ros><update_rate>10</update_rate></plugin>"""))
    tree.write(sys.argv[1], encoding='utf-8', xml_declaration=True)
