"""由官方 b2_description.urdf 生成我们 ROS2/Gazebo 用的模型（保留官方惯量/限位）。"""
import io
import re
import xml.etree.ElementTree as ET

SRC = 'urdf/b2_description.urdf'
DST = 'urdf/b2_official.urdf.xacro'

LEGS = ['FL', 'FR', 'RL', 'RR']
KEEP_LINKS = {'base_link', 'lidar_link'}
for p in LEGS:
    for s in ['hip', 'thigh', 'calf', 'foot']:
        KEEP_LINKS.add('%s_%s' % (p, s))

KEEP_JOINTS = set()
for p in LEGS:
    for j in ['hip', 'thigh', 'calf']:
        KEEP_JOINTS.add('%s_%s_joint' % (p, j))
    KEEP_JOINTS.add('%s_foot_joint' % p)
KEEP_JOINTS.add('joint_lidar')

JOINT_ORDER = []
for p in LEGS:
    for j in ['hip', 'thigh', 'calf']:
        JOINT_ORDER.append('%s_%s_joint' % (p, j))

tree = ET.parse(SRC)
root = tree.getroot()

VIS = {
    'base_link': '<box size="0.74 0.28 0.15"/>',
    'lidar_link': '<cylinder radius="0.04" length="0.05"/>',
    'foot': '<sphere radius="0.045"/>',
    'hip': '<cylinder radius="0.06" length="0.10"/>',
    'thigh': '<box size="0.07 0.07 0.35"/>',
    'calf': '<box size="0.05 0.05 0.35"/>',
}

def vis_geom(name):
    for k, v in VIS.items():
        if name == k or name.endswith(k):
            return v
    return '<box size="0.05 0.05 0.05"/>'

lines = ['<?xml version="1.0"?>',
         '<!-- 由官方 b2_description.urdf 生成：官方惯量/限位 + 我们的插件 -->',
         '<robot name="b2">']

for link in root.findall('link'):
    name = link.get('name')
    if name not in KEEP_LINKS:
        continue
    lines.append('  <link name="%s">' % name)
    inert = link.find('inertial')
    if inert is not None:
        o, m, i = inert.find('origin'), inert.find('mass'), inert.find('inertia')
        lines.append('    <inertial>')
        if o is not None:
            lines.append('      <origin xyz="%s" rpy="%s"/>' %
                         (o.get('xyz', '0 0 0'), o.get('rpy', '0 0 0')))
        lines.append('      <mass value="%s"/>' % m.get('value'))
        lines.append('      <inertia ixx="%s" ixy="%s" ixz="%s" iyy="%s" iyz="%s" izz="%s"/>' % (
            i.get('ixx'), i.get('ixy'), i.get('ixz'), i.get('iyy'), i.get('iyz'), i.get('izz')))
        lines.append('    </inertial>')
    lines.append('    <visual><geometry>%s</geometry></visual>' % vis_geom(name))
    col = link.find('collision')
    if col is not None and col.find('geometry') is not None:
        gs = ET.tostring(col.find('geometry'), encoding='unicode')
        gs = re.sub(r'\sxmlns:ns0="[^"]*"', '', gs).strip()
        lines.append('    <collision>%s</collision>' % gs)
    lines.append('  </link>')

for j in root.findall('joint'):
    name = j.get('name')
    if name not in KEEP_JOINTS:
        continue
    o, ax, lim = j.find('origin'), j.find('axis'), j.find('limit')
    lines.append('  <joint name="%s" type="%s">' % (name, j.get('type')))
    lines.append('    <parent link="%s"/>' % j.find('parent').get('link'))
    lines.append('    <child link="%s"/>' % j.find('child').get('link'))
    if o is not None:
        lines.append('    <origin xyz="%s" rpy="%s"/>' %
                     (o.get('xyz', '0 0 0'), o.get('rpy', '0 0 0')))
    if ax is not None:
        lines.append('    <axis xyz="%s"/>' % ax.get('xyz'))
    if lim is not None:
        lines.append('    <limit lower="%s" upper="%s" effort="%s" velocity="%s"/>' % (
            lim.get('lower'), lim.get('upper'),
            lim.get('effort', '200'), lim.get('velocity', '20')))
    lines.append('  </joint>')

for p in LEGS:
    lines.append('  <gazebo reference="%s_foot">' % p)
    lines.append('    <mu1>3.0</mu1><mu2>3.0</mu2>')
    lines.append('    <kp>1000000.0</kp><kd>100.0</kd><minDepth>0.001</minDepth>')
    lines.append('  </gazebo>')

lines += [
    '  <gazebo>',
    '    <plugin name="planar_stabilizer" filename="libb2_planar_stabilizer.so">',
    '      <target_height>0.52</target_height>',
    '      <height_gain>4.0</height_gain>',
    '      <yaw_damping>0.99</yaw_damping>',
    '      <linear_damping>6.0</linear_damping>',
    '      <level_gain>6.0</level_gain>',
    '      <level_damping>2.0</level_damping>',
    '      <settle_time>8.0</settle_time>',
    '      <hold_height>true</hold_height>',
    '      <odom_frame>odom</odom_frame>',
    '      <base_frame>base_link</base_frame>',
    '      <publish_rate>50.0</publish_rate>',
    '    </plugin>',
    '  </gazebo>',
    '  <gazebo>',
    '    <plugin name="joint_pd" filename="libb2_joint_pd.so">',
    '      <kp>200</kp><kp_hip>250</kp_hip><kp_thigh>200</kp_thigh><kp_calf>200</kp_calf>',
    '      <kd>12</kd><max_torque>320</max_torque><rate>100</rate>',
    '      <body_mass>74.6</body_mass><feedforward>true</feedforward>',
    '      <ff_sign>-1</ff_sign><ff_ratio>1.2</ff_ratio>',
    '      <force_mode>false</force_mode>',
    '      <joint_list>%s</joint_list>' % ' '.join(JOINT_ORDER),
    '    </plugin>',
    '  </gazebo>',
    '</robot>',
]

io.open(DST, 'w', encoding='utf-8', newline='\n').write('\n'.join(lines) + '\n')
print('generated', DST, len(lines), 'lines')
