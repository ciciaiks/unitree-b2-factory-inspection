"""把官方 go2_description.urdf 转成我们 ROS2/Gazebo 用的 xacro。

做的事：
1. 网格视觉替换成基本几何体（不需要 meshes，纯为了能跑物理）
2. 去掉 rotor / 装饰用的 fixed link（保留 base + 4×(hip/thigh/calf/foot)）
3. 加上我们的两个插件：b2_planar_stabilizer（平面约束+odom）、b2_joint_pd（500Hz 关节 PD）
"""
import io
import re
import xml.etree.ElementTree as ET

SRC = 'urdf/go2_description.urdf'
DST = 'urdf/go2_gazebo_physical.urdf.xacro'

KEEP_LINKS = {'base'}
for p in ['FL', 'FR', 'RL', 'RR']:
    for s in ['hip', 'thigh', 'calf', 'foot']:
        KEEP_LINKS.add('%s_%s' % (p, s))

JOINTS = []
for p in ['FL', 'FR', 'RL', 'RR']:
    for j in ['hip', 'thigh', 'calf']:
        JOINTS.append('%s_%s_joint' % (p, j))

tree = ET.parse(SRC)
root = tree.getroot()

out_links = []
for link in root.findall('link'):
    name = link.get('name')
    if name not in KEEP_LINKS:
        continue
    out_links.append(link)

out_joints = []
for j in root.findall('joint'):
    name = j.get('name')
    if name in JOINTS or name.endswith('_foot_joint'):
        out_joints.append(j)

# 视觉几何改成基本体（按 link 类型给个大致尺寸）
VIS = {
    'base': '<box size="0.38 0.10 0.11"/>',
    'foot': '<sphere radius="0.022"/>',
    'hip': '<cylinder radius="0.045" length="0.08"/>',
    'thigh': '<box size="0.05 0.05 0.213"/>',
    'calf': '<box size="0.045 0.045 0.213"/>',
}

def vis_geom(name):
    for k, v in VIS.items():
        if name.endswith(k) or name == k:
            return v
    return '<box size="0.05 0.05 0.05"/>'

lines = []
lines.append('<?xml version="1.0"?>')
lines.append('<!-- 由 go2_description.urdf 自动生成：官方质量/惯量/碰撞 + 我们的插件 -->')
lines.append('<robot name="go2">')

for link in out_links:
    name = link.get('name')
    lines.append('  <link name="%s">' % name)
    inert = link.find('inertial')
    if inert is not None:
        o = inert.find('origin')
        m = inert.find('mass')
        i = inert.find('inertia')
        if o is not None:
            lines.append('    <inertial><origin xyz="%s" rpy="%s"/>' % (
                o.get('xyz', '0 0 0'), o.get('rpy', '0 0 0')))
            lines.append('      <mass value="%s"/>' % m.get('value'))
            lines.append('      <inertia ixx="%s" ixy="%s" ixz="%s" iyy="%s" iyz="%s" izz="%s"/>' % (
                i.get('ixx'), i.get('ixy'), i.get('ixz'), i.get('iyy'), i.get('iyz'), i.get('izz')))
            lines.append('    </inertial>')
    lines.append('    <visual><geometry>%s</geometry></visual>' % vis_geom(name))
    col = link.find('collision')
    if col is not None:
        cg = col.find('geometry')
        gs = ET.tostring(cg, encoding='unicode') if cg is not None else ''
        gs = re.sub(r'\sxmlns:ns0="[^"]*"', '', gs).strip()
        lines.append('    <collision>%s</collision>' % gs)
    lines.append('  </link>')

for j in out_joints:
    name = j.get('name')
    jtype = j.get('type')
    o = j.find('origin')
    ax = j.find('axis')
    par = j.find('parent').get('link')
    ch = j.find('child').get('link')
    lim = j.find('limit')
    lines.append('  <joint name="%s" type="%s">' % (name, jtype))
    lines.append('    <parent link="%s"/>' % par)
    lines.append('    <child link="%s"/>' % ch)
    if o is not None:
        lines.append('    <origin xyz="%s" rpy="%s"/>' % (
            o.get('xyz', '0 0 0'), o.get('rpy', '0 0 0')))
    if ax is not None:
        lines.append('    <axis xyz="%s"/>' % ax.get('xyz'))
    if lim is not None:
        lines.append('    <limit lower="%s" upper="%s" effort="%s" velocity="%s"/>' % (
            lim.get('lower'), lim.get('upper'),
            lim.get('effort', '23.7'), lim.get('velocity', '15.7')))
    lines.append('  </joint>')

# 足端高摩擦 + 关节阻尼
for p in ['FL', 'FR', 'RL', 'RR']:
    lines.append('  <gazebo reference="%s_foot">' % p)
    lines.append('    <mu1>3.0</mu1><mu2>3.0</mu2>')
    lines.append('    <kp>1000000.0</kp><kd>100.0</kd><minDepth>0.001</minDepth>')
    lines.append('  </gazebo>')

# 插件
lines.append('  <gazebo>')
lines.append('    <plugin name="planar_stabilizer" filename="libb2_planar_stabilizer.so">')
lines.append('      <target_height>0.30</target_height>')
lines.append('      <height_gain>4.0</height_gain>')
lines.append('      <yaw_damping>0.99</yaw_damping>')
lines.append('      <linear_damping>3.0</linear_damping>')
lines.append('      <level_gain>6.0</level_gain>')
lines.append('      <level_damping>2.0</level_damping>')
lines.append('      <settle_time>8.0</settle_time>')
lines.append('      <hold_height>true</hold_height>')
lines.append('      <odom_frame>odom</odom_frame>')
lines.append('      <base_frame>base</base_frame>')
lines.append('      <publish_rate>50.0</publish_rate>')
lines.append('    </plugin>')
lines.append('  </gazebo>')
lines.append('  <gazebo>')
lines.append('    <plugin name="joint_pd" filename="libb2_joint_pd.so">')
lines.append('      <kp>120</kp><kp_hip>80</kp_hip><kp_thigh>120</kp_thigh><kp_calf>120</kp_calf>')
lines.append('      <kd>3</kd><max_torque>40</max_torque><rate>100</rate>')
lines.append('      <body_mass>15</body_mass><feedforward>true</feedforward>')
lines.append('      <ff_sign>-1</ff_sign><ff_ratio>1.2</ff_ratio>')
lines.append('      <force_mode>false</force_mode>')
lines.append('      <joint_list>%s</joint_list>' % ' '.join(JOINTS))
lines.append('    </plugin>')
lines.append('  </gazebo>')
lines.append('</robot>')

io.open(DST, 'w', encoding='utf-8', newline='\n').write('\n'.join(lines) + '\n')
print('generated', DST, len(lines), 'lines')
