#!/usr/bin/env python3
"""启动 Gazebo 巡检场景 + B2 仿真模型。

  ros2 launch b2_gazebo sim.launch.py
  ros2 launch b2_gazebo sim.launch.py gui:=false           # 只跑 gzserver（VM 提速）
  ros2 launch b2_gazebo sim.launch.py x:=2.0 y:=-1.0       # 指定出生点

说明：
  - 启动时用 xacro 生成一次 URDF，同时喂给 robot_state_publisher 和
    spawn_entity.py（走 -file，避免 -topic 的 QoS/时序问题）；
  - gzserver 额外加载 gazebo_ros_init（/clock）和 gazebo_ros_factory（spawn 服务）。
"""

import os
import shutil
import subprocess
import tempfile

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('b2_gazebo')
    desc_share = get_package_share_directory('b2_description')

    # 模型选择：mesh（默认）/ simple（纯基本体）/ walk（视觉步态）/ physical（真实步态）
    model = os.environ.get('B2_MODEL', 'mesh').strip().lower()
    if model == 'simple':
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_gazebo_simple.urdf.xacro')
    elif model == 'walklio':
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_gazebo_walk_lio.urdf.xacro')
    elif model in ('walk', 'walkik'):
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_gazebo_walk.urdf.xacro')
    elif model == 'b2official':
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_official.urdf.xacro')
    elif model == 'b2kin':
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_kinematic.urdf.xacro')
    elif model == 'physical':
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_gazebo_physical.urdf.xacro')
    elif model == 'go2':
        xacro_file = os.path.join(pkg_share, 'urdf', 'go2_gazebo_physical.urdf.xacro')
    else:
        xacro_file = os.path.join(pkg_share, 'urdf', 'b2_gazebo.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'factory.world')
    rviz_config = os.path.join(pkg_share, 'rviz', 'sim.rviz')

    # 物理模式：dynamic（默认，planar_move 能推动模型）；
    #           static 在 Gazebo11 下推不动模型（按键无反应），只留作备用
    physics = os.environ.get('B2_PHYSICS', 'dynamic').strip().lower()
    if physics not in ('static', 'dynamic'):
        raise RuntimeError('B2_PHYSICS 只能是 static 或 dynamic，当前为 %r' % physics)

    # 只生成一次，RSP 和 spawn 共用同一份
    xacro_bin = shutil.which('xacro')
    if xacro_bin is None:
        raise RuntimeError(
            '找不到 xacro 可执行文件。请先安装：\n'
            '  sudo apt install -y ros-humble-xacro')
    try:
        cmd = [xacro_bin, xacro_file]
        if model not in ('go2', 'b2official', 'b2kin'):
            cmd.append('physics:=%s' % physics)
        robot_xml = subprocess.check_output(
            cmd, text=True, stderr=subprocess.STDOUT)
    except subprocess.CalledProcessError as exc:
        raise RuntimeError('xacro 生成 URDF 失败：\n%s' % exc.output) from exc
    urdf_path = os.path.join(tempfile.gettempdir(), 'b2_gazebo_sim.urdf')
    with open(urdf_path, 'w', encoding='utf-8') as f:
        f.write(robot_xml)

    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    # 保险杠开关走环境变量：B2_BUMPER=off 只关掉"拦截"，节点照样转发指令，
    # 避免出现"节点没起来 -> /cmd_vel_safe 没人发 -> 狗完全不能动"的死路。
    bumper_on = os.environ.get('B2_BUMPER', 'on').strip().lower() != 'off'

    declare_args = [
        DeclareLaunchArgument(
            'world', default_value=world_file,
            description='Gazebo world 文件'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='是否启动 gzclient 图形界面（VM 里可设 false 提速）'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否启动 RViz2'),
        DeclareLaunchArgument('x', default_value='0.0', description='出生点 x'),
        DeclareLaunchArgument('y', default_value='0.0', description='出生点 y'),
        DeclareLaunchArgument(
            'z', default_value='0.52', description='出生高度（0.52 = 脚底离地约 2cm，避免与地面接触）'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='出生朝向 rad'),
    ]

    # 虚拟保险杠：/cmd_vel -> /cmd_vel_safe，底盘订阅的是后者
    bumper_guard = Node(
        package='b2_gazebo',
        executable='bumper_guard.py',
        name='bumper_guard',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'front_margin': 0.12 if bumper_on else -1.0,
            'back_margin': 0.12 if bumper_on else -1.0,
            'side_margin': 0.10 if bumper_on else -1.0,
        }],
    )

    set_model_path = AppendEnvironmentVariable(
        'GAZEBO_MODEL_PATH', desc_share)

    # 自定义插件（libb2_planar_stabilizer.so）装在 <prefix>/lib，
    # 不把这里加进 GAZEBO_PLUGIN_PATH，Gazebo 就找不到它，模型会加载失败
    set_plugin_path = AppendEnvironmentVariable(
        'GAZEBO_PLUGIN_PATH',
        os.path.join(get_package_prefix('b2_gazebo'), 'lib'))

    # 注意：这里必须用 gzserver，不能用 gazebo
    # /usr/bin/gazebo 是个脚本，会同时拉起 gzserver + gzclient，
    # 再叠加下面那个 gzclient 就会出现两个一模一样的窗口。
    gzserver = ExecuteProcess(
        cmd=[
            'gzserver',
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so',
            LaunchConfiguration('world'),
        ],
        output='screen',
    )

    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        condition=IfCondition(gui),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_xml,
            'use_sim_time': True,
            'publish_frequency': 30.0,
        }],
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_b2',
        output='screen',
        arguments=[
            '-file', urdf_path,
            '-entity', 'b2',
            '-x', x, '-y', y, '-z', z, '-Y', yaw,
            '-timeout', '120.0',
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
        # RViz 也用仿真时间，否则 TF 查询用的是墙钟时间，模型可能"冻住"不动
        parameters=[{'use_sim_time': True}],
        # 用 screen，RViz 的 "Could not load mesh" 之类报错才能直接看见
        output='screen',
    )

    # 步态版模型需要额外拉起 ros2_control 控制器和步态节点。
    # 放在 sim.launch 里统一处理，这样 sim_nav / inspection 也能用 B2_MODEL=walk 直接带步态。
    # physical 模型：关节 PD 在 Gazebo 插件里跑（500 Hz），不需要 ros2_control 控制器；
    #                  trot_ik 只负责以 100 Hz 发目标角度。
    gait_nodes = []
    if model == 'b2kin':
        gait_nodes = [
            TimerAction(period=5.0, actions=[Node(
                package='b2_gazebo',
                executable='trot_ik.py',
                name='trot_ik',
                output='screen',
                parameters=[{'use_sim_time': True,
                             'leg_len': 0.35,
                             'baked_stance': False,
                             'stand_z': -0.435,
                             'idle_z': -0.435,
                             'gait_pattern': 'crawl',
                             'anchor_measured': False,
                             'freq': 0.5,
                             'duty': 0.75,
                             'step_lift': 0.25,
                             'max_step': 0.26,
                             'prep_time': 0.6,
                             'cmd_topic': '/cmd_vel',
                             'height_kp': 0.0,
                             'force_mode': False}])]),
        ]
    elif model == 'b2official':
        gait_nodes = [
            TimerAction(period=6.0, actions=[Node(
                package='b2_gazebo',
                executable='trot_ik.py',
                name='trot_ik',
                output='screen',
                parameters=[{'use_sim_time': True,
                             'leg_len': 0.35,
                             'baked_stance': False,
                             'stand_z': -0.435,
                             'freq': 0.8,
                             'duty': 0.8,
                             'step_lift': 0.10,
                             'idle_z': -0.435,
                             'prep_time': 1.0,
                             'roll_trim': 1.0,
                             'height_target': 0.525,
                             'height_kp': 3.0,
                             'height_max': 0.06,
                             'force_mode': False}])]),
        ]
    elif model == 'go2':
        gait_nodes = [
            TimerAction(period=6.0, actions=[Node(
                package='b2_gazebo',
                executable='trot_ik.py',
                name='trot_ik',
                output='screen',
                parameters=[{'use_sim_time': True,
                             'leg_len': 0.213,
                             'stand_z': -0.265,
                             'idle_z': -0.24,
                             'baked_stance': False,
                             'freq': 0.8,
                             'duty': 0.8,
                             'step_lift': 0.06,
                             'force_mode': False}])]),
        ]
    elif model == 'physical':
        gait_nodes = [
            TimerAction(period=6.0, actions=[Node(
                package='b2_gazebo',
                executable='trot_ik.py',
                name='trot_ik',
                output='screen',
                parameters=[{'use_sim_time': True, 'force_mode': False}])]),
        ]
    elif model in ('walkik', 'walklio'):
        t0 = 6.0
        gait_nodes = [
            TimerAction(period=t0, actions=[Node(
                package='controller_manager',
                executable='spawner',
                name='spawner_joint_state_broadcaster',
                arguments=['joint_state_broadcaster',
                           '--controller-manager', '/controller_manager'],
                output='screen')]),
            TimerAction(period=t0 + 1.0, actions=[Node(
                package='controller_manager',
                executable='spawner',
                name='spawner_forward_position_controller',
                arguments=['forward_position_controller',
                           '--controller-manager', '/controller_manager'],
                output='screen')]),
            TimerAction(period=t0 + 2.0, actions=[Node(
                package='b2_gazebo',
                executable='trot_ik.py',
                name='trot_ik',
                output='screen',
                parameters=[{'use_sim_time': True,
                             'leg_len': 0.35,
                             'baked_stance': False,
                             'stand_z': -0.50,
                             'idle_z': -0.50,
                             'gait_pattern': 'trot',
                             'anchor_measured': False,
                             'freq': 0.6,
                             'duty': 0.50,
                             'step_lift': 0.04,
                             'max_step': 0.20,
                             'stride_scale': 1.0,
                             'prep_time': 0.05,
                             'height_kp': 0.0,
                             'force_mode': False,
                             'out_topic': '/forward_position_controller/commands',
                             'direction': 1.0,
                             'world_anchor': True,
                             'fk_feedback': False,
                             'cmd_topic': '/cmd_vel'}])]),
        ]
    elif model == 'walk':
        t0 = 8.0
        gait_nodes = [
            TimerAction(period=t0, actions=[Node(
                package='controller_manager',
                executable='spawner',
                name='spawner_joint_state_broadcaster',
                arguments=['joint_state_broadcaster',
                           '--controller-manager', '/controller_manager'],
                output='screen')]),
            TimerAction(period=t0 + 1.0, actions=[Node(
                package='controller_manager',
                executable='spawner',
                name='spawner_forward_position_controller',
                arguments=['forward_position_controller',
                           '--controller-manager', '/controller_manager'],
                output='screen')]),
            TimerAction(period=t0 + 2.5, actions=[Node(
                package='b2_gazebo',
                executable='trot_gait.py',
                name='trot_gait',
                output='screen',
                parameters=[{'use_sim_time': True}])]),
        ]

    return LaunchDescription(
        declare_args
        + [
            LogInfo(msg='[b2_gazebo] 模型: %s (%s), 物理模式: %s'
                    % (model, xacro_file, physics)),
            set_model_path,
            set_plugin_path,
            gzserver,
            bumper_guard,
            TimerAction(period=3.0, actions=[gzclient]),
            robot_state_publisher,
            TimerAction(period=2.0, actions=[spawn_entity]),
            TimerAction(period=4.0, actions=[rviz]),
        ]
        + gait_nodes
    )
