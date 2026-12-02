"""사장용 PC 전체 실행 (두산 드라이버는 먼저 따로 실행)

  ros2 launch store_robot store_robot.launch.py [require_kiosk:=true] [camera:=false] [ui:=false]
"""
import json
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('store_robot')
    cfg = lambda name: os.path.join(share, 'config', name)
    with open(cfg('store.yaml'), encoding='utf-8') as f:
        products = json.dumps(yaml.safe_load(f)['products'], ensure_ascii=False)
    with open(cfg('camera.yaml'), encoding='utf-8') as f:
        cam = yaml.safe_load(f)
    x, y, z = cam['xyz_m']
    qx, qy, qz, qw = cam['quat_xyzw']
    arg = LaunchConfiguration

    return LaunchDescription([
        DeclareLaunchArgument('require_kiosk', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('ui', default_value='true'),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/store.db')),
        DeclareLaunchArgument('refs_file', default_value=os.path.expanduser('~/.ros/store_marker_refs.yaml')),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_extrinsic',
             arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--qx', str(qx), '--qy', str(qy),
                        '--qz', str(qz), '--qw', str(qw), '--frame-id', cam['parent'], '--child-frame-id', cam['child']]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('realsense2_camera'),
                                                       'launch', 'rs_launch.py')),
            launch_arguments={'publish_tf': 'true', 'align_depth.enable': 'true'}.items(),
            condition=IfCondition(arg('camera'))),
        Node(package='store_robot', executable='store_server',
             parameters=[{'products': products, 'db_path': arg('db_path')}]),
        Node(package='store_robot', executable='wrist_vision'),
        Node(package='store_robot', executable='robot_link', parameters=[{'poses_file': cfg('poses.yaml')}]),
        Node(package='store_robot', executable='task_planner',
             parameters=[{'refs_file': arg('refs_file'), 'poses_file': cfg('poses.yaml')}]),
        Node(package='store_robot', executable='safety', parameters=[{'require_kiosk': arg('require_kiosk')}]),
        Node(package='store_robot', executable='owner_ui', condition=IfCondition(arg('ui'))),
    ])
