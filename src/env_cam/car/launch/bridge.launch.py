"""【車上】樹莓派的框 (UDP) <-> ROS。融合另外開, 並給 detector:=false。

    ros2 launch env_cam_car bridge.launch.py
    ros2 launch env_cam_car bridge.launch.py odom_topic:=/multicam_loc/odom   # 只開方法六時

完整的實體車指令見 report_env_camera_setup_2026-12-02.md。
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def default_cameras_file():
    """src/env_cam/config/env_cameras_real.yaml (共用設定檔不在這個 package 裡)。

    --symlink-install 時這個 launch 檔是連回原始碼的 symlink, 所以從它的真實路徑往上找;
    找不到就回空字串 (= 任何相機名字都收)。
    """
    here = os.path.dirname(os.path.realpath(__file__))
    for c in (os.path.join(here, '..', '..', 'config', 'env_cameras_real.yaml'),
              '/s2r/src/env_cam/config/env_cameras_real.yaml'):
        if os.path.isfile(c):
            return os.path.abspath(c)
    return ''


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cameras_file', default_value=default_cameras_file(),
                              description='只收這個檔案裡的相機名字; 空字串 = 任何名字都收'),
        DeclareLaunchArgument('odom_topic', default_value='/fusion_loc/odom',
                              description='回送給樹莓派做 ROI 的位置'),
        DeclareLaunchArgument('odom_rate', default_value='20.0'),
        DeclareLaunchArgument('det_port', default_value='47800'),
        Node(package='env_cam_car', executable='env_cam_bridge', name='env_cam_bridge',
             output='screen',
             parameters=[{
                 'use_sim_time': ParameterValue(lc('use_sim_time'), value_type=bool),
                 'cameras_file': ParameterValue(lc('cameras_file'), value_type=str),
                 'odom_topic': lc('odom_topic'),
                 'odom_rate': ParameterValue(lc('odom_rate'), value_type=float),
                 'det_port': ParameterValue(lc('det_port'), value_type=int),
             }]),
    ])
