"""導航 + 全部定位 + 記錄 + bag, 一個指令開完。實體車用 scripts/nav_record_real.sh 開 (場地參數都在那裡)。

    ros2 launch nav_mpc_pkg nav_record.launch.py run:=nav_real_01 use_sim_time:=false ...

為什麼不直接用 nav_mpc.launch.py: 它 include 的 sensor_mpc.launch.py 只開融合 (fus_), 把 lid_ / imu_ / whl_ /
mc_ 跟 collect_data_node 寫死成關掉, 命令列蓋不掉。這裡改成:

  * bringup_pkg/collect_all.launch.py: 全部定位 + collect_data_node。融合發 map -> base_link、/fusion_loc/odom,
    導航要的都在。**teleop 一律關**: cmd_vel_bridge 沒有指令時也一直發 /joint_command (0), 會跟 MPC 搶輪子。
  * nav_mpc.launch.py localization:=false: Nav2 規劃 + path_tracker + MPC + nav_mpc_manager
  * env_cam_car/bridge.launch.py (bridge:=true): 樹莓派的框 -> /env_cam_i/car_bbox
  * ros2 bag record (bag:=true): 原始感測器 + 各定位輸出 + 導航 (不含影像)

全部寫到 <out_dir>/<run>/ (資料夾已經有東西就自動加 _<台灣時間>, 不覆寫):

  <run>.csv          collect_data_node: 50 Hz, lid_ imu_ whl_ fus_ mc_ (x/y/yaw/_stamp/_age/_sigma) + 輪速指令/回授
  <run>_imu.csv      IMU 全速率 + 當下的輪速指令 / 輪速 / 扭矩
  <run>_bbox.csv     8 台相機的每一個框
  <run>_track.csv    sensor_mpc_node 逐週期 (位姿、cte、pose_age、停車原因、輪速指令)
  <run>_events.csv   nav_mpc_manager 事件 (goal / path / obstacle / arrived ...); nav_fail_*.npz 也在這裡
  bag/               ros2 bag
  launch_args.txt    這一輪所有的 launch 參數

collect_all / sensor_mpc / nav_mpc 的其他參數 (map_path、imu_topic、geofence_*、detector、cameras_file ...)
直接加在這行就會傳下去 (命令列的 launch 參數對 include 進來的檔案都有效)。
"""
import datetime
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

TW = datetime.timezone(datetime.timedelta(hours=8))

# 原始感測器 (實體 /imu/data /wheel_feedback、模擬 /imu /joint_states /odom /clock) + 各定位線 + 導航 / MPC。
# 環境相機只錄框 (/env_cam_i/car_bbox), 不錄影像 (/env_cam_i/rgb)。
DEFAULT_BAG_REGEX = (
    '^/(scan|imu|imu/data|joint_states|wheel_feedback|joint_command|joint_command_isaac|odom|clock'
    '|env_cam_[0-7]/car_bbox|tf|tf_static'
    '|(camera|lidar|imu|wheel|fusion|multicam)_loc/.*'
    '|nav_mpc/.*|sensor_mpc/.*|goal_pose|initialpose)$')


def _include(pkg, name, args):
    # scoped: 這個 include 自己宣告的預設值不外流到另一個 include (命令列給的參數照樣看得到)
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(pkg), 'launch', name)),
        launch_arguments=args.items())])


def _setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    on = lambda n: lc(n).lower() in ('true', '1')  # noqa: E731
    stamp = datetime.datetime.now(TW).strftime('%Y%m%d_%H%M%S')

    run = lc('run') or f'nav_{stamp}'
    out = os.path.abspath(os.path.join(lc('out_dir'), run))
    if os.path.isdir(out) and os.listdir(out):
        out = f'{out}_{stamp}'
    os.makedirs(out, exist_ok=True)
    name = os.path.basename(out)

    with open(os.path.join(out, 'launch_args.txt'), 'w', encoding='utf-8') as f:
        f.write(f'# nav_record.launch.py {datetime.datetime.now(TW).isoformat()}\n')
        for k, v in sorted(context.launch_configurations.items()):
            f.write(f'{k}:={v}\n')

    actions = [LogInfo(msg=f'[nav_record] 這一輪的資料: {out}')]

    actions.append(_include('bringup_pkg', 'collect_all.launch.py', {
        'teleop': 'false',
        'collector': 'true',
        'tf_source': 'fusion',
        'fusion': 'true',
        'output_dir': out,
        'csv_filename': f'{name}.csv',
    }))

    actions.append(_include('nav_mpc_pkg', 'nav_mpc.launch.py', {
        'localization': 'false',
        'output_csv': os.path.join(out, f'{name}_track.csv'),
        'events_csv': os.path.join(out, f'{name}_events.csv'),
    }))

    if on('bridge'):
        try:
            actions.append(_include('env_cam_car', 'bridge.launch.py', {}))
        except PackageNotFoundError:
            actions.append(LogInfo(msg='[nav_record] !! 找不到 env_cam_car (沒 build?), 不開 bridge -> 沒有環境相機的框'))

    if on('bag'):
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.join(out, 'bag'), '-e', lc('bag_regex')],
            name='bag_record', output='log', sigterm_timeout='10'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run', default_value='',
                              description='這一輪的名字 (資料夾與檔名); 空 = nav_<台灣時間>'),
        DeclareLaunchArgument('out_dir', default_value='/workspaces/car_run_data/nav',
                              description='real/scripts/sim2real2sim.sh 把 car_run_data 掛在 /workspaces/car_run_data'),
        DeclareLaunchArgument('bridge', default_value='false',
                              description='開 env_cam_car 的 bridge (實體環境相機)'),
        DeclareLaunchArgument('bag', default_value='true'),
        DeclareLaunchArgument('bag_regex', default_value=DEFAULT_BAG_REGEX),
        OpaqueFunction(function=_setup),
    ])
