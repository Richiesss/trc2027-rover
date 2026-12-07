"""実機で走る：障害物検出 + 安全停止（trc_perception）+ 経路計画（+ 自律ミッション、trc_navigation）。

  ros2 launch trc_bringup navigation.launch.py mission:=~/trc2027/missions/day1.yaml   # 緯度・経度のミッション
  ros2 launch trc_bringup navigation.launch.py waypoints:="10,0; 10,5"                 # map 座標のウェイポイント

先に sensors.launch.py（GNSS・取付位置）、LiDAR のドライバ、lidar_odometry.launch.py、
localization.launch.py、trc_drive の command.launch.py（駆動指令の選択）を起動しておく。
速度指令は /cmd_vel_nav → 安全停止 → /cmd_vel_auto に出る（AUTO のときに駆動指令の選択が /cmd_vel へ通す）。

trc_bringup は各機能の launch を組み合わせるだけ（中のノード・トピックは各機能の launch が持つ）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='',
                              description='ミッションファイル（緯度・経度のチェックポイント）。指定すると waypoints は使わない'),
        DeclareLaunchArgument('waypoints', default_value='',
                              description='map 座標のウェイポイント "x,y; x,y"（mission を使わないとき）'),
        DeclareLaunchArgument('max_speed', default_value='0.5', description='最高速度 [m/s]'),
        DeclareLaunchArgument('cloud_topic', default_value='/unilidar/cloud'),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('trc_perception'), 'launch', 'perception.launch.py']),
            launch_arguments={'safety': 'true', 'cloud_topic': LaunchConfiguration('cloud_topic')}.items(),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('trc_navigation'), 'launch', 'navigation.launch.py']),
            launch_arguments={'mission': LaunchConfiguration('mission'),
                              'waypoints': LaunchConfiguration('waypoints'),
                              'max_speed': LaunchConfiguration('max_speed')}.items(),
        ),
    ])
