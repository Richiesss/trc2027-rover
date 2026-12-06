"""経路計画（+ 自律ミッション）を起動する。

  ros2 launch trc_navigation navigation.launch.py mission:=~/trc2027/missions/day1.yaml
  ros2 launch trc_navigation navigation.launch.py waypoints:="10,0; 10,5"

外とのやりとりは I/F 表（docs/interface.md）のトピックだけ:
  受け取る  /odometry/global・/odometry/local、/obstacles/*・/terrain/*、/aruco/detections、/gnss/quality、
            /estop/active、/cmd_vel（実際に出た指令）
  出す      /cmd_vel_nav（安全停止へ）、/planner/*、/mission/status
障害物検出・安全停止と一緒に起動するときは trc_bringup の navigation.launch.py を使う。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mission = LaunchConfiguration('mission')
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='',
                              description='ミッションファイル（緯度・経度のチェックポイント）。指定すると waypoints は使わない'),
        DeclareLaunchArgument('waypoints', default_value='',
                              description='map 座標のウェイポイント "x,y; x,y"（mission を使わないとき）'),
        DeclareLaunchArgument('max_speed', default_value='0.5', description='最高速度 [m/s]'),
        DeclareLaunchArgument('cmd_out', default_value='/cmd_vel_nav',
                              description='速度指令の出し先（ふつうは安全停止へ /cmd_vel_nav）'),
        Node(
            package='trc_navigation', executable='local_planner_node', name='local_planner',
            parameters=[{
                'waypoints': ParameterValue(PythonExpression(
                    ["'' if '", mission, "' else '", LaunchConfiguration('waypoints'), "'"]), value_type=str),
                'max_speed': ParameterValue(LaunchConfiguration('max_speed'), value_type=float),
            }],
            remappings=[('cmd_vel', LaunchConfiguration('cmd_out'))],
        ),
        Node(
            package='trc_navigation', executable='mission_node', name='mission',
            parameters=[{'mission_file': mission}],
            condition=IfCondition(PythonExpression(["'", mission, "' != ''"])),
        ),
    ])
