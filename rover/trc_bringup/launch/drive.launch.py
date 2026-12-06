"""Jetson 側の駆動（base_driver_node）を起動する。

  ros2 launch trc_bringup drive.launch.py

/cmd_vel → 左右の車輪の目標（/wheel/command）→ マイコン（実機：マイコンとの通信ノード、シミュレーター：fake_sensors_node）
/wheel/state（各輪のエンコーダ）→ 車輪オドメトリ（/wheel/odometry）。寸法は trc_drive/config/drive.yaml。
ハード担当の設計資料の「MCU ブリッジ」の Jetson 側。/cmd_vel を出す駆動指令の選択は command.launch.py。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('freeze_at', default_value='-1.0',
                              description='試験用：この秒数のあと車輪の指令を送らなくなる（Jetson が固まったつもり）'),
        Node(
            package='trc_drive', executable='base_driver_node', name='base_driver',
            parameters=[PathJoinSubstitution([FindPackageShare('trc_drive'), 'config', 'drive.yaml']),
                        {'freeze_at': ParameterValue(LaunchConfiguration('freeze_at'), value_type=float)}],
        ),
    ])
