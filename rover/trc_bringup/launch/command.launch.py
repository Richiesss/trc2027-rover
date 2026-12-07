"""駆動指令の選択まわり（走行モード管理 + 駆動指令の選択 + 手動操作）を起動する。

  ros2 launch trc_bringup command.launch.py                      # 実機：STOP で始め、ゲームパッドで切り替える
  ros2 launch trc_bringup command.launch.py initial_mode:=auto joy:=false   # シミュレーター

  ゲームパッド /joy ─▶ teleop_twist_joy ─▶ /cmd_vel_teleop ─┐
               └────▶ drive_mode ─▶ /drive/mode ──────────┼▶ cmd_selector ─▶ /cmd_vel（→ base_driver）
  安全停止 ─▶ /cmd_vel_auto ─────────────────────────────────┘

モードは別のターミナルからも切り替えられる:
  ros2 topic pub --once /drive/mode_request std_msgs/msg/String "{data: auto}"
ボタン・軸の番号は trc_drive/config/teleop.yaml。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    teleop_config = PathJoinSubstitution([FindPackageShare('trc_drive'), 'config', 'teleop.yaml'])
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('initial_mode', default_value='stop',
                              description='起動したときの走行モード: stop / auto / teleop'),
        DeclareLaunchArgument('joy', default_value='true',
                              description='true でゲームパッド（joy_node・teleop_twist_joy）を起動する'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='trc_drive', executable='drive_mode_node', name='drive_mode',
            parameters=[teleop_config, {'initial_mode': LaunchConfiguration('initial_mode'),
                                        'use_sim_time': use_sim_time}],
        ),
        Node(
            package='trc_drive', executable='cmd_selector_node', name='cmd_selector',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='joy', executable='joy_node', name='joy_node',
            parameters=[teleop_config],
            condition=IfCondition(LaunchConfiguration('joy')),
        ),
        Node(
            package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
            parameters=[teleop_config],
            remappings=[('cmd_vel', '/cmd_vel_teleop')],
            condition=IfCondition(LaunchConfiguration('joy')),
        ),
    ])
