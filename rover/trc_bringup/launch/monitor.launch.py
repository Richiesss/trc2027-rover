"""実機で遠隔から見るための一式：foxglove_bridge（3D）＋ monitor_web_node（状態・ログ・記録ファイル）。

  ros2 launch trc_bringup monitor.launch.py
  ros2 launch trc_bringup monitor.launch.py allow:=192.168.0.0/16     # 会場の Wi-Fi ルーターから直接見る
  ros2 launch trc_bringup monitor.launch.py foxglove_publish:=true     # Foxglove から目標を送る（試験のときだけ）

見るだけが既定：Foxglove からの送信（目標の送信・サービスの呼び出し・パラメータの書き換え）は切ってある。
foxglove_bridge は誰が送ってきたかを確かめないので、同じネットワークにいる人なら誰でもローバーを動かせてしまう。
ローバーへの指令（開始・停止・緊急停止）は LoRa の地上局から送る。

見かた（Mac）は docs/remote.md。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from trc_logging.monitor import DEFAULT_ALLOW

VIEW_ONLY = ['connectionGraph', 'assets']


def make_nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)   # noqa: E731
    capabilities = list(VIEW_ONLY)
    if arg('foxglove_publish').lower() == 'true':
        capabilities.append('clientPublish')
    allow = DEFAULT_ALLOW + [c.strip() for c in arg('allow').split(',') if c.strip()]
    return [
        Node(
            package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
            parameters=[{
                'port': int(arg('foxglove_port')),
                'address': '0.0.0.0',
                'capabilities': capabilities,
            }],
        ),
        Node(
            package='trc_logging', executable='monitor_web_node', name='monitor_web',
            parameters=[{'port': int(arg('monitor_port')), 'allow': ','.join(allow)}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('foxglove_publish', default_value='false',
                              description='true で Foxglove からトピックを送れるようにする（Publish pose で目標など）'),
        DeclareLaunchArgument('monitor_port', default_value='8780'),
        DeclareLaunchArgument('allow', default_value='',
                              description='遠隔モニタに接続を許す範囲を足す（CIDR のカンマ区切り）。'
                                          'localhost と Tailscale は常に許す'),
        OpaqueFunction(function=make_nodes),
    ])
