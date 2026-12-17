"""UGV Core・経路受信と追従器を起動。自律出力は明示開始まで無効。"""
# 具体的なNode構成・launch引数・起動順は ../pm_bringup/stack_launch.py に集約する。
# このファイルは共通実装を「記録なし」で呼び出す起動入口。
from pm_bringup.stack_launch import create_launch_description
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import os


def generate_launch_description():
    """既存の起動順と引数を共有し、記録プロセスを切り離す。"""
    description = create_launch_description(legacy_recording=False, drive_default=False)
    receiver_config = os.path.join(get_package_share_directory('pm_mission'),
                                   'config', 'receiver.yaml')
    # 受領・保存だけをCoreに追加する。旧一括launchとmotor/teleopの既定値は変えず、
    # 重複receiverを手動起動する場合はこの引数をfalseにできる。
    description.add_action(DeclareLaunchArgument(
        'use_mission_receiver', default_value='true', description='経路の受領・保存nodeを起動'))
    description.add_action(DeclareLaunchArgument(
        'mission_receiver_config', default_value=receiver_config,
        description='経路受信service・保存先のROS parameter YAML'))
    description.add_action(Node(
        package='pm_mission', executable='mission_receiver', name='mission_receiver',
        parameters=[LaunchConfiguration('mission_receiver_config')], output='screen',
        condition=IfCondition(LaunchConfiguration('use_mission_receiver'))))
    # 自律許可はGUI開始と車両状態の確認後だけ。起動・経路受領では走行を開始しない。
    description.add_action(DeclareLaunchArgument('use_execution_manager', default_value='true'))
    # Coreは共通設定を使用。pm_configのsymlink-installによりsrc側の編集が反映される。
    planner_config = os.path.join(get_package_share_directory('pm_config'), 'config', 'planner.yaml')
    # legacyはnavsatのworldがodom、それ以外はglobal EKFに合わせたmap。
    # FromLLのframeは/odometry/gpsで照合し、不一致ならPathを生成しない。
    legacy = ["'odom' if '", LaunchConfiguration('localization_mode'), "' == 'legacy' else 'map'"]
    fix = ["'/fix' if '", LaunchConfiguration('localization_mode'), "' == 'legacy' else '/fix/gated'"]
    pose = ["'/odometry/local' if '", LaunchConfiguration('localization_mode'), "' == 'legacy' else '/odometry/global'"]
    # map→odomの発行元がない構成と、任意のTFが必要な構成では従来の2プロセスを使う。
    description.add_action(DeclareLaunchArgument(
        'use_planner_tf', default_value='true',
        description='GNSS利用時に経路用のmap→odomを専用スレッドで受信する'))
    enabled = ["'", LaunchConfiguration('use_execution_manager'), "'.lower() in ('true','1')"]
    dedicated = ["'", LaunchConfiguration('use_planner_tf'), "'.lower() in ('true','1')",
                 " and '", LaunchConfiguration('use_gnss'), "' == 'true'",
                 " and '", LaunchConfiguration('localization_mode'), "' != 'legacy'"]
    separate = IfCondition(PythonExpression(enabled + [" and not ("] + dedicated + [")"]))
    options = {'managed_mission_enabled': True, 'planning_frame': PythonExpression(legacy),
               'navsat_world_frame': PythonExpression(legacy), 'gnss_topic': PythonExpression(fix),
               'pose_topic': PythonExpression(pose)}
    description.add_action(Node(package='pm_planner', executable='planner_pair',
        parameters=[planner_config, options], output='screen',
        condition=IfCondition(PythonExpression(enabled + [" and "] + dedicated))))
    description.add_action(Node(package='pm_planner', executable='execution_manager',
        parameters=[planner_config,{'pose_topic':PythonExpression(pose)}],output='screen',
        condition=separate))
    description.add_action(Node(package='pm_planner', executable='planner_preview',
        name='preview', namespace='pm/planner', parameters=[planner_config, options],
        output='screen', condition=separate))
    return description
