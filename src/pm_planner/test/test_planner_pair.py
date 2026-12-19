"""専用TFの購読と地図時刻での補間を、走行開始なしで確認する。"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

from pm_planner.planner_pair import ExecutionManager, PlannerTransforms, PreviewNode


def test_shared_map_odom_history():
    rclpy.init(args=[])
    nodes = []
    try:
        receiver = PlannerTransforms()
        nodes.append(receiver)
        preview = PreviewNode(shared_buffer=receiver.buffer)
        nodes.append(preview)
        manager = ExecutionManager(shared_buffer=receiver.buffer)
        nodes.append(manager)
        assert manager.tf_buffer is preview.buffer is receiver.buffer
        manager.share_pose_with(preview)
        assert preview.pose_subscription is not None
        assert manager._preview_pose is None
        topics = [sub.topic_name for node in nodes for sub in node.subscriptions]
        assert topics.count('/pm/planner/map_odom_tf') == 1
        assert not any(name.endswith(('/tf', '/tf_static')) for name in topics)
        # 受信時刻の最新値で代用すると中央の時刻での位置がずれる。
        for second in (10, 12):
            t = TransformStamped()
            t.header.stamp.sec = second
            t.header.frame_id = 'map'
            t.child_frame_id = 'odom'
            t.transform.rotation.w = 1.
            t.transform.translation.x = float(second)
            receiver.receive(TFMessage(transforms=[t]))
        point = manager.tf_buffer.lookup_transform('map', 'odom', Time(seconds=11))
        assert point.transform.translation.x == 11.
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()


def test_map_handoff():
    """計算中に届いた地図のうち最後の1件を、次の制御開始前に取り込む。"""
    rclpy.init(args=[])
    receiver = PlannerTransforms()
    manager = ExecutionManager(shared_buffer=receiver.buffer, assessment_node=receiver)
    try:
        events = []
        def install(message):
            events.append(message)
            manager.terrain = message
        manager.on_assessment = install
        manager.tick = lambda: events.append('制御')
        manager._receive_map(object())
        latest = object()
        manager._receive_map(latest)
        received = manager._pending_maps[0][0]
        assert manager.terrain is None
        manager._control_cycle()
        manager._receive_map(latest)
        manager._control_cycle()
        assert events == [latest, '制御', latest, '制御']
        assert manager.terrain_received == received
    finally:
        manager.destroy_node()
        receiver.destroy_node()
        rclpy.shutdown()


def test_shared_pose_dispatch():
    """同じ自己位置を実行管理、プレビューの順に渡す。"""
    from nav_msgs.msg import Odometry

    rclpy.init(args=['--ros-args', '-p', 'pose_topic:=/odometry/global'])
    nodes = []
    try:
        receiver = PlannerTransforms()
        nodes.append(receiver)
        preview = PreviewNode(shared_buffer=receiver.buffer)
        nodes.append(preview)
        manager = ExecutionManager(shared_buffer=receiver.buffer)
        nodes.append(manager)
        calls = []
        manager.on_pose = lambda msg: calls.append(('実行管理', msg))
        preview.on_pose = lambda msg: calls.append(('プレビュー', msg))
        manager.share_pose_with(preview)
        assert preview.pose_subscription is None
        message = Odometry()
        manager._dispatch_pose(message)
        assert calls == [('実行管理', message), ('プレビュー', message)]

    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()
