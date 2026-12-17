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
