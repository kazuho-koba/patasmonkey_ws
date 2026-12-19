"""Coreの経路プレビューと実行管理で、地図時刻の変換を共有する。"""
import signal
import threading

import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from .execution_manager import ExecutionManager
from .preview_node import PreviewNode


class PlannerTransforms(Node):
    """経路と自己位置がmap、地図がodomの構成専用。静的TFには依存しない。"""

    def __init__(self):
        super().__init__('map_odom_receiver', namespace='/pm/planner')
        self.buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.create_subscription(TFMessage, '/pm/planner/map_odom_tf', self.receive, 100)

    def receive(self, message):
        # 発行元の時刻を保持し、各地図の時刻で補間できるよう履歴を残す。
        for transform in message.transforms:
            if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                self.buffer.set_transform(transform, 'global_odometry_composer')


def main(args=None):
    """追従計算中もTFの登録を進め、制御と経路更新は同じスレッドで直列に扱う。"""
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    tf_executor = SingleThreadedExecutor()
    receiver = PlannerTransforms()
    tf_executor.add_node(receiver)
    thread = threading.Thread(target=tf_executor.spin, name='planner_tf')
    preview = manager = None
    try:
        preview = PreviewNode(shared_buffer=receiver.buffer)
        manager = ExecutionManager(shared_buffer=receiver.buffer, assessment_node=receiver)
        manager.share_pose_with(preview)
        thread.start()
        executor.add_node(preview)
        executor.add_node(manager)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        # 通信を破棄する前に単独起動時と同じ停止処理を行う。
        if manager is not None and rclpy.ok():
            manager.halt('経路追従を終了します')
            manager.request_permission(force=True)
        executor.shutdown()
        tf_executor.shutdown()
        if thread.is_alive():
            thread.join()
        for node in (manager, preview, receiver):
            if node is not None:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
