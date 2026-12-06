"""Mission記録の開始前に、OAK-Dから必須データが届くことを確認する。"""

import os
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu


REQUIRED_TOPICS = {
    '/oak/color/image_raw': Image,
    '/oak/stereo/left/image_raw': Image,
    '/oak/stereo/right/image_raw': Image,
    '/oak/depth/image_raw': Image,
    '/oak/imu/data': Imu,
    '/oak/color/camera_info': CameraInfo,
    '/oak/depth/camera_info': CameraInfo,
}


def main():
    """記録と同じDDS設定で実データを待つ。確認済みの購読は順次破棄する。"""
    timeout = float(os.environ.get('PM_BAG_OAK_WAIT_SEC', '35'))
    if not 0 < timeout <= 40:
        raise SystemExit('PM_BAG_OAK_WAIT_SECは0秒より大きく40秒以下に設定してください')
    rclpy.init()
    node = rclpy.create_node('wait_oak_recording')
    pending = dict(REQUIRED_TOPICS)
    subscriptions = {}
    received = set()
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    try:
        # publisherの発見だけでは、記録ノードへデータを渡せる時点を判定できない。
        # 最初のメッセージだけを確認し、画像本体を保持せずに購読を終了する。
        for topic, msg_type in pending.items():
            subscriptions[topic] = node.create_subscription(
                msg_type, topic, lambda _, name=topic: received.add(name), qos)
        deadline = time.monotonic() + timeout
        while pending and rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.25, remaining))
            for topic in received:
                node.destroy_subscription(subscriptions.pop(topic))
                pending.pop(topic)
            received.clear()
        if pending:
            raise SystemExit('Mission bag: OAK-Dの受信待ちが期限切れです。未受信: '
                             + ', '.join(pending))
        print('Mission bag: OAK-Dの画像・IMU・CameraInfoの受信を確認しました', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
