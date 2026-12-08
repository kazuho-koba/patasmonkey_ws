"""センサー取付変換を参照するためのTF購読を構成する。"""

from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformListener


def listen_for_mount_tf(node, buffer, static_only):
    """固定取付の構成では動的TFを受信せず、静的な変換チェーンを蓄積する。"""
    if not static_only:
        return TransformListener(buffer, node)

    def receive(message):
        for transform in message.transforms:
            buffer.set_transform_static(transform, 'static_tf')

    # 取付TFの発行元が先に起動していても、保持された変換を取得する。
    return node.create_subscription(
        TFMessage, '/tf_static', receive,
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
