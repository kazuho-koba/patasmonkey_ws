"""共分散の検査と出力値を保ち、配列の組み替えとコピーを減らす。"""

from geometry_msgs.msg import TwistWithCovariance, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np

from pm_localization.vio_rigid_transform import _covariance

# 6×6の対角と、平面内 vx・vy・wz の非対角成分だけを保持する。
KEEP = (0, 1, 5, 6, 7, 11, 14, 21, 28, 30, 31, 35)


def projected_message(message):
    """入力を変更せず、共分散だけを差し替えたROSメッセージを作る。"""
    source = message.twist
    validated = _covariance(source.covariance).reshape(-1)
    values = [0.0] * 36
    for index in KEEP:
        values[index] = float(validated[index])
    twist = TwistWithCovariance(twist=source.twist, covariance=values)
    if isinstance(message, Odometry):
        return Odometry(header=message.header, child_frame_id=message.child_frame_id,
                        pose=message.pose, twist=twist)
    return TwistWithCovarianceStamped(header=message.header, twist=twist)


def publish_projected(node, publisher, message):
    """形状、対称性、半正定値性の受入れ条件を従来とそろえる。"""
    try:
        output = projected_message(message)
    except (ValueError, np.linalg.LinAlgError) as exc:
        node.get_logger().warn('2D共分散を棄却: ' + str(exc))
        return
    publisher.publish(output)
