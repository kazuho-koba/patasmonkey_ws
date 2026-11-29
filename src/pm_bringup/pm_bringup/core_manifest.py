"""pm_coreの実行条件をparameterとして保持する、処理負荷の小さいmetadata node。"""
import rclpy
import json
from rclpy.node import Node
from std_msgs.msg import String


def main(args=None):
    """センサや指令を扱わず、mission recorderからのparameter取得にだけ応答する。"""
    rclpy.init(args=args)
    node = Node('pm_core_manifest')
    node.declare_parameter('manifest_json', '{}')
    # 未同期の絶対日時やローカル手動運用である事実をbagへ明示する。
    # manifest本体も従来どおりparameterに保持し、再現情報snapshotに同梱する。
    metadata = json.loads(node.get_parameter('manifest_json').value)
    publisher = node.create_publisher(String, '/pm/startup/clock', 10)
    node.create_timer(1., lambda: publisher.publish(String(data=json.dumps(
        metadata.get('boot_clock', {}), ensure_ascii=False))))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
