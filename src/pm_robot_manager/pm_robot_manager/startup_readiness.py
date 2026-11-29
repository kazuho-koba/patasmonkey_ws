"""方位・VO・実ファイルへの記録継続を確認し、初期化完了を通知する。

モーターAPIや速度publisherは持たない。判定は単調時計で行い、許可通知が
途絶えた場合はvehicle interface側が許可を失う。画像の追加購読はしない。
"""
import json
import math
from pathlib import Path
import time

import rclpy
import yaml
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from pm_robot_manager.gnss_clock import clock_status, manual_without_gnss


class BagProgress:
    """同一起動のbagで5秒間、最大3秒以内ごとに実ファイルが増加するか確認。

    sizeはkernelから見た書込み進行で、fsync完了や全topicの欠落なしを保証しない。
    分割時も総サイズを使う。ファイル内容や画像messageは読み直さない。
    """
    def __init__(self, stable_sec=5., max_gap_sec=3.):
        self.stable_sec, self.max_gap_sec = stable_sec, max_gap_sec
        self.identity = None
        self.size = None
        self.since = None
        self.last_growth = None

    def update(self, identity, size, recording, now):
        if not recording or identity != self.identity or self.size is None or size < self.size:
            self.identity, self.size = identity, size
            self.since = self.last_growth = None
            return False
        if self.last_growth is not None and now-self.last_growth > self.max_gap_sec:
            self.since = self.last_growth = None
        if size > self.size:
            if self.since is None:
                self.since = now
            self.last_growth = now
        self.size = size
        return (self.since is not None and self.last_growth is not None
                and now-self.since >= self.stable_sec
                and now-self.last_growth <= self.max_gap_sec)


class TopicProgress:
    """必須topicのwriter件数増加を鮮度付きで確認する。再起動では履歴を破棄する。"""
    def __init__(self, required, max_gap=3.):
        self.required, self.max_gap = required, max_gap
        self.identity = None
        self.entries = {}

    def update(self, identity, counts, now):
        if identity != self.identity:
            self.identity, self.entries = identity, {}
        missing = []
        for topic in self.required:
            count = int(counts.get(topic, 0))
            previous, observed = self.entries.get(topic, (0, None))
            if count < previous:
                observed = None
            if count > previous:
                observed = now
            self.entries[topic] = (count, observed)
            if observed is None or now-observed > self.max_gap:
                missing.append(topic)
        return missing


class StartupReadiness(Node):
    def __init__(self):
        super().__init__('startup_readiness')
        defaults = {'bag_stable_sec': 5., 'bag_max_write_gap_sec': 3.,
                    'status_timeout_sec': 3., 'odom_timeout_sec': 1.,
                    'required_recorded_topics': ['/oak/depth/image_raw', '/oak/color/image_raw',
                        '/oak/stereo/left/image_raw', '/oak/stereo/right/image_raw',
                        '/oak/imu/data', '/oak/depth/camera_info', '/oak/color/camera_info',
                        '/wit/imu', '/wheel/odometry', '/motor_state', '/ov_msckf/odomimu',
                        '/odometry/local', '/navpvt', '/fix', '/tf'],
                    'bag_status_file': str(Path.home()/'.ros/pm_robot_manager/mission_bag_status.json')}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {k: self.get_parameter(k).value for k in defaults}
        if any(not math.isfinite(self.p[k]) or self.p[k] <= 0
               for k in defaults if k.endswith('_sec')):
            raise ValueError('待機時間と鮮度上限は正数が必要です')
        if not self.p['required_recorded_topics']:
            raise ValueError('必須記録topicは1つ以上必要です')
        self.heading = self.vo_health = self.vo_odom = self.local_odom = None
        self.progress = BagProgress(self.p['bag_stable_sec'], self.p['bag_max_write_gap_sec'])
        self.topics = TopicProgress(self.p['required_recorded_topics'], self.p['bag_max_write_gap_sec'])
        self.boot_clock = clock_status()
        self.manual_fallback = manual_without_gnss(self.boot_clock)
        if self.manual_fallback:
            # GNSSなしの起動が明示されたbootだけ、GNSS観測を必須記録条件から外す。
            # 画像・IMU・車輪・VO等の記録は引き続き必要。欠測topicを捏造しない。
            self.topics.required = [topic for topic in self.topics.required
                                    if topic not in ('/fix', '/navpvt')]
        self.bag_stamp = None
        self.bag_received = None
        self.last_reason = None
        self.progress_stamp = None
        self.progress_received = None
        self.ready_pub = self.create_publisher(Bool, '/pm/startup/ready', 10)
        self.status_pub = self.create_publisher(String, '/pm/startup/status', 10)
        self.create_subscription(String, '/localization/initialization/status', self.heading_cb, 10)
        self.create_subscription(DiagnosticArray, '/ov_msckf/diagnostics/health', self.health_cb, 10)
        self.create_subscription(Odometry, '/ov_msckf/odomimu',
                                 lambda msg: self.odom_cb('vo_odom', msg), 10)
        self.create_subscription(Odometry, '/odometry/local',
                                 lambda msg: self.odom_cb('local_odom', msg), 10)
        self.create_timer(1., self.tick)

    def heading_cb(self, msg):
        try:
            self.heading = (json.loads(msg.data).get('state') == 'READY', time.monotonic())
        except (ValueError, TypeError):
            self.heading = None

    def health_cb(self, msg):
        for status in msg.status:
            if status.name == 'OpenVINS/health':
                values = {entry.key: entry.value for entry in status.values}
                # FoxyのDiagnosticStatus.level（byte）はPythonでは長さ1のbytesになる。
                # int比較だけでは正常状態も常に拒否してしまうため両表現に対応する。
                self.vo_health = (status.level in (0, b'\x00') and values.get('initialized') == 'true'
                                  and values.get('state') == 'running', time.monotonic())

    def odom_cb(self, name, msg):
        # 初期化flagだけでなく現在の時刻に対応する出力があることも確認する。
        age = self.get_clock().now().nanoseconds/1e9 - (
            msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
        setattr(self, name, (-0.1 <= age <= self.p['odom_timeout_sec'], time.monotonic()))

    def tick(self):
        now = time.monotonic()
        reasons = []
        for name, label, timeout in (
                ('heading', '方位・local/global初期化待ち', self.p['status_timeout_sec']),
                ('vo_health', 'VO初期化待ち（静止後のjerkが必要）', self.p['status_timeout_sec']),
                ('vo_odom', '新鮮なVO出力待ち', self.p['odom_timeout_sec']),
                ('local_odom', '新鮮なlocal odometry待ち', self.p['odom_timeout_sec'])):
            item = getattr(self, name)
            if item is None or not item[0] or now-item[1] > timeout:
                reasons.append(label)
        recording = False
        size = 0
        identity = None
        counts = {}
        try:
            data = json.loads(Path(self.p['bag_status_file']).read_text())
            # statusが更新されないrecorderを、古いRECORDING表示で許可しない。
            stamp = (data.get('invocation_id'), data.get('stamp_unix_sec'))
            if stamp != self.bag_stamp:
                self.bag_stamp, self.bag_received = stamp, now
            recording = (data.get('state') == 'RECORDING' and not data.get('error')
                         and self.bag_received is not None
                         and now-self.bag_received <= self.p['status_timeout_sec'])
            output = Path(data['output'])
            identity = (data.get('invocation_id'), str(output))
            if not output.is_dir():
                recording = False
            else:
                size = sum(p.stat().st_size for pattern in ('*.mcap', '*.db3')
                           for p in output.glob(pattern))
                progress = yaml.safe_load((output/'writer_progress.yaml').read_text())
                sequence = (identity, progress['elapsed'])
                if sequence != self.progress_stamp:
                    self.progress_stamp, self.progress_received = sequence, now
                recording = (recording and not progress.get('error')
                             and self.progress_received is not None
                             and now-self.progress_received <= self.p['status_timeout_sec'])
                counts = progress.get('topics', {})
        except (OSError, ValueError, KeyError, TypeError):
            recording = False
        missing = self.topics.update(identity, counts, now)
        if missing:
            reasons.append('bag必須topicの書込み待ち: '+', '.join(missing))
            recording = False
        if not self.progress.update(identity, size, recording, now):
            reasons.append('bagの継続書込み・安定化待ち')
        ready = not reasons
        self.ready_pub.publish(Bool(data=ready))
        reason = '操縦準備完了（新しい中立指令待ち）' if ready else ' / '.join(reasons)
        self.status_pub.publish(String(data=json.dumps(
            {'ready': ready, 'reason': reason, 'bag_size_bytes': size,
             'manual_without_gnss': self.manual_fallback,
             'gnss_synchronized': self.boot_clock.get('source') == 'UBX-NAV-PVT'}, ensure_ascii=False)))
        if reason != self.last_reason:
            self.get_logger().info(reason)
            self.last_reason = reason


def main(args=None):
    rclpy.init(args=args)
    node = StartupReadiness()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
