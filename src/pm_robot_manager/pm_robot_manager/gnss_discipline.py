"""実機のNAV-PVTをchrony SOCKへ渡す。OS時計を直接設定する権限は持たない。

UARTは既存ublox driverだけが所有する。このbridgeは実機Core連動のsystemdで
起動し、bag再生用launchには含めない。PPSなしの受信時刻には転送/DDS遅延が残る。
"""
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import struct
import time

from pm_robot_manager.gnss_clock import ConsecutiveTime, PROOF_PATH


def nav_utc(msg, max_accuracy_sec):
    """UTCの確定flag・精度・範囲を確認し、符号付きnanoを加えたUnix秒を返す。"""
    if msg.valid & 7 != 7 or (msg.flags2 & 32 and msg.flags2 & 192 != 192):
        raise ValueError('UTC未確定')
    if (not 2020 <= msg.year <= 2099 or msg.sec >= 60
            or abs(msg.nano) > 1000000000 or msg.t_acc > max_accuracy_sec*1e9):
        raise ValueError('UTC範囲または精度が不適切')
    return datetime(msg.year, msg.month, msg.day, msg.hour, msg.min, msg.sec,
                    tzinfo=timezone.utc).timestamp()+msg.nano/1e9


def sock_sample(received, offset):
    """chronyのnative ABI: timeval(long×2), double, int×4。x86_64/aarch64共通。

    offsetは真のUTC−受信時のOS時刻[s]。pulse=0は整数秒を含む通常サンプル、
    leap=0は通常状態。sec=60はnav_utcで保留し、うるう秒自体の追従は保証しない。
    """
    seconds = math.floor(received)
    return struct.pack('@lldiiii', seconds, int((received-seconds)*1e6), offset,
                       0, 0, 0, 0x534f434b)


class SampleGate:
    """3連続epochを確認し、大きな補正は再起動まで保留する軽量な状態機械。"""
    def __init__(self, max_offset, max_accuracy, transport_delay):
        for value in (max_offset, max_accuracy, transport_delay):
            if not math.isfinite(value) or value < 0:
                raise ValueError('閾値と遅延は有限の非負値です')
        if max_offset == 0 or max_accuracy == 0:
            raise ValueError('時刻差と精度の閾値は正値です')
        self.max_offset = max_offset
        self.max_accuracy = max_accuracy
        self.transport_delay = transport_delay
        self.evidence = ConsecutiveTime()
        self.blocked = False

    def update(self, msg, realtime, monotonic):
        if self.blocked:
            return None, 'large_offset_latched'
        try:
            utc = nav_utc(msg, self.max_accuracy)
        except (ValueError, OverflowError):
            self.evidence = ConsecutiveTime()
            return None, 'invalid_utc'
        if not self.evidence.update(utc, monotonic):
            return None, 'waiting_consecutive_epochs'
        # NAV-PVTの解epochからcallbackまでの既知遅延だけを加算する。
        # デフォルト0は未校正。t_accは受信/DDS遅延を含まないため精度保証に使わない。
        offset = utc+self.transport_delay-realtime
        if abs(offset) > self.max_offset:
            self.blocked = True
            return None, 'large_offset_latched'
        return sock_sample(realtime, offset), 'sample_ready'


def bootstrap_exists():
    """同一bootのbootstrap完了を要求する。slew後は起動時の時計差で再判定しない。"""
    try:
        data = json.loads(PROOF_PATH.read_text())
        return data['boot_id'] == Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    except (OSError, ValueError, KeyError, TypeError):
        return False


def main(args=None):
    """ROSは非特権、時計操作は専用chronydのみ。失敗時にもCoreや駆動を起動しない。"""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from ublox_msgs.msg import NavPVT

    class Bridge(Node):
        def __init__(self):
            super().__init__('gnss_discipline')
            defaults = {'navpvt_topic': '/navpvt',
                        'socket_path': '/run/pm-gnss-discipline/navpvt.sock',
                        'max_offset_sec': 0.5, 'max_accuracy_sec': 0.1,
                        'transport_delay_sec': 0.0, 'stale_after_sec': 3.0}
            for key, value in defaults.items():
                self.declare_parameter(key, value)
            get = lambda name: self.get_parameter(name).value
            # /clockで過去bagを再生中にホスト時計へ入力しない。運用中の切替もcallbackで拒否。
            if self.get_parameter('use_sim_time').value or not bootstrap_exists():
                raise RuntimeError('実時刻・同一bootのGNSS bootstrapが必要です')
            self.gate = SampleGate(get('max_offset_sec'), get('max_accuracy_sec'),
                                   get('transport_delay_sec'))
            self.stale = get('stale_after_sec')
            if not math.isfinite(self.stale) or self.stale <= 0:
                raise ValueError('stale_after_secは正の有限値です')
            self.path = get('socket_path')
            self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            self.state, self.sent, self.last_sent = 'waiting_gnss', 0, None
            self.last_offset = None
            self.socket_error = None
            self.publisher = self.create_publisher(String, '/pm/clock/discipline', 1)
            self.subscription = self.create_subscription(
                NavPVT, get('navpvt_topic'), self.receive, qos_profile_sensor_data)
            self.timer = self.create_timer(1.0, self.publish_status)

        def receive(self, msg):
            # ROS時計を使わず、callback先頭でOS時刻と単調時計を取得する。
            realtime, monotonic = time.time(), time.monotonic()
            if self.get_parameter('use_sim_time').value:
                self.state = 'sim_time_rejected'
                return
            packet, self.state = self.gate.update(msg, realtime, monotonic)
            if packet is None:
                return
            self.last_offset = struct.unpack('@lldiiii', packet)[2]
            try:
                # 送信毎にpathを指定し、chronyd再起動によるsocket再作成にも追従する。
                self.sock.sendto(packet, self.path)
            except OSError as exc:
                self.socket_error = str(exc)
                self.state = 'chrony_unavailable'
                return
            self.socket_error = None
            self.sent += 1
            self.last_sent = monotonic
            self.state = 'feeding_chrony'

        def publish_status(self):
            age = None if self.last_sent is None else time.monotonic()-self.last_sent
            state = self.state
            if state == 'feeding_chrony' and age > self.stale:
                state = 'gnss_stale'
            message = String()
            # feedingは送信成功であって、chronyの同期確立ではない。後者はchronycで確認する。
            message.data = json.dumps({'state': state, 'samples_sent': self.sent,
                                       'last_sample_age_sec': age,
                                       'last_offset_sec': self.last_offset,
                                       'socket_error': self.socket_error,
                                       'chrony_synchronized': None})
            self.publisher.publish(message)

        def destroy_node(self):
            self.sock.close()
            return super().destroy_node()

    rclpy.init(args=args)
    node = None
    try:
        node = Bridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
