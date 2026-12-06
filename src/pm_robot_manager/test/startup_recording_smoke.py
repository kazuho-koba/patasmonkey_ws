"""隔離domainで本物のMCAP writerと準備監視を接続する非駆動の統合試験。

GNSS・IMU・カメラ・ODriveは起動しない。試験Stringと模擬の初期化状態だけを使い、
記録の安定化前・安定化後・停止後に許可が変わることを確認する。
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool

from pm_robot_manager.startup_readiness import StartupReadiness


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '92':
        raise RuntimeError('ROS_DOMAIN_ID=92で実機通信から分離してください')
    root = Path(tempfile.mkdtemp(prefix='pm_startup_smoke_'))
    output = root/'bag'
    status_file = root/'status.json'
    fallback = '--no-gnss' in sys.argv
    required = '[/startup_test,/fix,/navpvt]' if fallback else '[/startup_test]'
    if fallback:
        # 実時計には触れず、bootでGNSS未取得だったという明示状態だけを模擬する。
        from pm_robot_manager import startup_readiness
        startup_readiness.clock_status = lambda: {
            'source': 'unsynchronized_estimate', 'position_available': False}
    rclpy.init(args=['--ros-args', '-p', 'bag_stable_sec:=2.0',
                     '-p', 'bag_status_file:='+str(status_file),
                     '-p', 'required_recorded_topics:='+required])
    gate = StartupReadiness()
    assert gate.manual_fallback == fallback
    if fallback:
        assert gate.topics.required == ['/startup_test']
    source = rclpy.create_node('startup_smoke_source')
    executor = SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(source)
    observed = []
    autonomous = []
    subscription = source.create_subscription(Bool, '/pm/startup/ready',
                                               lambda msg: observed.append(msg.data), 10)
    autonomy_subscription = source.create_subscription(
        Bool, '/pm/startup/autonomy_ready', lambda msg: autonomous.append(msg.data), 10)
    data_pub = source.create_publisher(String, '/startup_test', 10)
    heading_pub = source.create_publisher(String, '/localization/initialization/status', 10)
    local_pub = source.create_publisher(Odometry, '/odometry/local', 10)
    tf_pub = source.create_publisher(String, '/tf', 10)
    binary = Path(get_package_prefix('pm_recording'))/'lib/pm_recording/timing_recorder'
    log = (root/'recorder.log').open('w')
    child = subprocess.Popen([str(binary), '-o', str(output), '-s', 'mcap',
                              '/startup_test', '/odometry/local', '/tf'],
                             stdout=log, stderr=subprocess.STDOUT)
    recording = True
    publish_localization = False

    def publish():
        data_pub.publish(String(data='x'*100000))
        if publish_localization:
            heading_pub.publish(String(data='{"state":"READY"}'))
            odom = Odometry()
            odom.header.stamp = source.get_clock().now().to_msg()
            local_pub.publish(odom)
            tf_pub.publish(String(data='試験用の記録トピック'))
        status_file.write_text(json.dumps({'state': 'RECORDING' if recording else 'STOPPED',
            'output': str(output), 'invocation_id': 'smoke', 'stamp_unix_sec': time.time()}))

    timer = source.create_timer(0.1, publish)
    try:
        deadline = time.monotonic()+12
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert observed and observed[0] is False and True in observed, observed
        assert autonomous and not any(autonomous), autonomous
        publish_localization = True
        deadline = time.monotonic()+10
        while not any(autonomous) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert observed[-1] is True and any(autonomous), (observed, autonomous)
        child.send_signal(signal.SIGINT)
        child.wait(timeout=30)
        assert child.returncode == 0
        assert (output/'metadata.yaml').is_file()
        subprocess.run(['ros2', 'bag', 'info', str(output)], check=True,
                       stdout=subprocess.DEVNULL)
        recording = False
        observed.clear()
        deadline = time.monotonic()+2.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert observed and observed[-1] is False, observed
        assert autonomous[-1] is False, autonomous
        print('PASS: VOなしで手動・自律の準備が成立し、記録停止後に両方取消。ARTIFACT_DIRECTORY', root)
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait(timeout=30)
        log.close()
        executor.shutdown()
        gate.destroy_node()
        source.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
