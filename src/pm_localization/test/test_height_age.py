"""高さの遅延を診断してもIMU由来の出力が続くことを確認する。"""
from unittest.mock import Mock

import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from pm_localization import attitude_height_observer_node as observer


@pytest.fixture
def node(monkeypatch):
    rclpy.init(args=[])
    n = observer.AttitudeHeightObserverNode()
    n.publisher = Mock()
    n.get_logger = Mock(return_value=Mock())
    # ROSの時計には触れず、受信からの経過時間だけを再現する。
    monkeypatch.setattr(observer, 'time', Mock())
    observer.time.monotonic_ns.return_value = 0
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_age_and_recovery(node):
    imu = Imu()
    imu.orientation.w = 1.
    imu.header.stamp.sec = 1
    node.imu_callback(imu)
    log = node.get_logger()
    log.warning.assert_not_called()
    height = Odometry()
    height.pose.pose.position.z = .2
    height.header.stamp.sec = 1
    node.height_callback(height)
    imu.header.stamp.nanosec = 300000000
    node.imu_callback(imu)
    log.warning.assert_not_called()
    imu.header.stamp.nanosec += 1
    node.imu_callback(imu)
    node.imu_callback(imu)
    log.warning.assert_called_once()
    assert node.publisher.publish.call_count == 4
    assert node.publisher.publish.call_args.args[0].pose.pose.position.z == .2
    height.header.stamp.nanosec = 300000000
    node.height_callback(height)
    node.imu_callback(imu)
    log.info.assert_called_once()


def test_repeated_stamp(node):
    height = Odometry()
    node.height_callback(height)
    observer.time.monotonic_ns.return_value = 310000000
    node.height_callback(height)
    node.check_height_age(height.header.stamp)
    node.get_logger().warning.assert_called_once()
