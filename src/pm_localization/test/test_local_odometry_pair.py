"""統合時の直接受け渡しと、片方の処理が失敗した場合の終了を検証する。"""
from unittest.mock import Mock

import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from pm_localization import local_odometry_pair as pair


def test_direct_transfer():
    rclpy.init(args=[])
    composer = pair.LocalOdometryComposerNode(subscribe_vertical=False)
    observer = pair.AttitudeHeightObserverNode(on_vertical=composer.vertical_callback)
    try:
        assert observer.output_topic == composer.vertical_topic
        assert all(s.topic_name != composer.vertical_topic for s in composer.subscriptions)
        observer.publisher = Mock()
        composer.publisher = Mock()
        composer.tf_broadcaster = Mock()
        horizontal = Odometry()
        horizontal.pose.pose.orientation.w = 1.
        composer.horizontal_callback(horizontal)
        assert composer.publisher.publish.call_args.args[0].pose.pose.position.z == 0.

        height = Odometry()
        height.pose.pose.position.z = .25
        observer.height_callback(height)
        imu = Imu()
        imu.orientation.w = 1.
        observer.imu_callback(imu)
        assert composer.vertical is observer.publisher.publish.call_args.args[0]
        # 鉛直状態が更新されなくても、水平入力ごとに保持した高さで合成する。
        horizontal.header.stamp.sec = 2
        composer.horizontal_callback(horizontal)
        assert composer.publisher.publish.call_args.args[0].pose.pose.position.z == .25
        assert composer.tf_broadcaster.sendTransform.call_args.args[0].transform.translation.z == .25
    finally:
        observer.destroy_node()
        composer.destroy_node()
        rclpy.shutdown()


def test_observer_error_stops_composer(monkeypatch):
    observer, composer = object(), object()

    def spin(node, stop):
        if node is observer:
            raise RuntimeError('推定処理の試験用例外')
        assert stop.wait(2.)

    monkeypatch.setattr(pair, '_spin', spin)
    with pytest.raises(RuntimeError, match='推定処理の試験用例外'):
        pair.run_pair(observer, composer)
