"""磁気方位変換と円平均の回帰試験。"""
import math
from types import SimpleNamespace

import pytest
from pm_localization.heading_initializer_node import (
    HeadingInitializerNode, circular_mean, magnetic_yaw, wrap_pi)


def test_heading_conventions_and_offset():
    # 磁北ベクトルが車体+xなら北向き。x前/y左の東向きでは磁場は車体+y。
    assert magnetic_yaw((1., 0., 0.), 0., 0., 0., 0., .1) == pytest.approx(math.pi/2)
    assert magnetic_yaw((0., 1., 0.), 0., 0., 0., 0., .1) == pytest.approx(0.)
    assert magnetic_yaw((1., 0., 0.), 0., 0., 30., 0., .1) == pytest.approx(math.pi/3)
    with pytest.raises(ValueError):
        magnetic_yaw((0., 0., 1.), 0., 0., 0., 0., .1)


def test_circular_average_crosses_pi():
    mean, std = circular_mean([math.radians(179), math.radians(-179)])
    assert abs(abs(mean)-math.pi) < 1e-9
    assert std == pytest.approx(math.radians(1), rel=1e-3)
    assert abs(wrap_pi(mean - math.pi)) < 1e-9


def test_unchanged_state_does_not_emit_for_each_sensor_sample():
    emitted=[]
    logger=SimpleNamespace(info=lambda _:None)
    stub=SimpleNamespace(state='WAITING',reason='待機',p={'service_timeout_sec':5.},
                         get_logger=lambda:logger,now=lambda:10.,
                         publish_status=lambda:emitted.append(True))
    HeadingInitializerNode.set_state(stub,'WAITING','待機')
    assert not emitted
    HeadingInitializerNode.set_state(stub,'COLLECTING','平均中')
    assert len(emitted)==1
    HeadingInitializerNode.set_state(stub,'COLLECTING','平均中')
    assert len(emitted)==1


def test_datum_service_timeout_starts_when_fix_arrives():
    clock = [100.]
    errors = []
    stub = SimpleNamespace(
        state='DATUM_SERVICE', now=lambda: clock[0],
        stationary=lambda: (True, ''), fix=None,
        datum_service_wait_since=None, deadline=1.,
        p={'service_timeout_sec': 5.},
        datum_service=SimpleNamespace(service_is_ready=lambda: False),
        fail=errors.append)
    HeadingInitializerNode.tick(stub)
    stub.fix = (object(), clock[0])
    HeadingInitializerNode.tick(stub)
    assert not errors
    clock[0] += 5.1
    stub.fix = (object(), clock[0])
    HeadingInitializerNode.tick(stub)
    assert errors == ['datum serviceが利用できません']


def test_datum_response_uses_configured_gps_verification_timeout():
    states = []
    stub = SimpleNamespace(
        pending=SimpleNamespace(done=lambda: True, result=lambda: None),
        now=lambda: 10., p={'service_timeout_sec': 5., 'gps_verify_timeout_sec': 30.},
        set_state=lambda state, reason: states.append((state, reason)))
    HeadingInitializerNode.poll_call(stub, 'GPS_VERIFY', '確認')
    assert stub.verify_after == 10.
    assert stub.deadline == 40.
    assert states == [('GPS_VERIFY', '確認')]


def test_gps_verify_timeout_reports_missing_input():
    errors = []
    stub = SimpleNamespace(
        state='GPS_VERIFY', now=lambda: 41., stationary=lambda: (True, ''),
        gps=None, verify_after=10., deadline=40.,
        fromll_service=SimpleNamespace(service_is_ready=lambda: True),
        fail=errors.append)
    HeadingInitializerNode.tick(stub)
    assert errors == ['確認できません: datum後のGNSS変換出力']


def test_ready_releases_only_initialization_inputs():
    """初期化完了後も補正済みIMU、GPS、状態通知の発行を維持する。"""
    from unittest.mock import Mock

    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, MagneticField

    rclpy.init(args=['--ros-args', '-p', 'mount_tf_static_only:=true'])
    try:
        node = HeadingInitializerNode()
        try:
            node.legacy_imu_pub = Mock()
            node.legacy_imu_pub.get_subscription_count.return_value = 0
            node.gps_pub = Mock()
            node.status_pub = Mock()
            node.set_state('AXES_VERIFY', '座標軸の検証中')
            assert len(node.initial_inputs) == 5
            # 異なる時刻の観測を残し、完了時に両方のキャッシュが空になることを確認する。
            mag = MagneticField()
            mag.header.stamp.sec = 1
            imu = Imu()
            imu.orientation.w = 1.
            node.mag_callback(mag)
            node.imu_callback(imu)
            assert node.imu_cache and node.mag_cache
            node.legacy_imu_pub.publish.assert_not_called()
            gps = Odometry()
            node.gps_callback(gps)
            node.gps_pub.publish.assert_not_called()

            node.set_state('READY', '初期化完了')
            assert {sub.topic_name for sub in node.subscriptions} == {
                '/wit/imu', '/odometry/gps/unverified', '/tf_static'}
            # 初期化後に購読を開始し、切断してから再び接続する。
            for subscribers, expected in [(1, 1), (0, 1), (1, 2)]:
                node.legacy_imu_pub.get_subscription_count.return_value = subscribers
                node.imu_callback(imu)
                assert node.legacy_imu_pub.publish.call_count == expected
            node.gps_callback(gps)
            assert not node.imu_cache and not node.mag_cache
            node.gps_pub.publish.assert_called_once_with(gps)
            assert 'READY' in node.status_pub.publish.call_args.args[0].data
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
