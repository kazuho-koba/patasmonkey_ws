"""認識結果の配色、表示の切り替え、受信停止時の消去を確認する。"""
import os
from pathlib import Path

import numpy as np
import pytest
import yaml
from pm_msgs.msg import TerrainAssessment

from pm_gui.assessment_view import PALETTE, render_assessment


def assessment():
    msg = TerrainAssessment()
    msg.schema_version = 1
    msg.header.frame_id = 'odom'
    msg.info.width, msg.info.height = 3, 2
    msg.info.resolution = .1
    msg.obstacle_cost = [0, -1, 100, 50, 20, -1]
    msg.terrain_cost = [50, 100, -1, 10, 85, 42]
    return msg


def test_cost_selection():
    msg = assessment()
    for layer, mode, values in [
        ('obstacle', 'off', [[50, 20, -1], [0, -1, 100]]),
        ('terrain', 'off', [[10, 85, 42], [50, 100, -1]]),
        ('final', 'obstacle_only', [[50, 20, -1], [0, -1, 100]]),
        ('final', 'full_terrain', [[50, 85, -1], [50, 100, 100]]),
    ]:
        np.testing.assert_array_equal(render_assessment(msg, layer, mode, 100),
                                      PALETTE[np.array(values)])
    assert (render_assessment(msg, 'final', 'full_terrain', 80)[0, 1] == PALETTE[100]).all()
    msg.terrain_cost = []
    with pytest.raises(ValueError):
        render_assessment(msg, 'terrain', 'off', 100)
    msg.obstacle_cost = [100]
    with pytest.raises(ValueError):
        render_assessment(msg, 'obstacle', 'off', 100)


def test_switch_view():
    """隔離したROS環境で実際の購読先とQtの描画結果を確認する。"""
    if os.environ.get('ROS_DOMAIN_ID') != '213':
        pytest.skip('隔離したROSドメインで実施する')
    import rclpy
    from PyQt5.QtWidgets import QApplication
    from pm_gui.panels import CameraPanel
    from pm_gui.ros_backend import RosBackend
    app = QApplication.instance() or QApplication([])
    config = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/gui.yaml').read_text())
    config = config['operator_console']['ros__parameters']
    rclpy.init(args=[])
    backend = RosBackend(config)
    panel = CameraPanel(backend, config)
    try:
        panel.toggle.click()
        backend._telemetry_tick()
        assert backend._camera_subscription is not None
        panel.layer.setCurrentIndex(1)
        backend._telemetry_tick()
        assert backend._camera_subscription is None
        publisher = backend.create_publisher(
            TerrainAssessment, '/depth_elevation_mapper/planner_costmap', 1)
        for _ in range(50):
            publisher.publish(assessment())
            rclpy.spin_once(backend, timeout_sec=.05)
            if 'assessment' in backend.snapshot()['telemetry']:
                break
        panel.refresh(backend.snapshot())
        assert not panel.image.pixmap().isNull()
        panel.layer.setCurrentIndex(2)
        panel.refresh(backend.snapshot())
        assert (panel._latest_frame[0, 1] == PALETTE[85]).all()
        panel.layer.setCurrentIndex(3)
        for mode in ['off', 'obstacle_only', 'full_terrain']:
            backend._store('execution_manager', dict(perception_mode=mode, perception_input_ready=True))
            panel.refresh(backend.snapshot())
            if mode == 'off':
                assert panel._latest_frame is None
            else:
                value = 20 if mode == 'obstacle_only' else 85
                assert (panel._latest_frame[0, 1] == PALETTE[value]).all()
        snapshot = backend.snapshot()
        snapshot['telemetry']['assessment']['age'] = 2.
        panel.refresh(snapshot)
        assert panel._latest_frame is None
        assert not backend._perception_mode_pending
        panel.layer.setCurrentIndex(0)
        backend._telemetry_tick()
        assert backend._assessment_subscription is None
        assert backend._camera_subscription is not None
        panel.toggle.click()
        backend._telemetry_tick()
        assert backend._camera_subscription is None
    finally:
        panel.close()
        backend.destroy_node()
        rclpy.shutdown()
        app.processEvents()
