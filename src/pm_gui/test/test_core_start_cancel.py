"""実機・画面表示なしで、Core開始待ちとエラー時にSTOP操作を選べるか確認する。"""
import os
from types import SimpleNamespace

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from pm_gui.operator_console import OperatorWindow
from pm_gui.ros_backend import RosBackend


class Button:
    def setText(self, text):
        self.text = text

    def setEnabled(self, enabled):
        self.enabled = enabled

    def setStyleSheet(self, style):
        pass


def test_cancel_while_starting_and_stop_before_retry():
    view = SimpleNamespace(core_action_button=Button())
    for state in ('STARTING', 'ERROR'):
        OperatorWindow._update_core_action(view, True, state)
        assert view._core_action == 'stop' and view.core_action_button.enabled
    OperatorWindow._update_core_action(view, True, 'STOPPING')
    assert not view.core_action_button.enabled
    OperatorWindow._update_core_action(view, True, 'STOPPED')
    assert view._core_action == 'start'


def test_mock_start_can_be_cancelled():
    backend = SimpleNamespace(_mock_state='STARTING', _mock_target='RUNNING',
        _vehicle={}, _recordings={}, _mock_bag_targets={}, _mock_bag_deadlines={},
        _mock_publish=lambda: None)
    response = SimpleNamespace()
    RosBackend._mock_stop(backend, None, response)
    assert response.success
    assert backend._mock_state == 'STOPPING' and backend._mock_target == 'STOPPED'
