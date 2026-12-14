"""GNSS依存待ちのsystemd jobを模擬し、遅れてCoreが起動しないことを確認する。

ROS node・systemd・センサ・モーターは起動しない。製品メソッドを直接呼び、
開始待ちの解除を後から再現して、取消済みjobが実行されないことを検証する。
"""
from pathlib import Path
import subprocess
import sys
import threading
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pm_robot_manager import robot_manager as module
from pm_robot_manager import start_authorization


class Systemd:
    def __init__(self):
        self.now = 0.
        self.jobs = set()
        self.states = {name: 'inactive' for name in ('core', 'vehicle', 'mission', 'debug')}
        self.units = {name: name+'.service' for name in self.states}
        self.calls = []
        self.stop_error = False
        self.stop_pending = False
        self.start_timeout = False
        self.on_sleep = None

    def call(self, *args, **kwargs):
        self.calls.append(args)
        if args[0] == 'start':
            self.jobs.add('core')
            if self.start_timeout:
                raise subprocess.TimeoutExpired('systemctl', 10)
        elif args[0] == 'stop':
            if self.stop_error:
                return SimpleNamespace(returncode=1, stdout='', stderr='denied')
            self.jobs.clear()
            for name in self.states:
                self.states[name] = 'deactivating' if self.stop_pending else 'inactive'
        elif args[0] == 'is-active':
            name = next(name for name, unit in self.units.items() if unit == args[1])
            return SimpleNamespace(returncode=3, stdout=self.states[name], stderr='')
        return SimpleNamespace(returncode=0, stdout='', stderr='')

    def read(self, args, **kwargs):
        if args[1] == 'list-jobs':
            output = '\n'.join('{} {} start waiting'.format(i, self.units[name])
                               for i, name in enumerate(sorted(self.jobs), 1))
        elif args[1] == 'show':
            output = '0'
        else:
            raise AssertionError(args)
        return SimpleNamespace(returncode=0, stdout=output, stderr='')

    def sleep(self, seconds):
        self.now += seconds
        if self.on_sleep:
            callback, self.on_sleep = self.on_sleep, None
            callback()

    def gnss_ready(self):
        # 以前の不具合は、timeout後にもjobsが残り、この呼出しでactiveになった。
        for name in self.jobs:
            if self.authorization():
                self.states[name] = 'active'
        self.jobs.clear()


@pytest.fixture
def manager(monkeypatch, tmp_path):
    model = Systemd()
    node = module.RobotManager.__new__(module.RobotManager)
    node.units = model.units
    node._lock = threading.RLock()
    node._core_start_cancel = threading.Event()
    node._core_start_cancel_unconfirmed = False
    node._job_cache, node._job_cache_at = set(), None
    node._operation, node._vehicle_operation = 'start_core', None
    node._operation_generation = 0
    node._operation_targets = {'core'}
    node._states = {name: 'STOPPED' for name in node.units}
    node._states['core'] = 'STARTING'
    node._errors = {name: '' for name in node.units}
    node._recording_runtime = {'mission': {}, 'debug': {}}
    node.startup_timeout = node.shutdown_timeout = 1.
    node._systemctl = model.call
    node.get_logger = lambda: SimpleNamespace(error=lambda text: None,
                                              warning=lambda text: None)
    monkeypatch.setattr(module.subprocess, 'run', model.read)
    monkeypatch.setattr(module.time, 'monotonic', lambda: model.now)
    monkeypatch.setattr(module.time, 'sleep', model.sleep)
    token = tmp_path/'authorization.json'
    model.authorization = lambda: start_authorization.allowed(token)
    monkeypatch.setattr(module, 'write_token', lambda *args, **kwargs:
                        start_authorization.write_token(*args, path=token, **kwargs))
    return node, model


def test_timeout_cancels_before_gnss_arrives(manager):
    node, model = manager
    with pytest.raises(RuntimeError, match='timeout'):
        node._start_core()
    assert not model.jobs and not node._core_start_cancel_unconfirmed
    model.gnss_ready()
    assert model.states['core'] == 'inactive'


def test_command_timeout_still_cancels_accepted_job(manager):
    node, model = manager
    model.start_timeout = True
    with pytest.raises(subprocess.TimeoutExpired):
        node._start_core()
    model.gnss_ready()
    assert model.states['core'] == 'inactive'


def test_stop_during_start_is_accepted_and_cancels(manager):
    node, model = manager
    response = SimpleNamespace()
    model.on_sleep = lambda: node._stop_request(None, response)
    with pytest.raises(RuntimeError, match='取り消し'):
        node._start_core()
    assert response.success
    model.gnss_ready()
    assert model.states['core'] == 'inactive'


def test_cancel_denied_blocks_next_start(manager):
    node, model = manager
    model.stop_error = True
    with pytest.raises(RuntimeError, match='取消確認失敗'):
        node._start_core()
    assert node._core_start_cancel_unconfirmed
    response = SimpleNamespace()
    node._start_request(None, response)
    assert not response.success
    assert not model.authorization()
    model.gnss_ready()
    assert model.states['core'] == 'inactive'


def test_shutdown_still_pending_is_not_confirmed_stopped(manager):
    node, model = manager
    model.stop_pending = True
    with pytest.raises(RuntimeError, match='全unitの停止'):
        node._cancel_core_start_jobs()
    assert node._core_start_cancel_unconfirmed
    assert not model.jobs


def test_inactive_with_job_is_starting_and_queued_bag_is_not_saved(manager):
    node, model = manager
    model.jobs.update(('core', 'mission', 'vehicle'))
    assert node._unit_state('core') == 'activating'
    node._cancel_core_start_jobs()
    assert node._recording_runtime['mission']['recorder_state'] == 'CANCELLED'
    assert node._recording_runtime['mission']['verified'] is False
    model.gnss_ready()
    assert all(value == 'inactive' for value in model.states.values())


@pytest.mark.parametrize('failure', [None, 'partial', 'timeout'])
def test_monitor_preserves_job_and_recorder_states(manager, monkeypatch, failure):
    node, model = manager
    node._operation = None
    node._monitor_running = True
    model.jobs.add('core')
    model.states.update(vehicle='deactivating', mission='inactive', debug='failed')
    node._states['mission'] = 'RUNNING'
    monkeypatch.setattr(node, '_verify_bag_completion', lambda profile: profile == 'mission')

    def read(args, **kwargs):
        if args[1] != 'show':
            return model.read(args, **kwargs)
        if failure == 'timeout':
            raise subprocess.TimeoutExpired(args, kwargs['timeout'])
        rows = [f'Id={model.units[name]}\nActiveState={state}'
                for name, state in model.states.items() if failure != 'partial' or name != 'core']
        return SimpleNamespace(returncode=0, stdout='\n\n'.join(rows))

    monkeypatch.setattr(module.subprocess, 'run', read)
    node._monitor_units()
    assert node._states == dict(core='STARTING', vehicle='STOPPING', mission='STOPPED', debug='ERROR')
    assert node._vehicle_unit_state == 'deactivating'
    assert not node._monitor_running
    assert sum(args[0] == 'is-active' for args in model.calls) == (4 if failure else 0)


def test_monitor_discards_snapshot_if_operation_already_finished(manager, monkeypatch):
    node, model = manager
    node._operation = None
    node._monitor_running = True

    def snapshot():
        node._operation_generation += 1
        node._states['core'] = 'RUNNING'
        return dict.fromkeys(model.units.values(), 'inactive')

    monkeypatch.setattr(node, '_monitor_unit_states', snapshot)
    node._monitor_units()
    assert node._states['core'] == 'RUNNING'
    assert not node._monitor_running


def test_stop_after_success_before_worker_exit_also_cancels(manager):
    node, model = manager

    def successful_start_then_stop():
        model.states['core'] = 'active'
        node._stop_request(None, SimpleNamespace())

    node._start_core = successful_start_then_stop
    node._run_operation('start_core')
    assert node._operation is None
    assert node._states['core'] == 'STOPPED'
    assert model.states['core'] == 'inactive'


def test_completed_start_allows_later_bag_start(manager):
    node, model = manager
    model.on_sleep = model.gnss_ready
    node._start_core()
    assert node._states['core'] == 'RUNNING'
    model.now += 100
    assert model.authorization()


def test_worker_lost_before_deadline_does_not_leave_infinite_permission(manager):
    node, model = manager
    module.write_token(True, 1.)
    model.jobs.add('core')
    model.now = 2.
    model.gnss_ready()
    assert model.states['core'] == 'inactive'


def test_boot_token_is_not_reused_after_reboot(tmp_path, monkeypatch):
    path = tmp_path/'token.json'
    monkeypatch.setattr(start_authorization, 'boot_id', lambda: 'boot-a')
    start_authorization.write_token(False, path=path)
    assert not start_authorization.allowed(path)
    monkeypatch.setattr(start_authorization, 'boot_id', lambda: 'boot-b')
    assert start_authorization.allowed(path)


def test_corrupt_token_fails_closed(tmp_path):
    path = tmp_path/'token.json'
    path.write_text('{broken')
    assert not start_authorization.allowed(path)


def test_stop_is_not_skipped_for_stopped_display(manager):
    node, model = manager
    node._operation = None
    node._states = {key: 'STOPPED' for key in node.units}
    requested = []
    node._begin_operation = lambda operation, transitions, response: requested.append(operation)
    node._stop_request(None, SimpleNamespace())
    assert requested == ['stop_core']


def test_exec_condition_entrypoint_without_ros_nodes(tmp_path):
    """実際のinstall済みconsole scriptでも、許可/取消がexit codeへ反映される。"""
    import os
    from ament_index_python.packages import get_package_prefix
    binary = Path(get_package_prefix('pm_robot_manager'))/'lib/pm_robot_manager/check_start_authorization'
    path = tmp_path/'.ros/pm_robot_manager/core_start_authorization.json'
    environment = dict(os.environ, HOME=str(tmp_path))
    assert subprocess.run([str(binary)], env=environment).returncode == 0
    start_authorization.write_token(False, path=path)
    assert subprocess.run([str(binary)], env=environment).returncode == 1
    start_authorization.write_token(True, running=True, path=path)
    assert subprocess.run([str(binary)], env=environment).returncode == 0
