"""GNSS不在bootのローカル手動運用と、保存先衝突回避を非駆動で検証する。"""
from types import SimpleNamespace

from pm_bringup import boot_clock


def test_manual_fallback_disables_global_navigation(tmp_path, monkeypatch):
    import yaml
    config = tmp_path/'receiver.yaml'
    config.write_text(yaml.safe_dump({'ublox_gps_node': {'ros__parameters': {'device': '/no/gnss'}}}))
    monkeypatch.setattr(boot_clock, 'clock_status', lambda: {
        'source': 'unsynchronized_estimate', 'position_available': False})
    context = SimpleNamespace(launch_configurations={'use_gnss': 'true'})
    boot_clock.configure_manual_fallback(context, config)
    assert context.launch_configurations['use_gnss'] == 'false'
    assert context.launch_configurations['use_execution_manager'] == 'false'
    assert context.launch_configurations['_manual_without_gnss'] == 'true'
    assert context.launch_configurations['_monitor_gnss_receiver'] == 'false'


def test_unsynced_default_names_do_not_collide(monkeypatch):
    monkeypatch.setattr(boot_clock, 'clock_status', lambda: {'source': 'unsynchronized_estimate'})
    first = boot_clock.automatic_trial_name()
    second = boot_clock.automatic_trial_name()
    assert '_unsynced_' in first and first != second


def test_valid_gnss_does_not_override_existing_launch_settings(monkeypatch):
    monkeypatch.setattr(boot_clock, 'clock_status', lambda: {
        'source': 'UBX-NAV-PVT', 'position_available': True})
    context = SimpleNamespace(launch_configurations={'use_gnss': 'false', 'use_execution_manager': 'true'})
    boot_clock.configure_manual_fallback(context, '/not/read/in/normal/mode')
    assert context.launch_configurations['use_gnss'] == 'false'
    assert context.launch_configurations['use_execution_manager'] == 'true'
