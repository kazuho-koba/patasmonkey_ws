"""センサを起動せずDDS既定・環境隔離・診断のopt-inを検査する。"""
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from pm_bringup.dds_transport import transport_environment, launch_transport_actions


@pytest.mark.parametrize('size', [2, 8])
def test_xml_capacity_and_transport(size):
    path = Path(__file__).parents[1]/f'config/dds_transport_{size}m.xml'
    root = ET.parse(path).getroot()
    ns = {'d': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
    assert root.find('.//d:segment_size', ns).text == str(size * 1024 * 1024)
    assert [x.text for x in root.findall('.//d:type', ns)] == ['UDPv4', 'SHM']
    assert root.find('.//d:useBuiltinTransports', ns).text == 'false'


def test_environment_isolated_and_trace_off(tmp_path):
    xml = tmp_path/'transport.xml'
    xml.write_text('<profiles/>')
    original = {'FASTRTPS_DEFAULT_PROFILES_FILE': '/old.xml', 'PM_DDS_TRACE': '1',
                'PM_RCL_TRACE_PATH': '/tmp/trace.csv',
                'LD_PRELOAD': '/tmp/librcl_receive_trace.so:/tmp/other.so'}
    result = transport_environment(str(xml), original)
    assert result['FASTRTPS_DEFAULT_PROFILES_FILE'] == str(xml)
    assert result['LD_PRELOAD'] == '/tmp/other.so'
    assert 'PM_DDS_TRACE' not in result and 'PM_RCL_TRACE_PATH' not in result
    assert original['PM_DDS_TRACE'] == '1'
    assert transport_environment(str(xml), original, True)['PM_DDS_TRACE'] == '1'


def test_missing_xml_fails_before_start(tmp_path):
    with pytest.raises(ValueError):
        transport_environment(str(tmp_path/'missing.xml'), {})


def test_launch_environment_and_explicit_override(tmp_path):
    context = LaunchContext()
    custom = tmp_path/'custom.xml'
    custom.write_text('<profiles/>')
    context.launch_configurations['dds_profile'] = str(custom)
    for action in launch_transport_actions():
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            action.execute(context)
    assert context.environment['FASTRTPS_DEFAULT_PROFILES_FILE'] == str(custom)
    assert context.launch_configurations['dds_receive_diagnostics'] == 'false'


def test_core_native_diagnostics_default_off():
    from pm_bringup.stack_launch import create_launch_description
    context = LaunchContext()
    for action in create_launch_description(drive_default=False).entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert Path(context.launch_configurations['dds_profile']).name == 'dds_transport_8m.xml'
    for name in ('openvins_save_total_state', 'openvins_record_timing',
                 'openvins_console_log', 'openvins_parameter_snapshot',
                 'openvins_imu_input_diagnostics', 'wit_timing_diagnostics',
                 'oak_timing_diagnostics', 'mapper_callback_diagnostics',
                 'mapper_executor_diagnostics', 'vio_adapter_diagnostics'):
        assert context.launch_configurations[name] == 'false'


@pytest.mark.parametrize('profile', ['mission', 'debug', 'legacy'])
def test_recording_profiles(profile):
    """記録用の通信容量と、Mission bagだけに適用する優先度を確認する。"""
    from pm_bringup.bag_launch import create_bag_launch
    from pm_bringup.stack_launch import create_launch_description
    description = (create_launch_description(legacy_recording=True)
                   if profile == 'legacy' else create_bag_launch(profile))
    context = LaunchContext()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    args = context.launch_configurations
    assert Path(args['dds_profile']).name == 'dds_transport_2m.xml'
    assert args.get('mission_nice') == ('5' if profile == 'mission' else None)
    assert args.get("mission_writeback") == ("true" if profile == "mission" else None)


@pytest.mark.parametrize('profile,current,target,expected', [
    ('mission', 0, 5, 5), ('mission', 5, 5, 5), ('mission', 8, 5, 8),
    ('mission', 0, 0, 0), ('debug', 0, 5, 0),
])
def test_recorder_priority(monkeypatch, profile, current, target, expected):
    """テスト環境の優先度を変えず、継承したnice値への二重加算を検出する。"""
    from pm_bringup import record_trial
    changes = []
    monkeypatch.setattr(record_trial.os, 'getpriority',
                        lambda *_: changes[-1] if changes else current)
    monkeypatch.setattr(record_trial.os, 'setpriority',
                        lambda kind, pid, value: changes.append(value))
    assert record_trial.configure_recorder_priority(profile, target) == expected
    assert changes == ([expected] if expected != current else [])
