"""OS時計を変更せずにUTC gate・chrony ABI・再接続を検証する。"""
import socket
import struct
import os
import json
from pathlib import Path
import re
import shutil
import subprocess
from types import SimpleNamespace

import pytest

from pm_robot_manager.gnss_discipline import SampleGate, nav_utc, sock_sample


def pvt(second=0, **changes):
    values = dict(year=2026, month=11, day=30, hour=0, min=0, sec=second,
                  nano=0, valid=7, flags2=224, t_acc=1000000)
    values.update(changes)
    return SimpleNamespace(**values)


def test_native_socket_packet(tmp_path):
    """実際のUnix socketへ送信し、秒と補正の符号を確認する。"""
    path = str(tmp_path/'chrony.sock')
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
        receiver.bind(path)
        receiver.settimeout(1)
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
            sender.sendto(sock_sample(1000.25, -0.125), path)
        fields = struct.unpack('@lldiiii', receiver.recv(100))
    assert struct.calcsize('@lldiiii') == 40
    assert fields == (1000, 250000, -0.125, 0, 0, 0, 0x534f434b)


@pytest.mark.parametrize('changes', [dict(valid=3), dict(flags2=32), dict(sec=60),
                                     dict(year=2000), dict(t_acc=100000001),
                                     dict(month=13), dict(nano=-1000000001)])
def test_bad_utc(changes):
    with pytest.raises(ValueError):
        nav_utc(pvt(**changes), 0.1)


def test_signed_fraction_and_no_position_requirement():
    assert nav_utc(pvt(nano=-250000000), 0.1) == nav_utc(pvt(), 0.1)-0.25


def test_consecutive_duplicate_dropout_and_offset_latch():
    gate = SampleGate(0.5, 0.1, 0)
    epoch = nav_utc(pvt(), 0.1)
    assert gate.update(pvt(0), epoch+0.1, 10)[0] is None
    assert gate.update(pvt(0), epoch+0.2, 10.1)[0] is None
    assert gate.update(pvt(1), epoch+1.1, 11)[0] is None
    packet, state = gate.update(pvt(2), epoch+2.1, 12)
    assert state == 'sample_ready'
    assert struct.unpack('@lldiiii', packet)[2] == pytest.approx(-0.1)
    # 数秒の途絶後は連続確認をやり直す。
    assert gate.update(pvt(10), epoch+10.1, 20)[0] is None
    assert gate.update(pvt(11), epoch+11.1, 21)[0] is None
    assert gate.update(pvt(12), epoch+12.1, 22)[0] is not None
    assert gate.update(pvt(13), epoch+15, 23)[1] == 'large_offset_latched'
    assert gate.update(pvt(14), epoch+14, 24)[1] == 'large_offset_latched'


def test_delay_compensation_and_invalid_restart():
    gate = SampleGate(0.5, 0.1, 0.2)
    epoch = nav_utc(pvt(), 0.1)
    gate.update(pvt(0), epoch+0.2, 0)
    gate.update(pvt(1), epoch+1.2, 1)
    assert gate.update(pvt(2, valid=0), epoch+2.2, 2)[1] == 'invalid_utc'
    assert gate.update(pvt(3), epoch+3.2, 3)[0] is None
    assert gate.update(pvt(4), epoch+4.2, 4)[0] is None
    packet, _ = gate.update(pvt(5), epoch+5.2, 5)
    assert struct.unpack('@lldiiii', packet)[2] == pytest.approx(0)


@pytest.mark.parametrize('values', [(0, .1, 0), (.5, 0, 0), (.5, .1, -1),
                                    (float('nan'), .1, 0)])
def test_invalid_parameters(values):
    with pytest.raises(ValueError):
        SampleGate(*values)


def test_service_dependencies_have_no_order_cycle(tmp_path):
    """生成unitを非起動で解析し、Core↔bridgeの依存順序が循環しないことを確認する。"""
    if not shutil.which('systemd-analyze'):
        pytest.skip('systemd-analyzeがありません')
    workspace = Path(__file__).resolve().parents[3]
    installer = (workspace/'scripts/install_jetson_gnss_discipline.sh').read_text()
    units = re.findall(r"cat > (/etc/[^\s]+) <<'?EOF'?\n(.*?)\nEOF", installer, re.S)
    assert len(units) == 3
    chrony_unit = next(content for path, content in units if path.endswith('/pm-gnss-chrony.service'))
    # systemdが各Execに先立ち再適用するdirectory所有者を、chronydの降格先と一致させる。
    assert re.search(r'^User=nvidia$', chrony_unit, re.M)
    assert re.search(r'^ExecStart=!/usr/sbin/chronyd .* -u nvidia ', chrony_unit, re.M)
    assert re.search(r'^ExecStartPost=!/usr/bin/python3 ', chrony_unit, re.M)
    assert 'ExecStartPre=' not in chrony_unit
    assert 'CAP_DAC_OVERRIDE' in chrony_unit
    for path, content in units:
        if 'start-pm.service.d' in path:
            target = tmp_path/'start-pm.service.d/pm-gnss-discipline.conf'
            target.parent.mkdir()
        else:
            target = tmp_path/Path(path).name
        # 実機固有パスの不在だけを置換する。依存・権限・sandbox設定は原文のまま検査。
        target.write_text(content.replace('/usr/sbin/chronyd', '/bin/true')+'\n')
    (tmp_path/'start-pm.service').write_text(
        (workspace/'src/pm_robot_manager/systemd/start-pm.service').read_text())
    (tmp_path/'pm-robot-manager.service').write_text('[Service]\nExecStart=/bin/true\n')
    (tmp_path/'pm-gnss-clock.service').write_text(
        '[Unit]\nBefore=start-pm.service\n[Service]\nType=oneshot\n'
        'ExecStart=/bin/true\nRemainAfterExit=yes\n')
    environment = dict(os.environ, SYSTEMD_UNIT_PATH=str(tmp_path)+':/lib/systemd/system')
    result = subprocess.run(['systemd-analyze', 'verify', '--man=no',
                             str(tmp_path/'start-pm.service'),
                             str(tmp_path/'pm-gnss-chrony.service'),
                             str(tmp_path/'pm-gnss-discipline.service')],
                            env=environment, capture_output=True, text=True)
    if 'Failed to initialize manager' in result.stderr:
        pytest.skip('コンテナにsystemd用cgroupがありません。ホストでunitのみ検証します')
    assert result.returncode == 0, result.stdout+result.stderr


def test_discipline_config_never_steps_or_uses_network_time():
    """標準NTP設定を誤ってincludeし、稼働中stepを再導入しない。"""
    config = Path(__file__).resolve().parents[1]/'config/chrony_gnss.conf'
    directives = [line.split()[0] for line in config.read_text().splitlines()
                  if line.strip() and not line.lstrip().startswith('#')]
    assert not set(directives) & {'makestep', 'initstepslew', 'server', 'pool', 'include',
                                  'confdir', 'sourcedir', 'rtcsync', 'rtcfile'}


def test_only_current_boot_bootstrap_is_accepted(tmp_path, monkeypatch):
    from pm_robot_manager import gnss_discipline
    proof = tmp_path/'proof.json'
    monkeypatch.setattr(gnss_discipline, 'PROOF_PATH', proof)
    assert not gnss_discipline.bootstrap_exists()
    proof.write_text(json.dumps({'boot_id': 'previous-boot'}))
    assert not gnss_discipline.bootstrap_exists()
    proof.write_text(json.dumps({
        'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}))
    assert gnss_discipline.bootstrap_exists()


def test_permission_helper_sets_private_directories_and_socket(tmp_path):
    """非特権テストでも同じ所有者へのchownとsocket mode変更を確認できる。"""
    from pm_robot_manager.gnss_discipline_permissions import prepare, grant_input
    runtime, state = tmp_path/'runtime', tmp_path/'state'
    runtime.mkdir(mode=0o770)
    state.mkdir(mode=0o770)
    prepare(runtime, state, os.getuid(), os.getgid())
    assert runtime.stat().st_mode & 0o777 == 0o700
    assert state.stat().st_mode & 0o777 == 0o700
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
        receiver.bind(str(runtime/'navpvt.sock'))
        grant_input(runtime, os.getuid(), os.getgid())
        assert (runtime/'navpvt.sock').stat().st_mode & 0o777 == 0o600
        assert (runtime/'navpvt.sock').stat().st_uid == os.getuid()


def test_permission_helper_rejects_symlink_and_regular_file(tmp_path):
    from pm_robot_manager.gnss_discipline_permissions import prepare, grant_input
    runtime = tmp_path/'runtime'
    runtime.mkdir(mode=0o700)
    target = tmp_path/'target'
    target.write_text('unchanged')
    target.chmod(0o640)
    (runtime/'navpvt.sock').symlink_to(target)
    with pytest.raises(RuntimeError):
        grant_input(runtime, os.getuid(), os.getgid())
    assert target.stat().st_mode & 0o777 == 0o640
    (runtime/'navpvt.sock').unlink()
    (runtime/'navpvt.sock').write_text('not a socket')
    with pytest.raises(RuntimeError):
        grant_input(runtime, os.getuid(), os.getgid())
    alias = tmp_path/'alias'
    alias.symlink_to(runtime, target_is_directory=True)
    with pytest.raises(OSError):
        prepare(alias, runtime, os.getuid(), os.getgid())


def test_permission_helper_fails_on_missing_input(tmp_path):
    from pm_robot_manager.gnss_discipline_permissions import grant_input
    runtime = tmp_path/'runtime'
    runtime.mkdir(mode=0o700)
    with pytest.raises(RuntimeError, match='timeout'):
        grant_input(runtime, os.getuid(), os.getgid(), timeout=0)
