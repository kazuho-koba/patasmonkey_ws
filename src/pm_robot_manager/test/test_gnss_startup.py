"""GNSS UTCの誤受入れ、記録欠落、操縦待機条件を実機なしで検証する。"""
from datetime import datetime, timezone
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pm_robot_manager.gnss_clock import checksum, frames, utc_from_pvt, ConsecutiveTime, proof_ready
from pm_robot_manager.startup_readiness import BagProgress, TopicProgress


def pvt():
    data = bytearray(92)
    struct.pack_into('<H', data, 4, 2026)
    data[6:12] = bytes([11, 22, 14, 35, 0, 7])
    struct.pack_into('<Ii', data, 12, 1000000, -100000000)
    data[22] = 224
    return data


def test_utc_is_not_shifted_to_jst():
    expected = datetime(2026, 11, 22, 14, 35, tzinfo=timezone.utc).timestamp()-0.1
    assert utc_from_pvt(pvt()) == expected


@pytest.mark.parametrize('index,value', [(11, 3), (22, 32), (10, 60)])
def test_unresolved_unconfirmed_and_leap_second_rejected(index, value):
    data = pvt()
    data[index] = value
    with pytest.raises(ValueError):
        utc_from_pvt(data)


def test_bad_accuracy_rejected():
    data = pvt()
    struct.pack_into('<I', data, 12, 100000001)
    with pytest.raises(ValueError):
        utc_from_pvt(data)


def test_framing_survives_noise_corruption_and_split():
    body = b'\x01\x07'+struct.pack('<H', 92)+pvt()
    packet = b'\xb5\x62'+body+checksum(body)
    corrupt = bytearray(packet)
    corrupt[-1] ^= 1
    buffer = bytearray(b'$NMEA\r\n')+corrupt+packet[:40]
    assert frames(buffer) == []
    buffer.extend(packet[40:])
    assert frames(buffer) == [pvt()]


def test_duplicate_and_time_jump_do_not_prove_stability():
    evidence = ConsecutiveTime()
    assert not evidence.update(100, 10)
    assert not evidence.update(100, 10.1)
    assert not evidence.update(101, 11)
    assert evidence.update(102, 12)
    assert not evidence.update(200, 13)


def test_bag_requires_growth_and_resets_on_stop_and_restart():
    bag = BagProgress(stable_sec=3, max_gap_sec=2)
    assert not bag.update('a', 0, True, 0)
    assert not bag.update('a', 100, True, 1)
    assert not bag.update('a', 200, True, 2)
    assert bag.update('a', 300, True, 4)
    assert not bag.update('a', 300, True, 7)
    assert not bag.update('a', 400, False, 8)
    assert not bag.update('b', 500, True, 9)


def test_one_recorded_topic_cannot_hide_missing_camera():
    topics = TopicProgress(['/imu', '/image'], max_gap=3)
    assert topics.update('a', {'/imu': 100}, 0) == ['/image']
    assert topics.update('a', {'/imu': 101, '/image': 1}, 1) == []
    assert topics.update('a', {'/imu': 110, '/image': 1}, 5) == ['/image']
    assert topics.update('b', {}, 6) == ['/imu', '/image']


def test_gnss_proof_rejects_another_boot_and_clock_step(tmp_path, monkeypatch):
    """以前の起動証拠や、設定後の別時刻へのstepでbagの時刻待ちを省略しない。"""
    import json
    from pm_robot_manager import gnss_clock
    path = tmp_path/'proof.json'
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    monkeypatch.setattr(gnss_clock.time, 'monotonic', lambda: 101.)
    monkeypatch.setattr(gnss_clock.time, 'time', lambda: 1001.)
    data = {'boot_id': boot, 'utc': 1000., 'monotonic': 100.}
    path.write_text(json.dumps(data))
    assert proof_ready(path)
    data['boot_id'] = 'previous-boot'
    path.write_text(json.dumps(data))
    assert not proof_ready(path)
    data['boot_id'] = boot
    data['utc'] = 2000.
    path.write_text(json.dumps(data))
    assert not proof_ready(path)


def test_nonroot_runtime_proof_and_utc_setting(tmp_path, monkeypatch):
    """非rootで書けるruntime領域へatomic保存する。実際の時計変更は置換する。"""
    import json
    from pm_robot_manager import gnss_clock
    changes = []
    monkeypatch.setattr(gnss_clock.time, 'monotonic', lambda: 110.)
    monkeypatch.setattr(gnss_clock.time, 'time', lambda: 1010.)
    monkeypatch.setattr(gnss_clock.time, 'clock_settime', lambda clock, value: changes.append(value))
    path = tmp_path/'utc.json'
    gnss_clock.apply_utc(1000., 100., path)
    assert changes == [1010.]
    assert json.loads(path.read_text())['utc'] == 1000.
    assert gnss_clock.proof_ready(path)
    assert sorted(p.name for p in tmp_path.iterdir()) == ['utc.json']


def test_missing_runtime_directory_does_not_change_clock(tmp_path, monkeypatch):
    """書込み先がなければ時計変更より先に失敗し、UART待機に戻らない。"""
    from pm_robot_manager import gnss_clock
    changes = []
    monkeypatch.setattr(gnss_clock.time, 'clock_settime', lambda *args: changes.append(args))
    with pytest.raises(RuntimeError, match='証拠保存'):
        gnss_clock.apply_utc(1000., 100., tmp_path/'missing/utc.json')
    assert changes == []


def test_clock_permission_failure_removes_temporary_file(tmp_path, monkeypatch):
    """CAP_SYS_TIME不足は明示失敗とし、未完の証拠ファイルを残さない。"""
    from pm_robot_manager import gnss_clock
    def denied(*args):
        raise PermissionError('CAP_SYS_TIMEなし')
    monkeypatch.setattr(gnss_clock.time, 'clock_settime', denied)
    with pytest.raises(RuntimeError, match='CAP_SYS_TIME'):
        gnss_clock.apply_utc(1000., 100., tmp_path/'utc.json')
    assert list(tmp_path.iterdir()) == []
