"""時計変更コマンドはモックし、未設定RTCによる巻戻しを実行せず検証する。"""
from datetime import datetime, timezone
from pathlib import Path
import sys
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pm_robot_manager import rtc_clock


def epoch(year):
    return datetime(year, 1, 1, tzinfo=timezone.utc).timestamp()


def test_invalid_and_stale_rtc():
    """今回の2000年RTCと、最後の記録より古いRTCを拒否する。"""
    assert not rtc_clock.valid_rtc(epoch(2000))
    assert not rtc_clock.valid_rtc(epoch(2025), epoch(2026))
    assert rtc_clock.valid_rtc(epoch(2026)+100, epoch(2026))


@pytest.mark.parametrize('synced', [False, True])
def test_unset_rtc_never_sets_clock(monkeypatch, synced):
    """NTP復元済みでも未同期でも、2000年RTCをsystemへ反映しない。"""
    monkeypatch.setattr(rtc_clock, 'synchronized', lambda: synced)
    monkeypatch.setattr(rtc_clock, 'backup_rtc', lambda: Path('/fake/rtc0'))
    monkeypatch.setattr(rtc_clock, 'rtc_epoch', lambda rtc: epoch(2000))
    command = Mock()
    monkeypatch.setattr(rtc_clock.subprocess, 'run', command)
    rtc_clock.restore()
    command.assert_not_called()


def test_unsynchronized_time_is_not_saved(monkeypatch):
    """復元ファイル由来の概算時刻を実時刻としてRTCへ保存しない。"""
    monkeypatch.setattr(rtc_clock, 'synchronized', lambda: False)
    command = Mock()
    monkeypatch.setattr(rtc_clock.subprocess, 'run', command)
    rtc_clock.save()
    command.assert_not_called()


def test_synced_time_saved_to_backup_not_tegra(monkeypatch):
    monkeypatch.setattr(rtc_clock, 'synchronized', lambda: True)
    monkeypatch.setattr(rtc_clock, 'backup_rtc', lambda: Path('/fake/rtc0'))
    command = Mock()
    monkeypatch.setattr(rtc_clock.subprocess, 'run', command)
    rtc_clock.save()
    command.assert_called_once_with(
        ['hwclock', '--systohc', '--utc', '--rtc=/dev/rtc0'], check=True)


def test_rtc_selection_uses_driver_name(tmp_path):
    """tegraの番号が逆でもバックアップRTCを選び、曖昧な場合は停止する。"""
    for name, driver in [('rtc0', 'tegra_rtc'), ('rtc1', 'max77686-rtc')]:
        (tmp_path/name).mkdir()
        (tmp_path/name/'name').write_text(driver)
    assert rtc_clock.backup_rtc(tmp_path).name == 'rtc1'
    (tmp_path/'rtc2').mkdir()
    (tmp_path/'rtc2'/'name').write_text('other_rtc')
    with pytest.raises(RuntimeError):
        rtc_clock.backup_rtc(tmp_path)


@pytest.mark.parametrize('offset,expected', [(0, True), (60, False)])
def test_ready_requires_system_clock_matching_rtc(monkeypatch, offset, expected):
    """RTCが妥当でも、systemへ未反映ならCoreの起動準備完了としない。"""
    monkeypatch.setattr(rtc_clock, 'synchronized', lambda: False)
    monkeypatch.setattr(rtc_clock, 'backup_rtc', lambda: Path('/fake/rtc0'))
    monkeypatch.setattr(rtc_clock, 'rtc_epoch', lambda rtc: epoch(2026))
    monkeypatch.setattr(rtc_clock, 'valid_rtc', lambda *args: True)
    monkeypatch.setattr(rtc_clock.time, 'time', lambda: epoch(2026)+offset)
    assert rtc_clock.ready() is expected
