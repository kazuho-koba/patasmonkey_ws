"""分割時の追記、監視の終了、障害時の記録継続を確認する。"""
import os
import threading

import pytest

from pm_bringup import mcap_writeback as wb


@pytest.mark.parametrize('early_stop', [True, False])
def test_split(tmp_path, monkeypatch, early_stop):
    """分割直後に旧ファイルへ追記し、通常時と終了時の両方で末尾を確認する。"""
    first, second = [tmp_path / f'{tmp_path.name}_{n}.mcap' for n in range(2)]
    first.write_bytes(b'a' * wb.BLOCK)
    requests = []
    stop = threading.Event()
    ticks = iter([0., .2, .4, 1.3, 1.5])
    monkeypatch.setattr(wb.time, 'monotonic', lambda: next(ticks))

    def advance(delay):
        if not second.exists():
            second.write_bytes(b'b' * wb.BLOCK)
        elif first.stat().st_size == wb.BLOCK:
            with first.open('ab') as stream:
                stream.write(b'c' * (wb.BLOCK + 7))
            if early_stop:
                stop.set()
        elif len(requests) == 3:
            stop.set()

    def submit(fd, pos, size, flags):
        requests.append((os.fstat(fd).st_ino, pos))
        assert size == wb.BLOCK and flags == 2
        return 0

    monkeypatch.setattr(stop, 'wait', advance)
    wb.monitor(tmp_path, stop, submit)
    assert requests == [(first.stat().st_ino, 0), (second.stat().st_ino, 0),
                        (first.stat().st_ino, wb.BLOCK)]
    assert first.stat().st_size == 2 * wb.BLOCK + 7


def test_failure_is_optional(tmp_path, monkeypatch):
    """OSの書き戻し機能が利用できなくても管理側は通常どおり停止できる。"""
    def unavailable(*args, **kwargs):
        raise OSError('書き戻し非対応')

    warnings = []
    monkeypatch.setattr(wb.LOG, "warning", lambda fmt, exc: warnings.append(fmt % exc))
    monkeypatch.setattr(wb.ctypes, 'CDLL', unavailable)
    finish = wb.start_writeback(tmp_path)
    finish()
    assert '書き戻し非対応' in warnings[0]


def test_real_request(tmp_path, monkeypatch):
    """実際のOSに依頼し、監視終了後もファイルの内容が変わらないことを確認する。"""
    path = tmp_path / f'{tmp_path.name}_0.mcap'
    payload = b'a' * wb.BLOCK + b'end'
    path.write_bytes(payload)
    done = threading.Event()
    original = wb._submit

    def checked(*args):
        result = original(*args)
        if result == wb.BLOCK:
            done.set()
        return result

    monkeypatch.setattr(wb, '_submit', checked)
    finish = wb.start_writeback(tmp_path)
    try:
        assert done.wait(3)
    finally:
        finish()
    assert path.read_bytes() == payload
