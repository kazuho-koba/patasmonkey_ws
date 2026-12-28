"""Mission bagの記録中に、OSへMCAPの書き戻しを小分けに依頼する。"""

import ctypes
import logging
import os
import stat
import threading
import time

BLOCK = 4 * 1024 * 1024
SYNC_FILE_RANGE_WRITE = 2
LOG = logging.getLogger(__name__)


def _submit(fd, offset, request):
    """前回の続きから完全な4 MiB区間だけを依頼する。永続化の完了は待たない。"""
    size = os.fstat(fd).st_size
    while offset + BLOCK <= size:
        if request(fd, offset, BLOCK, SYNC_FILE_RANGE_WRITE) != 0:
            code = ctypes.get_errno()
            raise OSError(code, os.strerror(code))
        offset += BLOCK
    return offset


def _open_segment(path):
    # 作成はrecorderに任せ、通常ファイル以外やシンボリックリンクは扱わない。
    fd = os.open(path, os.O_WRONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise ValueError('MCAPの出力先が通常ファイルではありません')
        return os.fdopen(fd, 'wb', buffering=0)
    except Exception:
        os.close(fd)
        raise


def monitor(bag, stop, request):
    """分割後も旧ファイルを1秒保持し、索引などの追記分を再確認する。"""
    current = None
    offset = 0
    retired = []
    index = 0
    next_check = 0.
    try:
        while True:
            now = time.monotonic()
            while retired and retired[0][0] <= now:
                _, old, pos = retired.pop(0)
                with old:
                    _submit(old.fileno(), pos, request)
            # Foxyの分割番号は0から始まる。全ファイルを毎回走査しない。
            if now >= next_check or stop.is_set():
                next_check = now + .1
                try:
                    new = _open_segment(bag / f'{bag.name}_{index}.mcap')
                except FileNotFoundError:
                    pass
                else:
                    if current is not None:
                        retired.append((now + 1., current, offset))
                    current, offset = new, 0
                    index += 1
            if current is not None:
                offset = _submit(current.fileno(), offset, request)
            if stop.is_set():
                # recorder終了後は分割直後でも旧ファイルの追記が完了している。
                for _, old, pos in retired:
                    _submit(old.fileno(), pos, request)
                return
            stop.wait(.05)
    finally:
        if current is not None:
            current.close()
        for _, old, _ in retired:
            old.close()


def start_writeback(bag):
    """監視だけが失敗した場合も記録と通常の終了処理を継続する。"""
    stop = threading.Event()

    def run():
        try:
            request = ctypes.CDLL(None, use_errno=True).sync_file_range
            request.argtypes = [ctypes.c_int, ctypes.c_int64, ctypes.c_int64, ctypes.c_uint]
            monitor(bag, stop, request)
        except Exception as error:
            LOG.warning('MCAPの書き戻し監視を停止し、記録を継続します。原因は %s', error)

    thread = threading.Thread(target=run, name='mcap_writeback', daemon=True)
    try:
        thread.start()
    except RuntimeError as error:
        LOG.warning('書き戻し監視を開始できません。原因は %s', error)
        return None

    def finish():
        stop.set()
        thread.join(timeout=2.)
        if thread.is_alive():
            LOG.warning('書き戻し監視の終了待ちを打ち切ります。')

    return finish
