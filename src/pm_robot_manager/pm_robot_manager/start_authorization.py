"""GUI要求の取消・期限切れをsystemd ExecConditionでも確認する。

systemd stopの通信失敗だけに依存しない二重の保護。tokenは同じboot内だけ有効。
boot時の既定自動起動は維持し、GUIが取消したboot内では明示STARTを必要にする。
"""
import json
import math
import os
from pathlib import Path
import tempfile
import time


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def token_path():
    return Path.home()/'.ros/pm_robot_manager/core_start_authorization.json'


def write_token(permitted, timeout=0., path=None, running=False):
    """同じdirectoryでatomic置換し、読取り側に途中のJSONを見せない。"""
    path = path or token_path()
    if permitted and not running and (not math.isfinite(timeout) or timeout <= 0):
        raise ValueError('起動許可の有効期間は正の有限秒数が必要です')
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {'boot_id': boot_id(), 'permitted': permitted, 'running': running,
            'deadline': time.monotonic()+timeout if permitted else 0.}
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=str(path.parent), delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(data, stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(str(temporary), str(path))
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def allowed(path=None):
    """取消・期限切れ・破損は拒否する。過去bootのtokenは今回bootを妨げない。"""
    path = path or token_path()
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError:
        return True
    except (OSError, ValueError):
        return False
    try:
        if data['boot_id'] != boot_id():
            return True
        if data['permitted'] is True and data.get('running') is True:
            return True
        deadline = float(data['deadline'])
        return data['permitted'] is True and math.isfinite(deadline) and time.monotonic() < deadline
    except (KeyError, ValueError, TypeError, OSError):
        return False


def main():
    """ExecConditionの終了1はunitをskipし、Restart=on-failureでも再起動しない。"""
    if not allowed():
        print('GUI起動要求は取消済み、期限切れ、または確認不能です。明示STARTが必要です', flush=True)
        raise SystemExit(1)
