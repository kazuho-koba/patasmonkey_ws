"""専用chronydの起動前後に所有者を整えるsystemd専用helper。

chrony 3.5はSOCK入力をrootで作成した後にユーザー降格する。一方、chronyc用の
directoryは降格先ユーザー所有でなければ拒否する。この2段階を明示的に扱う。
時計・UARTには触れず、対象directory/socketの所有者とmodeだけを変更する。
"""
import argparse
import os
from pathlib import Path
import pwd
import stat
import time


def prepare(runtime, state, uid, gid):
    """systemdが作った専用directoryを降格先所有・0700にする。symlinkは拒否。"""
    for path in (runtime, state):
        # O_NOFOLLOWで最終要素のsymlinkを拒否し、fdに対して操作して差替え競合を避ける。
        descriptor = os.open(str(path), os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            os.fchown(descriptor, uid, gid)
            os.fchmod(descriptor, 0o700)
        finally:
            os.close(descriptor)


def grant_input(runtime, uid, gid, timeout=5.0):
    """root作成のSOCKが現れたら降格先に渡す。world/group書込みは許可しない。"""
    info = runtime.lstat()
    if (not stat.S_ISDIR(info.st_mode) or info.st_uid != uid
            or stat.S_IMODE(info.st_mode) != 0o700):
        raise RuntimeError('runtime directoryの所有者/modeが不正です: uid={}, mode={:o}, expected_uid={}'.format(
            info.st_uid, stat.S_IMODE(info.st_mode), uid))
    deadline = time.monotonic()+timeout
    path = runtime/'navpvt.sock'
    while True:
        try:
            descriptor = os.open(str(path), os.O_PATH | os.O_NOFOLLOW)
        except FileNotFoundError:
            if time.monotonic() >= deadline:
                raise RuntimeError('chronyのNAV-PVT socket作成待ちがtimeoutしました')
            time.sleep(0.05)
            continue
        try:
            info = os.fstat(descriptor)
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid not in (0, uid):
                raise RuntimeError('NAV-PVT socketの種別/所有者が不正です')
            # O_PATHでinodeを保持する。socketは通常のopen/fchmod(fd)が使えず、
            # Foxy Pythonのchmod(follow_symlinks=False)も非対応なので、保持したfdへの
            # proc参照を使う。元pathが差し替わっても別のfile/symlinkを変更しない。
            pinned = '/proc/self/fd/'+str(descriptor)
            os.chown(pinned, uid, gid)
            os.chmod(pinned, 0o600)
        finally:
            os.close(descriptor)
        return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=['prepare', 'grant-input'])
    parser.add_argument('--user', default='nvidia')
    args = parser.parse_args()
    account = pwd.getpwnam(args.user)
    runtime = Path('/run/pm-gnss-discipline')
    if args.stage == 'prepare':
        prepare(runtime, Path('/var/lib/pm-gnss-discipline'), account.pw_uid, account.pw_gid)
    else:
        grant_input(runtime, account.pw_uid, account.pw_gid)


if __name__ == '__main__':
    main()
