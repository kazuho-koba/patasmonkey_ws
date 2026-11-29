"""chrony非駆動試験専用: SYS_TIMEを含まない5 capabilityだけで子をexecする。

Foxyのlibcap-ngは新しいホストkernelの「all」指定に対応しない場合があるため、
Linuxのprctlでbounding setを直接制限する。本番の登録/起動には使用しない。
"""
import ctypes
import os
from pathlib import Path
import sys


def main():
    library = ctypes.CDLL(None, use_errno=True)
    # CHOWN=0, DAC_OVERRIDE=1, FOWNER=3, SETGID=6, SETUID=7。
    # 時計変更のSYS_TIME=25は意図的に含めない。childのchronydにも必ず-xを渡す。
    keep = {0, 1, 3, 6, 7}
    last = int(Path('/proc/sys/kernel/cap_last_cap').read_text())
    for capability in range(last+1):
        if capability not in keep:
            if library.prctl(24, capability, 0, 0, 0) != 0:
                raise OSError(ctypes.get_errno(), 'PR_CAPBSET_DROP')
    if library.prctl(38, 1, 0, 0, 0) != 0:
        raise OSError(ctypes.get_errno(), 'PR_SET_NO_NEW_PRIVS')
    os.execvp(sys.argv[1], sys.argv[1:])


if __name__ == '__main__':
    main()
