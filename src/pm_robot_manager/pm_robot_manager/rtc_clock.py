"""JetsonのバックアップRTCを検証し、時計の巻戻しと未同期のCore起動を防ぐ。

restore/saveはrootのsystemdサービス用。waitは時計の準備確認だけを行う。
保存時刻ファイルは下限の判定に使い、電源OFF期間の実時刻を推測しない。
"""
import argparse
from datetime import datetime, timezone
from pathlib import Path
import subprocess
import time


def synchronized():
    """NTP同期をOSへ照会する。照会失敗を同期成功として扱わない。"""
    try:
        result = subprocess.run(
            ['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
            capture_output=True, text=True, timeout=2, check=False)
        return result.returncode == 0 and result.stdout.strip() == 'yes'
    except (OSError, subprocess.TimeoutExpired):
        return False


def backup_rtc(root=Path('/sys/class/rtc')):
    """番号ではなくdriver名でtegra以外のRTCを選ぶ。複数候補なら推測しない。"""
    candidates = [p for p in root.glob('rtc*')
                  if 'tegra_rtc' not in (p/'name').read_text()]
    if len(candidates) != 1:
        raise RuntimeError('バックアップRTCを一意に識別できません')
    return candidates[0]


def rtc_epoch(rtc):
    """sysfsのUTC日付・時刻を読む。日付境界を跨いだ読取りは再試行する。"""
    for _ in range(3):
        day = (rtc/'date').read_text().strip()
        clock = (rtc/'time').read_text().strip()
        if day == (rtc/'date').read_text().strip():
            return datetime.fromisoformat(day+'T'+clock).replace(
                tzinfo=timezone.utc).timestamp()
    raise RuntimeError('RTC日付境界で安定した値を取得できません')


def valid_rtc(epoch, saved_epoch=0):
    """2020年未満、または最後の保存時刻より古いRTCは未復元扱いにする。

    下限だけの検査で実時刻の正しさを証明するわけではない。電源断後の保持と
    RTCの精度は別途実機確認が必要。2秒の許容幅はsysfs読取り・保存の丸め用。
    """
    return epoch >= datetime(2020, 1, 1, tzinfo=timezone.utc).timestamp() and epoch >= saved_epoch-2


def restore():
    """NTP未同期のときだけ妥当なRTCを復元し、無効なら時計を変更しない。"""
    if synchronized():
        print('RTC: NTP同期済みのためシステム時計を変更しません', flush=True)
        return
    rtc = backup_rtc()
    saved = Path('/var/lib/systemd/timesync/clock')
    lower_bound = saved.stat().st_mtime if saved.exists() else 0
    if not valid_rtc(rtc_epoch(rtc), lower_bound):
        print('RTC: バックアップ時計が無効/古いため復元を省略。NTPを待ちます', flush=True)
        return
    subprocess.run(['hwclock', '--hctosys', '--utc', '--rtc=/dev/'+rtc.name], check=True)
    print('RTC: バックアップ時計からUTCを復元しました', flush=True)


def save():
    """正しい時刻源として確認できたNTP同期時だけバックアップRTCへ保存する。"""
    if not synchronized():
        print('RTC: NTP未同期のためRTCを上書きしません', flush=True)
        return
    rtc = backup_rtc()
    subprocess.run(['hwclock', '--systohc', '--utc', '--rtc=/dev/'+rtc.name], check=True)
    print('RTC: NTP同期済み時刻をバックアップRTCへ保存しました', flush=True)


def ready():
    """NTP同期、または妥当なバックアップRTCとsystem時計の一致を確認する。"""
    if synchronized():
        return True
    try:
        epoch = rtc_epoch(backup_rtc())
        saved = Path('/var/lib/systemd/timesync/clock')
        lower_bound = saved.stat().st_mtime if saved.exists() else 0
        return valid_rtc(epoch, lower_bound) and abs(time.time()-epoch) <= 5
    except (OSError, ValueError, RuntimeError):
        return False


def main():
    """時刻を使うCoreより先に準備確認し、期限内に時刻源がなければ起動を止める。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['restore', 'save', 'wait'])
    parser.add_argument('--timeout', type=float, default=90)
    args = parser.parse_args()
    if args.action == 'restore':
        restore()
    elif args.action == 'save':
        save()
    else:
        if args.timeout < 0:
            parser.error('timeoutは0以上を指定してください')
        deadline = time.monotonic()+args.timeout
        while not ready():
            if time.monotonic() >= deadline:
                raise SystemExit('時計未準備: NTP接続またはバックアップRTCの点検が必要です')
            time.sleep(1)
        print('時計準備完了: '+datetime.now(timezone.utc).isoformat(), flush=True)


if __name__ == '__main__':
    main()
