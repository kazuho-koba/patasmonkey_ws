"""Coreより前にF9PのUTCを取得する。RTC・ROS時計・NTPを時刻源にしない。

UARTを排他的に開き、NAV-PVTをpollするだけで受信機の永続設定は変更しない。
Core開始前にポートを閉じるため、通常のublox driverとは同時に所有しない。
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import struct
import subprocess
import os
import tempfile
import time


PROOF_PATH = Path('/run/pm-gnss-clock/utc.json')


def apply_utc(utc, received, proof_path=PROOF_PATH, source='UBX-NAV-PVT', position_available=True):
    """service専用のCAP_SYS_TIMEで時計を設定し、同じbootの証拠をatomic保存する。

    runtime directoryはsystemdがnvidia所有で用意する。時計を変更する前に保存用の
    一時ファイルを開き、保存先の権限不足を先に検出する。個人領域へのfallbackはしない。
    """
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=str(proof_path.parent), delete=False) as stream:
            temporary = Path(stream.name)
            # OS/ROSはUTC基準。JST表示のために9時間を加算する処理は入れない。
            time.clock_settime(time.CLOCK_REALTIME, utc+time.monotonic()-received)
            json.dump({'utc': utc, 'source': source, 'monotonic': received,
                       'gnss_synchronized': source == 'UBX-NAV-PVT',
                       'position_available': position_available,
                       'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}, stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(str(temporary), str(proof_path))
    except OSError as exc:
        # 時計変更/保存失敗をUART接続待ちと誤認し、時計を繰り返しstepしない。
        raise RuntimeError('GNSS時計の設定または証拠保存に失敗しました: '+str(exc)) from exc
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def checksum(data):
    """UBXのclassからpayload末尾までの8 bit累積checksum。"""
    a = b = 0
    for value in data:
        a = (a+value) & 255
        b = (b+a) & 255
    return bytes((a, b))


def frames(buffer):
    """分割受信と他のNMEA/UBXを許容し、検証済みNAV-PVTだけを返す。"""
    result = []
    while len(buffer) >= 8:
        index = buffer.find(b'\xb5\x62')
        if index < 0:
            del buffer[:-1]
            break
        del buffer[:index]
        if len(buffer) < 8:
            break
        length = int.from_bytes(buffer[4:6], 'little')
        if length > 4096:
            del buffer[0]
            continue
        if len(buffer) < length+8:
            break
        packet = bytes(buffer[:length+8])
        if checksum(packet[2:-2]) != packet[-2:]:
            del buffer[0]
            continue
        del buffer[:length+8]
        if packet[2:4] == b'\x01\x07':
            result.append(packet[6:-2])
    return result


def utc_from_pvt(payload, max_accuracy_ns=100000000):
    """有効性・UTC確定・精度を確認する。位置のRTK FIXとは別の条件。

    nanoは負値もある。うるう秒sec=60は曖昧なOS表現へ変換せず次の秒を待つ。
    確認flagが提供される受信機では日時の独立確認も要求する。
    """
    if len(payload) != 92:
        raise ValueError('対応するNAV-PVT長は92 byteです')
    year = struct.unpack_from('<H', payload, 4)[0]
    month, day, hour, minute, second, valid = payload[6:12]
    accuracy, nano = struct.unpack_from('<Ii', payload, 12)
    flags2 = payload[22]
    if valid & 7 != 7 or (flags2 & 32 and flags2 & 192 != 192):
        raise ValueError('GNSSのUTC日時が未確定です')
    if not 2020 <= year <= 2099 or second >= 60 or abs(nano) > 1000000000:
        raise ValueError('UTC日時の範囲外です')
    if accuracy > max_accuracy_ns:
        raise ValueError('GNSS時刻精度が閾値を超えています')
    return datetime(year, month, day, hour, minute, second,
                    tzinfo=timezone.utc).timestamp()+nano/1e9


class ConsecutiveTime:
    """異なる解epochが3回、受信単調時計と整合して進むことを確認する。"""
    def __init__(self):
        self.previous = None
        self.count = 0

    def update(self, utc, received):
        if self.previous:
            delta = utc-self.previous[0]
            elapsed = received-self.previous[1]
            if delta == 0:
                return False
            if delta <= 0 or elapsed > 3 or abs(delta-elapsed) > 0.5:
                self.count = 0
        self.previous = (utc, received)
        self.count += 1
        return self.count >= 3


def position_available(payload):
    """時刻の有効性と位置の利用可否を分ける。単独測位も許容しRTKは要求しない。"""
    return (len(payload) == 92 and payload[20] in (2, 3, 4) and payload[21] & 1 != 0
            and payload[23] >= 6 and struct.unpack_from('<I', payload, 40)[0] <= 20000)


def fallback_epoch(now=None, saved_paths=None):
    """実時刻とは保証せず、ROSで扱える近似時刻を選ぶ。電源OFF期間は推定しない。"""
    candidates = [time.time() if now is None else now]
    for path in (saved_paths if saved_paths is not None else [
            Path('/var/lib/systemd/timesync/clock'), Path(__file__)]):
        try:
            candidates.append(path.stat().st_mtime)
        except OSError:
            pass
    lower = datetime(2020, 1, 1, tzinfo=timezone.utc).timestamp()
    upper = datetime(2100, 1, 1, tzinfo=timezone.utc).timestamp()
    return max([lower]+[value for value in candidates if lower <= value < upper])


def main():
    """GNSS待ちにはmonotonicを使い、3サンプル確認後だけOS時計を設定する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--startup-config', help='GNSS待ち時間と未取得時の手動運用方針のYAML')
    parser.add_argument('--timeout', type=float, default=None,
                        help='0はGNSS UTC確定まで待つ。正値は待機上限[s]')
    args = parser.parse_args()
    import yaml
    policy = yaml.safe_load(Path(args.startup_config).read_text()) if args.startup_config else {}
    if not isinstance(policy, dict) or not isinstance(policy.get('allow_without_gnss', False), bool):
        parser.error('GNSS起動方針のYAMLが不正です')
    args.timeout = float(policy.get('gnss_timeout_sec', 0)) if args.timeout is None else args.timeout
    allow_fallback = policy.get('allow_without_gnss', False)
    if not math.isfinite(args.timeout) or args.timeout < 0:
        parser.error('timeoutは0以上です')
    # UARTの同時所有と、稼働中ROS時計へのstepを防ぐ。依存待ち中のCoreはinactive。
    state = subprocess.run(['systemctl', 'show', 'start-pm.service', '-p', 'ActiveState', '--value'],
                           capture_output=True, text=True, timeout=5, check=True).stdout.strip()
    if state not in ('inactive', 'failed'):
        raise SystemExit('Core稼働/起動中のGNSS bootstrapは拒否します: '+state)
    import serial
    config = yaml.safe_load(Path(args.config).read_text())['ublox_gps_node']['ros__parameters']
    device = config['device']
    baud = int(config.get('uart1', {}).get('baudrate', 38400))
    poll = b'\x01\x07\x00\x00'
    poll = b'\xb5\x62'+poll+checksum(poll)
    start = time.monotonic()
    last_notice = -10.
    while not args.timeout or time.monotonic()-start < args.timeout:
        try:
            with serial.Serial(device, baud, timeout=0.1, exclusive=True) as port:
                buffer = bytearray()
                evidence = ConsecutiveTime()
                next_poll = 0.
                while not args.timeout or time.monotonic()-start < args.timeout:
                    now = time.monotonic()
                    if now >= next_poll:
                        port.write(poll)
                        next_poll = now+1
                    buffer.extend(port.read(4096))
                    for payload in frames(buffer):
                        try:
                            utc = utc_from_pvt(payload)
                        except ValueError:
                            evidence = ConsecutiveTime()
                            continue
                        received = time.monotonic()
                        if evidence.update(utc, received):
                            # serial転送遅延やPPS精度は保証しない。OSとROSにはUTCを設定し、
                            # JSTはOS timezoneで表示する。9時間の加算はしない。
                            if not args.check_only:
                                apply_utc(utc, received, position_available=position_available(payload))
                            print('GNSS UTC確認: '+datetime.fromtimestamp(
                                utc, timezone.utc).isoformat(), flush=True)
                            return
                    if now-last_notice >= 10:
                        print('GNSSの有効なUTCを待っています（駆動は未許可）', flush=True)
                        last_notice = now
        except (OSError, serial.SerialException) as exc:
            print('GNSS接続待ち: '+str(exc), flush=True)
            time.sleep(1)
    if allow_fallback and not args.check_only:
        utc, received = fallback_epoch(), time.monotonic()
        apply_utc(utc, received, source='unsynchronized_estimate', position_available=False)
        print('警告: GNSS未取得。絶対UTC未同期の手動運用へ進みます', flush=True)
        return
    raise SystemExit('GNSS UTC取得の待機時間を超えました')


def clock_status(proof_path=PROOF_PATH):
    """同一boot・system時計と整合する起動時刻情報を返す。未同期も明示的に区別する。"""
    try:
        data = json.loads(proof_path.read_text())
        boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        elapsed = time.monotonic()-float(data['monotonic'])
        if (data['boot_id'] == boot and elapsed >= 0
                and abs(time.time()-(float(data['utc'])+elapsed)) <= 2):
            return data
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return {}


def manual_without_gnss(status):
    """GNSS未取得、またはUTCだけ確定し位置は未確定ならローカル手動運用を選ぶ。"""
    return bool(status) and not status.get('position_available', status.get('source') == 'UBX-NAV-PVT')


def proof_ready(proof_path=PROOF_PATH):
    """同じbootでGNSS設定済みかを検証し、bagの不要なNTP待ちを省く。

    年が正しそうという判定とは区別する。設定後にOS時計が別時刻へstepした場合も拒否。
    """
    data = clock_status(proof_path)
    return bool(data) and data.get('source', 'UBX-NAV-PVT') == 'UBX-NAV-PVT'


if __name__ == '__main__':
    main()
