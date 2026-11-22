"""Coreより前にF9PのUTCを取得する。RTC・ROS時計・NTPを時刻源にしない。

UARTを排他的に開き、NAV-PVTをpollするだけで受信機の永続設定は変更しない。
Core開始前にポートを閉じるため、通常のublox driverとは同時に所有しない。
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import struct
import subprocess
import time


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


def main():
    """GNSS待ちにはmonotonicを使い、3サンプル確認後だけOS時計を設定する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--timeout', type=float, default=0,
                        help='0はGNSS UTC確定まで待つ。正値は待機上限[s]')
    args = parser.parse_args()
    if args.timeout < 0:
        parser.error('timeoutは0以上です')
    # UARTの同時所有と、稼働中ROS時計へのstepを防ぐ。依存待ち中のCoreはinactive。
    state = subprocess.run(['systemctl', 'show', 'start-pm.service', '-p', 'ActiveState', '--value'],
                           capture_output=True, text=True, timeout=5, check=True).stdout.strip()
    if state not in ('inactive', 'failed'):
        raise SystemExit('Core稼働/起動中のGNSS bootstrapは拒否します: '+state)
    import serial
    import yaml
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
                                time.clock_settime(time.CLOCK_REALTIME, utc+time.monotonic()-received)
                                proof = Path('/run/pm-gnss-clock.json')
                                proof.write_text(json.dumps({'utc': utc, 'source': 'UBX-NAV-PVT',
                                    'monotonic': received,
                                    'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}))
                            print('GNSS UTC確認: '+datetime.fromtimestamp(
                                utc, timezone.utc).isoformat(), flush=True)
                            return
                    if now-last_notice >= 10:
                        print('GNSSの有効なUTCを待っています（駆動は未許可）', flush=True)
                        last_notice = now
        except (OSError, serial.SerialException) as exc:
            print('GNSS接続待ち: '+str(exc), flush=True)
            time.sleep(1)
    raise SystemExit('GNSS UTC取得の待機時間を超えました')


def proof_ready(proof_path=Path('/run/pm-gnss-clock.json')):
    """同じbootでGNSS設定済みかを検証し、bagの不要なNTP待ちを省く。

    年が正しそうという判定とは区別する。設定後にOS時計が別時刻へstepした場合も拒否。
    """
    try:
        data = json.loads(proof_path.read_text())
        boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        elapsed = time.monotonic()-float(data['monotonic'])
        return (data['boot_id'] == boot and elapsed >= 0
                and abs(time.time()-(float(data['utc'])+elapsed)) <= 2)
    except (OSError, ValueError, KeyError, TypeError):
        return False


if __name__ == '__main__':
    main()
