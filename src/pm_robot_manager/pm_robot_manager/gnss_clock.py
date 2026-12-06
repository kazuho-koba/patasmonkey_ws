"""Core起動前に、F9Pまたはネットワークから取得したUTCで時計を合わせる。

UARTを排他的に開き、NAV-PVTをpollするだけで受信機の永続設定は変更しない。
Core開始前にポートを閉じるため、通常のublox driverとは同時に所有しない。
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import os
import sys
import tempfile
import time


PROOF_PATH = Path('/run/pm-gnss-clock/utc.json')
NETWORK_SOURCE = 'NTP'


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


def utc_flags_valid(valid, flags2):
    """解のUTC有効性と、独立した時刻確認を検査する。

    confirmedDateは追加の独立確認を表す。validDateが成立している場合は
    confirmedDateがなくても、後段で日時の範囲・精度・連続性を検査する。
    """
    return valid & 7 == 7 and (not flags2 & 32 or bool(flags2 & 128))


def utc_from_pvt(payload, max_accuracy_ns=100000000):
    """有効性・UTC確定・精度を確認する。位置のRTK FIXとは別の条件。

    nanoは負値もある。うるう秒sec=60は曖昧なOS表現へ変換せず次の秒を待つ。
    確認情報がある受信機では、秒単位の時刻に独立確認も要求する。
    """
    if len(payload) != 92:
        raise ValueError('対応するNAV-PVT長は92 byteです')
    year = struct.unpack_from('<H', payload, 4)[0]
    month, day, hour, minute, second, valid = payload[6:12]
    accuracy, nano = struct.unpack_from('<Ii', payload, 12)
    flags2 = payload[22]
    if not utc_flags_valid(valid, flags2):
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


def ntp_reply(packet, request_id, elapsed):
    """対応する同期済みサーバーの応答から、受信時点のUnix時刻[s]を推定する。"""
    if (len(packet) < 48 or packet[24:32] != request_id or packet[0] >> 6 == 3
            or (packet[0] >> 3) & 7 not in (3, 4)
            or packet[0] & 7 != 4 or not 1 <= packet[1] <= 15):
        raise ValueError('有効なNTPサーバー応答ではありません')

    def decode(data):
        seconds, fraction = struct.unpack('!II', data)
        if not (seconds or fraction):
            raise ValueError('NTP日時が未設定です')
        unix = seconds - 2208988800
        # 許容範囲2020〜2099はNTPの2036年折り返しをまたぐ。
        if unix < 1577836800:
            unix += 2**32
        if not 1577836800 <= unix < 4102444800:
            raise ValueError('NTP日時が範囲外です')
        return unix + fraction / 2**32

    transmit = decode(packet[40:48])
    processing = transmit - decode(packet[32:40])
    if not 0 <= processing <= elapsed or elapsed > 1.5:
        raise ValueError('NTP応答の遅延が範囲外です')
    return transmit + (elapsed - processing) / 2


def probe_network_utc(servers):
    """別々のサーバーの応答が揃った場合に、単調時計で受信時刻を揃えて返す。"""
    samples = {}
    for server in servers:
        try:
            addresses = socket.getaddrinfo(server, 123, socket.AF_INET, socket.SOCK_DGRAM)
            for family, kind, protocol, _, address in addresses[:2]:
                if address[0] in samples:
                    continue
                try:
                    with socket.socket(family, kind, protocol) as conn:
                        conn.settimeout(1.5)
                        conn.connect(address)
                        # 古いOS時計に依存しない照合値を送信し、応答のoriginと比較する。
                        request_id = os.urandom(8)
                        sent = time.monotonic()
                        conn.send(b'\x23' + bytes(39) + request_id)
                        packet = conn.recv(512)
                        received = time.monotonic()
                    samples[address[0]] = (ntp_reply(packet, request_id, received-sent), received)
                    break
                except (OSError, ValueError):
                    continue
        except OSError:
            continue
        received = time.monotonic()
        estimates = [utc + received - stamp for utc, stamp in samples.values()]
        if len(estimates) >= 2 and max(estimates) - min(estimates) <= 1.0:
            return sum(estimates) / len(estimates), received
    raise ValueError('2台以上のNTPサーバーで一致する時刻を取得できませんでした')


def start_network_probe(servers):
    """DNSを含む時刻取得を子プロセスに任せ、GNSSの読み取りを妨げない。"""
    return subprocess.Popen([sys.executable, '-I', str(Path(__file__).resolve()),
                             '--ntp-retry', '--ntp-probe', *servers],
                            stdout=subprocess.PIPE, text=True)


def wait_for_gnss(device, baud, deadline):
    """期限までシリアルでUTCを取得し、ポートを閉じてから候補を返す。"""
    import serial

    poll = b'\x01\x07\x00\x00'
    poll = b'\xb5\x62' + poll + checksum(poll)
    last_notice = -math.inf
    while time.monotonic() < deadline:
        try:
            with serial.Serial(device, baud, timeout=0.1, write_timeout=0.1,
                               exclusive=True) as port:
                buffer = bytearray()
                evidence = ConsecutiveTime()
                next_poll = 0.0
                while (now := time.monotonic()) < deadline:
                    if now >= next_poll:
                        port.write(poll)
                        next_poll = now + 1.0
                    port.timeout = min(0.1, max(0.0, deadline - time.monotonic()))
                    buffer.extend(port.read(4096))
                    for payload in frames(buffer):
                        received = time.monotonic()
                        if received > deadline:
                            return None
                        try:
                            utc = utc_from_pvt(payload)
                        except ValueError:
                            evidence = ConsecutiveTime()
                            continue
                        if evidence.update(utc, received):
                            return utc, received, position_available(payload)
                    if now - last_notice >= 10:
                        print('GNSSの有効なUTCを待っています（駆動は未許可）', flush=True)
                        last_notice = now
        except OSError as exc:
            print('GNSS接続待ち: '+str(exc), flush=True)
            time.sleep(min(1.0, max(0.0, deadline - time.monotonic())))
    return None


def main():
    """GNSS待ちにはmonotonicを使い、3サンプル確認後だけOS時計を設定する。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config')
    parser.add_argument('--ntp-probe', nargs='+', help=argparse.SUPPRESS)
    parser.add_argument('--ntp-retry', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--startup-config', help='GNSS待ち時間と未取得時の手動運用方針のYAML')
    parser.add_argument('--timeout', type=float, default=None,
                        help='0はGNSS UTC確定まで待つ。正値は待機上限[s]')
    args = parser.parse_args()
    if args.ntp_probe:
        while True:
            try:
                print(json.dumps(probe_network_utc(args.ntp_probe)), flush=True)
                return
            except ValueError as exc:
                if not args.ntp_retry:
                    raise SystemExit(str(exc))
                # 起動直後にDNSや経路が未準備でも、親が待機中であれば再試行する。
                time.sleep(0.5)
    if not args.config:
        parser.error('--config が必要です')
    import yaml
    policy = yaml.safe_load(Path(args.startup_config).read_text()) if args.startup_config else {}
    if not isinstance(policy, dict) or not isinstance(policy.get('allow_without_gnss', False), bool):
        parser.error('GNSS起動方針のYAMLが不正です')
    args.timeout = float(policy.get('gnss_timeout_sec', 0)) if args.timeout is None else args.timeout
    allow_fallback = policy.get('allow_without_gnss', False)
    if not math.isfinite(args.timeout) or args.timeout < 0:
        parser.error('timeoutは0以上です')
    servers = policy.get('ntp_servers', [])
    if not isinstance(servers, list) or any(not isinstance(host, str) or not host
                                            or host.startswith('-') for host in servers):
        parser.error('ネットワーク時刻の設定が不正です')
    # UARTの同時所有と、稼働中ROS時計へのstepを防ぐ。依存待ち中のCoreはinactive。
    state = subprocess.run(['systemctl', 'show', 'start-pm.service', '-p', 'ActiveState', '--value'],
                           capture_output=True, text=True, timeout=15, check=True).stdout.strip()
    if state not in ('inactive', 'failed'):
        raise SystemExit('Core稼働/起動中のGNSS bootstrapは拒否します: '+state)
    config = yaml.safe_load(Path(args.config).read_text())['ublox_gps_node']['ros__parameters']
    device = config['device']
    baud = int(config.get('uart1', {}).get('baudrate', 38400))
    deadline = time.monotonic() + (args.timeout or math.inf)
    network = None
    ntp_sample = None
    try:
        if servers and allow_fallback and not args.check_only and args.timeout:
            try:
                network = start_network_probe(servers)
            except OSError as exc:
                print('ネットワーク時刻の確認を開始できませんでした: '+str(exc), flush=True)
        gnss_sample = wait_for_gnss(device, baud, deadline)
        # GNSSが期限内に揃えば優先する。NTPは期限時にすでに終了した結果だけを読む。
        # DNSなどが長引いていても、この時点から追加の応答待ちはしない。
        if gnss_sample is None and network is not None and network.poll() == 0:
            try:
                utc, received = json.loads(network.stdout.read())
                if math.isfinite(utc) and math.isfinite(received) and received <= deadline:
                    ntp_sample = utc, received
            except (ValueError, TypeError, OSError):
                pass

        if gnss_sample is not None:
            utc, received, position = gnss_sample
            if not args.check_only:
                apply_utc(utc, received, position_available=position)
            print('GNSS UTC確認: '+datetime.fromtimestamp(utc, timezone.utc).isoformat(), flush=True)
        elif allow_fallback and not args.check_only and ntp_sample is not None:
            utc, received = ntp_sample
            # apply_utcがサンプル受信から採用までの経過時間を単調時計で加算する。
            apply_utc(utc, received, source=NETWORK_SOURCE, position_available=False)
            print('ネットワークUTC確認: '+datetime.fromtimestamp(
                utc, timezone.utc).isoformat(), flush=True)
        elif allow_fallback and not args.check_only:
            utc, received = fallback_epoch(), time.monotonic()
            apply_utc(utc, received, source='unsynchronized_estimate', position_available=False)
            print('警告: GNSS・NTP時刻未取得。絶対UTC未同期の手動運用へ進みます', flush=True)
        else:
            raise SystemExit('GNSS UTC取得の待機時間を超えました')
    finally:
        if network is not None:
            # 採用後に時刻取得処理を残さない。終了済みの場合も回収する。
            if network.poll() is None:
                network.kill()
            network.communicate()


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
    """同じ起動でGNSSまたはNTPによる時刻設定が済んだかを検証する。

    年が正しそうという判定とは区別する。設定後にOS時計が別時刻へstepした場合も拒否。
    """
    data = clock_status(proof_path)
    return bool(data) and data.get('source', 'UBX-NAV-PVT') in ('UBX-NAV-PVT', NETWORK_SOURCE)


if __name__ == '__main__':
    main()
