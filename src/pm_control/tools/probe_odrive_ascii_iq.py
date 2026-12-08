"""停止中のODriveで、CDCの応答と軸別Iqの読取りを確認する。"""

import argparse
import math
import time

import odrive
import serial


def query(port, request, widths, timeout_sec):
    """一つの要求群だけを送信し、共通期限内の完全な応答を返す。"""
    if port.write(request) != len(request):
        raise OSError('ASCII要求を最後まで送信できませんでした')
    deadline = time.monotonic() + timeout_sec
    values = []
    for width in widths:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f'{request!r} の応答期限を超過しました')
        port.timeout = remaining
        line = port.read_until(b'\n', 128)
        if not line.endswith(b'\n'):
            raise TimeoutError(f'{request!r} の応答が不完全です: {line!r}')
        try:
            fields = tuple(map(float, line.split()))
        except ValueError as error:
            raise ValueError(f'{request!r} に数値以外の応答: {line!r}') from error
        if len(fields) != width or not all(map(math.isfinite, fields)):
            raise ValueError(f'{request!r} の応答の成分数または値が不正です: {line!r}')
        values.append(fields)
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--serial-number', required=True)
    parser.add_argument('--timeout', type=float, default=0.3)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout は正の有限値を指定してください')

    device = odrive.find_any(serial_number=args.serial_number, timeout=5)
    if device is None:
        raise RuntimeError('指定されたODriveが見つかりません')
    axes = (device.axis0, device.axis1)
    if any(axis.current_state != 1 for axis in axes):
        raise RuntimeError('両軸がIDLEのときに実行してください')
    print('FW:', device.fw_version_major, device.fw_version_minor, device.fw_version_revision)
    print('Fibre Iq [A]:', [axis.motor.current_control.Iq_measured for axis in axes])

    # ポートを専有する。欠落時は例外で閉じ、遅延応答を次の軸の値として解釈しない。
    with serial.Serial(args.port, 115200, timeout=args.timeout,
                       write_timeout=args.timeout, exclusive=True) as port:
        port.reset_input_buffer()
        for request, widths in (
            (b'f 0\n', (2,)),
            (b'f 1\n', (2,)),
            (b'r ibus\n', (1,)),
            (b'r axis0.motor.current_control.Iq_measured\n', (1,)),
            (b'r axis1.motor.current_control.Iq_measured\n', (1,)),
        ):
            # FW 0.5.6では複数の応答が送信待ちで連結されるため、
            # Iqと高速フィードバックを同じホスト書き込みにまとめない。
            print(request.decode().strip(), query(port, request, widths, args.timeout))


if __name__ == '__main__':
    main()
