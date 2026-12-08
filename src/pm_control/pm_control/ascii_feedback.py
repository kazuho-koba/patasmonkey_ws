"""ODrive v3.6のCDCから順序付きの計測値を読み取る。"""

import math
import os
import secrets
import select
import time


class AsciiFeedback:
    """一度に一組だけ要求し、応答異常の後は再同期まで計測しない。"""

    def __init__(self, port, axes, timeout_sec=0.02):
        if tuple(sorted(axes)) != (0, 1):
            raise ValueError('ASCII計測にはaxis0とaxis1が必要です')
        self.port = port
        self.axes = axes
        self.timeout_sec = timeout_sec
        self.valid = False
        self.position_pair_safe = False
        self.voltage = None
        self.voltage_at = None
        self._pending = bytearray()

    def _write(self, request):
        if self.port.write(request) != len(request):
            raise OSError('ASCII要求の一部しか送信できませんでした')

    def _line(self, deadline):
        fd = self.port.fileno()
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('ASCII応答の期限を超過しました')
            newline = self._pending.find(b'\n', 0, 63)
            if newline >= 0:
                line = bytes(self._pending[:newline + 1])
                del self._pending[:newline + 1]
                return line
            if len(self._pending) >= 63:
                raise ValueError('ASCII応答行が長すぎます')
            # CDCに届いた分をまとめて取得し、次の行に属するデータを保持する。
            if not select.select([fd], [], [], remaining)[0]:
                raise TimeoutError('ASCII応答の期限を超過しました')
            chunk = os.read(fd, 128)
            if not chunk:
                raise OSError('ASCII接続からデータを読み取れません')
            self._pending.extend(chunk)

    def synchronize(self):
        """読取り専用の識別子まで古い受信データを捨てる。

        同じポートの再同期では、直近の正常な電圧と取得時刻を保持する。
        """
        self.valid = False
        marker = secrets.randbelow(1000000000) + 1000000000
        expected = f'invalid motor {marker}'.encode()
        self._pending.clear()
        self.port.reset_input_buffer()
        self._write(f'\nf {marker}\n'.encode())
        deadline = time.monotonic() + self.timeout_sec
        while self._line(deadline).strip() != expected:
            pass
        if self._pending or self.port.in_waiting:
            raise ValueError('再同期後に想定外のASCII応答があります')
        self.position_pair_safe = False
        self.valid = True

    def _group(self, commands, widths):
        self._write(b''.join(commands))
        deadline = time.monotonic() + self.timeout_sec
        rows = []
        size = 0
        for width in widths:
            line = self._line(deadline)
            size += len(line)
            values = tuple(map(float, line.split()))
            if len(values) != width or not all(map(math.isfinite, values)):
                raise ValueError('ASCII応答の成分数または値が不正です')
            rows.append(values)
        if size >= 64 or self._pending or self.port.in_waiting:
            raise ValueError('ASCII応答が長すぎるか、想定外のデータがあります')
        return rows

    def write_velocity(self, left_rps, right_rps):
        """モーター座標系の左右速度 [turn/s] をCDCへ一括送信する。

        プロパティ書き込みに成功応答はない。制御モードとwatchdogは変更せず、
        不正応答の検出は直後のフィードバック取得に委ねる。
        """
        if not self.valid:
            raise OSError('速度送信前にASCII計測の再同期が必要です')
        if not (math.isfinite(left_rps) and math.isfinite(right_rps)):
            raise ValueError('モーター速度指令は有限値が必要です')
        self._write(
            f'w axis{self.axes[0]}.controller.input_vel {left_rps:.9g}\n'
            f'w axis{self.axes[1]}.controller.input_vel {right_rps:.9g}\n'.encode()
        )

    def read(self, clock_ns):
        """位置の取得時刻と計測一式を返し、成功後にだけ電圧を保持する。"""
        if not self.valid:
            raise RuntimeError('ASCII計測の再同期が必要です')
        self.valid = False
        positions = [f'f {axis}\n'.encode() for axis in self.axes]
        start = clock_ns()
        if self.position_pair_safe:
            ends = self._group(positions, (2, 2))
        else:
            ends = [self._group((command,), (2,))[0] for command in positions]
        stamp = (start + clock_ns()) // 2
        # %f表示の桁数が増える範囲では、位置・速度の応答を軸ごとに受け取る。
        safe_pair = all(abs(value) < 90000 for pair in ends for value in pair)

        now = time.monotonic()
        refresh = self.voltage_at is None or now - self.voltage_at >= 1.0
        commands = [b'r ibus\n'] + [
            f'r axis{axis}.motor.current_control.Iq_measured\n'.encode()
            for axis in self.axes]
        if refresh:
            commands.append(b'r vbus_voltage\n')
        current = [row[0] for row in self._group(commands, (1,) * len(commands))]
        if refresh:
            self.voltage, self.voltage_at = current[3], now
        self.position_pair_safe = safe_pair
        self.valid = True
        return stamp, ends, current[:3], self.voltage
