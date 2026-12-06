"""走行用サービスの停止後に、ODriveの両軸がIDLEであることを確認する。"""
import sys
import time


def confirm_idle(axes, idle):
    """非IDLEの軸にIDLEを要求し、両軸の実状態を最大3秒間確認する。"""
    for axis in axes:
        try:
            if axis.current_state != idle:
                axis.requested_state = idle
        except Exception as error:
            # 一方のUSB操作が失敗しても、もう一方にはIDLEを要求する。
            print('ODrive IDLE要求失敗: '+str(error), file=sys.stderr)
    deadline = time.monotonic() + 3.0
    while True:
        states = []
        for axis in axes:
            try:
                states.append(axis.current_state)
            except Exception as error:
                states.append(str(error))
        if all(state == idle for state in states):
            print('ODrive両軸のIDLEを確認しました', flush=True)
            return
        if time.monotonic() >= deadline:
            raise RuntimeError('ODrive両軸のIDLEを確認できません: '+str(states))
        time.sleep(0.1)


def main():
    """モーター制御を初期化せず、停止確認に必要なUSB操作だけを行う。"""
    try:
        import odrive
        from odrive.enums import AXIS_STATE_IDLE
        device = odrive.find_any(timeout=1)
        if device is None:
            raise RuntimeError('ODriveが見つかりません')
        confirm_idle((device.axis0, device.axis1), AXIS_STATE_IDLE)
    except Exception as error:
        print(str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
