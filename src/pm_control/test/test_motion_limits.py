"""実機へ接続せず、現行ソースの指令計算と制限状態の更新を検証する。

ROS/ODriveの初期化を避けるため対象メソッドをASTで抽出する。
motorの代替オブジェクトは指令を保存するだけで、通信や駆動を行わない。
"""

import ast
import math
import os
from pathlib import Path
import random
from types import SimpleNamespace

import pytest


class Twist:
    """指令計算で参照するTwistの2成分を保持する。"""
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0)
        self.angular = SimpleNamespace(z=0.0)


class Stamp:
    """制御周期を整数ナノ秒で再現する。"""
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, other):
        return Stamp(self.nanoseconds - other.nanoseconds)


def make_control(alpha=1.0, yaw_cap=1.0):
    """製品ソースを抽出し、YAMLと同じ寸法とメモリ内の出力先を設定する。"""
    source = Path(__file__).resolve().parents[1] / 'pm_control/vehicle_interface_node.py'
    cls = next(n for n in ast.parse(source.read_text()).body
               if isinstance(n, ast.ClassDef) and n.name == 'VehicleInterfaceNode')
    names = {'map_joy_twist_to_vehicle_twist', 'clamp', 'reset_motion_limits',
             'apply_motion_limits', 'motor_control', 'joy_state_callback', 'joy_speed_limit',
             'command_selector', 'cmd_vel_callback_joy', 'cmd_vel_callback', 'set_autonomy_enabled',
             'publish_selected_cmd_vel', 'startup_ready_callback',
             'startup_autonomy_allowed', 'startup_autonomy_ready_callback',
             'ascii_control_cycle'}
    body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    tree = ast.Module(body=[ast.ClassDef(name='Control', bases=[], keywords=[],
                                       body=body, decorator_list=[])], type_ignores=[])
    env = {'math': math, 'Twist': Twist}
    exec(compile(ast.fix_missing_locations(tree), str(source), 'exec'), env)
    a = env['Control']()
    a.max_linear_speed, a.min_turn_radius = 1.0, 0.7
    # 既存の差動駆動ケースは補正なしの既定値で再現する。
    a.skid_steer_yaw_efficiency = 1.0
    a.joy_normal_max_linear_speed = 1.0
    a.joy_turbo_max_linear_speed = 2.0
    a.autonomous_max_linear_speed = 1.0
    a.joy_turbo_button = 1
    a._joy_turbo_active = False
    a._joy_state_received_at = None
    a._autonomy_enabled = True
    a._startup_autonomy_ready_at = None
    a._joy_received_monotonic = None
    a.max_yaw_rate, a.max_yaw_accel = yaw_cap, alpha
    a.wheel_radius, a.tread_width, a.gear_ratio = 0.1016, 0.36, 10.0
    a.max_whl_rps = 4.0
    a.left_motor_sign, a.right_motor_sign = 1.0, -1.0
    a.joy_max_turn_angle_deg, a.joy_side_stop_angle_deg = 45.0, 80.0
    a.now_ns = 0
    # Joyの鮮度判定も同じ制御時刻で再現し、実時間への依存をなくす。
    env['time'] = SimpleNamespace(monotonic=lambda: a.now_ns * 1e-9)
    a.get_clock = lambda: SimpleNamespace(now=lambda: Stamp(a.now_ns))
    a.left_motor = SimpleNamespace(set_velocity=lambda value: setattr(a, 'left_sent', value))
    a.right_motor = SimpleNamespace(set_velocity=lambda value: setattr(a, 'right_sent', value))
    a.selected_cmd_vel_pub = SimpleNamespace(publish=lambda msg: setattr(a, 'selected', msg))
    a._selected_cmd_vel = Twist()
    a.odrive_connected = True
    a._ascii_feedback = None
    a.reset_motion_limits()
    return a


def test_manual_ready_does_not_allow_autonomy_without_localization():
    """手動準備が成立しても、自己位置の準備通知なしでは自律を許可しない。"""
    a = make_control()
    a.require_startup_ready = True
    a._startup_ready = True
    request = SimpleNamespace(data=True)
    assert not a.set_autonomy_enabled(request, SimpleNamespace()).success
    a.startup_autonomy_ready_callback(SimpleNamespace(data=True))
    assert a.set_autonomy_enabled(request, SimpleNamespace()).success
    a.now_ns = 3_100_000_000
    assert not a.set_autonomy_enabled(request, SimpleNamespace()).success


def test_joy_latches_autonomy_off_until_explicit_enable():
    """実機へ接続せず、ゼロJoy・期限切れ・再許可後の旧指令破棄を検証する。"""
    a = make_control()
    a.cmd_vel_callback(Twist())
    a.cmd_vel_callback_joy(Twist())
    assert not a._autonomy_enabled and a.last_cmd_vel is None
    a.now_ns = 1_000_000_000
    a.cmd_vel_callback(Twist())
    assert a.last_cmd_vel is None
    response = a.set_autonomy_enabled(SimpleNamespace(data=True), SimpleNamespace())
    assert response.success and a._autonomy_enabled and a.last_cmd_vel is None
    a.cmd_vel_callback(Twist())
    assert a.last_cmd_vel is not None
    a.cmd_vel_callback_joy(Twist())
    response = a.set_autonomy_enabled(SimpleNamespace(data=True), SimpleNamespace())
    assert not response.success and not a._autonomy_enabled


def test_selected_record_matches_limited_output_and_timeout_zero():
    """実車非接続で、制限後の記録と期限切れ停止を確認する。"""
    a = make_control()
    a.odrive_connected = False
    a.now_ns = 100_000_000
    command = Twist()
    command.linear.x = 2.0
    command.angular.z = 3.0
    a.motor_control(command, 1.0)
    a.publish_selected_cmd_vel()
    assert abs(a.selected.linear.x) <= 1.0
    a.motor_control(None)
    a.publish_selected_cmd_vel()
    assert a.selected.linear.x == 0.0 and a.selected.angular.z == 0.0


@pytest.mark.parametrize('dt,steps', [(0.01, 100), (0.04, 25), (0.1, 10)])
def test_command_rates_preserve_acceleration_bound_and_stop(dt, steps):
    """100/25/10 Hzで1秒間の加速と入力途絶時のゼロ出力を確認する。"""
    a = make_control()
    for _ in range(steps):
        v, w = drive(a, 1.0, 0.0, dt=dt)
        assert abs(w) < 1e-9
    assert v == pytest.approx(0.7, abs=1e-9)
    a.motor_control(None)
    a.publish_selected_cmd_vel()
    assert a.selected.linear.x == 0.0 and a.selected.angular.z == 0.0


def test_ascii_velocity_and_unsynchronized_stop():
    """左右の符号を保持し、再同期中の非ゼロ送信を抑止する。"""
    a = make_control()
    writes = []
    a._ascii_feedback = SimpleNamespace(
        valid=True, write_velocity=lambda left, right: writes.append((left, right)))
    drive(a, 1.0, 0.0)
    assert len(writes) == 1
    assert writes[0][0] > 0 and writes[0][1] == -writes[0][0]
    a._ascii_feedback.valid = False
    drive(a, 1.0, 0.0)
    assert len(writes) == 1
    a.motor_control(None)
    assert a.left_sent == a.right_sent == 0.0


@pytest.mark.parametrize('done_ms,late_ms,deadline_ms', [
    (15, 0, 20), (25, 0, 25), (10, 3, 22.5),
])
def test_ascii_resume_only_when_fixed_slot_is_missed(done_ms, late_ms, deadline_ms):
    """50 Hzの枠、超過後の即時再開、追いつき上限を確認する。"""
    a = make_control()
    a._ascii_schedule = 'resume_on_overrun'
    a._ascii_period_ns = 20_000_000
    a._ascii_grid_ns = 0
    a._timer = SimpleNamespace(timer_period_ns=0, reset=lambda: None)
    a.command_selector = lambda: None
    a.publish_motor_state = lambda: setattr(a, 'now_ns', round(done_ms * 1e6))
    a.now_ns = round(late_ms * 1e6)
    a.ascii_control_cycle.__func__.__globals__['time'].monotonic_ns = lambda: a.now_ns
    a.ascii_control_cycle()
    assert a._timer.timer_period_ns == max(1, round((deadline_ms - done_ms) * 1e6))


@pytest.mark.parametrize('rate', [10.0, 25.0])
def test_ros_command_timer_parameter_without_motor(monkeypatch, rate):
    """Foxyのnodeで起動時parameterがtimerへ反映されることを実機非接続で確認。"""
    if os.environ.get('ROS_DOMAIN_ID') != '213':
        pytest.skip('ROS_DOMAIN_ID=213で隔離して実行する')
    rclpy = pytest.importorskip('rclpy')
    from pm_control.vehicle_interface_node import VehicleInterfaceNode
    monkeypatch.setattr(VehicleInterfaceNode, 'connect_odrive', lambda self: None)
    rclpy.init(args=['--ros-args', '-p', 'motor_command_rate_hz:='+str(rate)])
    node = None
    try:
        node = VehicleInterfaceNode()
        assert node.motor_command_rate_hz == rate
        assert node._timer.timer_period_ns == pytest.approx(1e9/rate, abs=1)
        assert node._motor_state_timer.timer_period_ns == pytest.approx(1e9/30, abs=1)
    finally:
        if node:
            # USB代替を呼ばずROSリソースだけ破棄する。
            from rclpy.node import Node
            Node.destroy_node(node)
        rclpy.shutdown()


def test_ascii_ros_separate_command_timer_without_motor(monkeypatch):
    """ASCIIの指令とフィードバックを別周期で処理し、送信の重複を防ぐ。"""
    if os.environ.get('ROS_DOMAIN_ID') != '213':
        pytest.skip('ROS_DOMAIN_ID=213で隔離して実行する')
    rclpy = pytest.importorskip('rclpy')
    from rclpy.node import Node
    from pm_control.vehicle_interface_node import VehicleInterfaceNode
    monkeypatch.setattr(VehicleInterfaceNode, 'connect_odrive', lambda self: None)
    calls = []
    monkeypatch.setattr(VehicleInterfaceNode, 'command_selector', lambda self: calls.append('send'))
    monkeypatch.setattr(VehicleInterfaceNode, 'publish_motor_state', lambda self: calls.append('read'))
    rclpy.init(args=['--ros-args', '-p', 'motor_feedback_transport:=ascii',
                     '-p', 'motor_ascii_command_rate_hz:=30.0', '-p', 'motor_ascii_rate_hz:=50.0'])
    node = None
    try:
        node = VehicleInterfaceNode()
        assert node._ascii_command_timer.timer_period_ns == pytest.approx(1e9 / 30, abs=1)
        assert node._timer.timer_period_ns == pytest.approx(1e9 / 50, abs=1)
        node._timer.callback()
        node._ascii_command_timer.callback()
        assert calls == ['read', 'send']
    finally:
        if node:
            Node.destroy_node(node)
        rclpy.shutdown()


def drive(a, v, w, dt=0.04, speed_limit=None):
    """時刻を進めて速度指令を処理し、最終車輪指令の等価Twistを返す。"""
    a.now_ns += int(dt * 1e9)
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    a.motor_control(msg, speed_limit)
    circumference = 2 * math.pi * a.wheel_radius
    left = a.left_cmd_rps / a.gear_ratio * circumference
    right = a.right_cmd_rps / a.gear_ratio * circumference
    return (left + right) / 2, (right - left) / a.tread_width


def settle(a, v, w):
    """初期値に依存しない定常指令まで計算を進める。"""
    for _ in range(150):
        result = drive(a, v, w)
    return result


def test_reducing_turn_never_amplifies_speed():
    """元の9.6倍増幅を引き起こす入力履歴で共通上限を守る。"""
    a = make_control()
    settle(a, 1.0, 1.0 / 0.7)
    for _ in range(100):
        v, w = drive(a, 1.0, 0.1)
        assert 0.0 < v <= 1.0 + 1e-12
        assert abs(w) <= 1.0 + 1e-12


def test_straight_return_and_turn_reversal_do_not_stop():
    """前後方向が変わらない操舵変更ではゼロ速度を挟まない。"""
    for target in (0.0, -1.0 / 0.7):
        a = make_control()
        settle(a, 1.0, 1.0 / 0.7)
        for _ in range(60):
            previous = a.prev_yaw_rate_cmd
            v, w = drive(a, 1.0, target)
            assert v > 0.6
            assert abs(w - previous) <= 0.04 + 1e-12


@pytest.mark.parametrize('alpha', [0.5, 1.0, 2.0])
def test_linear_and_yaw_slew_use_yaw_accel(alpha):
    """yaw加速度パラメータが速度移行率とyaw移行率の両方に反映される。"""
    a = make_control(alpha=alpha)
    settle(a, 1.0, 0.0)
    previous_v = a.prev_linear_speed_cmd
    v, w = drive(a, 1.0, 1.0 / 0.7)
    assert previous_v - v == pytest.approx(alpha * 0.7 * 0.04)
    assert w == pytest.approx(alpha * 0.04)


@pytest.mark.parametrize('yaw_cap', [0.25, 0.5, 1.0, 2.0])
def test_steady_curvature_and_adaptive_speed(yaw_cap):
    """yaw上限を変更すると速度が適応し、最大旋回の定常半径を維持する。"""
    a = make_control(yaw_cap=yaw_cap)
    v, w = settle(a, 1.0, 1.0 / 0.7)
    expected = 1.0 / (1.0 + (1.0 / (0.7 * yaw_cap)) ** 4) ** 0.25
    assert v == pytest.approx(expected)
    assert v / w == pytest.approx(0.7)
    assert abs(w) <= yaw_cap


def test_stop_timeout_and_restart():
    """停止とタイムアウトで履歴をゼロにし、再開も設定した変化率を守る。"""
    a = make_control()
    settle(a, 1.0, 1.0)
    assert drive(a, 0.0, 1.0) == (0.0, 0.0)
    assert drive(a, 1.0, 0.0)[0] == pytest.approx(0.028)
    a.motor_control(None)
    assert a.prev_linear_speed_cmd == a.prev_yaw_rate_cmd == 0.0
    assert drive(a, 1.0, 0.0)[0] == pytest.approx(0.028)


def test_forward_reverse_crosses_zero():
    """前後反転は停止を優先し、逆方向への再開をゼロ履歴から行う。"""
    a = make_control()
    settle(a, 1.0, 0.0)
    assert drive(a, -1.0, 0.0) == (0.0, 0.0)
    assert drive(a, -1.0, 0.0)[0] == pytest.approx(-0.028)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
def test_invalid_input_stops(bad):
    """非有限入力をモータ指令へ渡さない。"""
    a = make_control()
    assert drive(a, bad, 0.0) == (0.0, 0.0)
    assert drive(a, 1.0, bad) == (0.0, 0.0)


def test_wheel_limit_state_and_sim_are_consistent():
    """厳しい車輪上限でも保持状態とsim出力が最終モータ指令に一致する。"""
    a = make_control(alpha=0.0)
    a.max_whl_rps = 0.5
    v, w = drive(a, 1.0, 1.0)
    assert max(abs(a.left_cmd_rps), abs(a.right_cmd_rps)) <= 5.0 + 1e-12
    assert a.prev_linear_speed_cmd == pytest.approx(v)
    assert a.prev_yaw_rate_cmd == pytest.approx(w)
    a.publish_selected_cmd_vel()
    assert a.selected.linear.x == pytest.approx(v)
    assert a.selected.angular.z == pytest.approx(w)


def test_randomized_transitions_preserve_hard_limits():
    """混在する手動相当・自律相当指令で速度/yaw/半径の絶対制約を確認する。"""
    a = make_control()
    rng = random.Random(2718)
    for _ in range(1500):
        v, w = drive(a, rng.uniform(-4, 4), rng.uniform(-6, 6))
        assert abs(v) <= 1.0 + 1e-12
        assert abs(w) <= 1.0 + 1e-12
        assert abs(w) <= abs(v) / 0.7 + 1e-12
        assert max(abs(a.left_cmd_rps), abs(a.right_cmd_rps)) <= 40 + 1e-12


def test_joystick_sign_stop_angle_and_turbo_cap():
    """元の操作方向・真横停止を保ち、turboや独立軸の最大値も速度上限で丸める。"""
    a = make_control()
    for x, y in [(1, 1), (1, -1), (-1, 1), (-1, -1), (2, 0)]:
        msg = Twist()
        msg.linear.x, msg.angular.z = x, y
        mapped = a.map_joy_twist_to_vehicle_twist(msg)
        assert abs(mapped.linear.x) <= 1.0
        assert mapped.linear.x * x > 0.0
        if y:
            assert mapped.angular.z * (x * y) > 0.0
    msg = Twist()
    msg.linear.x = math.cos(math.radians(81))
    msg.angular.z = math.sin(math.radians(81))
    mapped = a.map_joy_twist_to_vehicle_twist(msg)
    assert mapped.linear.x == mapped.angular.z == 0.0


def test_clock_pause_backward_and_long_delay():
    """時計の停止・巻き戻りは速度を増やさず、長い遅延でも最大0.1秒分だけ進める。"""
    a = make_control()
    assert drive(a, 1.0, 0.0, dt=0.0) == (0.0, 0.0)
    assert drive(a, 1.0, 0.0, dt=-0.04) == (0.0, 0.0)
    assert drive(a, 1.0, 0.0, dt=2.0)[0] == pytest.approx(0.07)


@pytest.mark.parametrize('turbo, magnitude, expected', [
    (False, 1.0, 1.0), (False, 2.0, 1.0), (True, 2.0, 2.0)])
def test_turbo_mode_has_separate_straight_speed(turbo, magnitude, expected):
    """直進の通常/Turboが別上限へ到達し、通常入力の過大値を丸める。"""
    a = make_control()
    a.max_linear_speed = 2.0
    msg = Twist()
    msg.linear.x = magnitude
    for _ in range(120):
        a.joy_state_callback(SimpleNamespace(buttons=[0, int(turbo)]))
        limit = a.joy_speed_limit()
        mapped = a.map_joy_twist_to_vehicle_twist(msg, limit)
        v, _ = drive(a, mapped.linear.x, mapped.angular.z, speed_limit=limit)
    assert v == pytest.approx(expected)


def test_normal_diagonal_is_not_turbo():
    """Twistのノルムが1を超えても明示的なボタンなしで通常上限を超えない。"""
    a = make_control()
    a.max_linear_speed = 2.0
    msg = Twist()
    msg.linear.x, msg.angular.z = 1.0, 0.4
    mapped = a.map_joy_twist_to_vehicle_twist(msg, a.joy_speed_limit())
    assert mapped.linear.x == 1.0


def test_turbo_release_stale_and_missing_button_fall_back():
    """Turbo解除・古いJoy・欠損/無効ボタンで通常上限へ戻す。"""
    a = make_control()
    a.max_linear_speed = 2.0
    assert a.joy_speed_limit() == 1.0
    a.joy_state_callback(SimpleNamespace(buttons=[0, 1]))
    assert a.joy_speed_limit() == 2.0
    a.now_ns += 300_000_000
    assert a.joy_speed_limit() == 1.0
    for buttons in ([0, 0], []):
        a.joy_state_callback(SimpleNamespace(buttons=buttons))
        assert a.joy_speed_limit() == 1.0
    a.joy_turbo_button = -1
    a.joy_state_callback(SimpleNamespace(buttons=[1, 1]))
    assert a.joy_speed_limit() == 1.0


def test_turbo_release_caps_previous_fast_command():
    """解除直後に、速度ランプや残ったTurboのTwistより通常上限を優先する。"""
    a = make_control()
    a.max_linear_speed = 2.0
    for _ in range(100):
        drive(a, 2.0, 0.0, speed_limit=2.0)
    assert a.prev_linear_speed_cmd == 2.0
    v, _ = drive(a, 2.0, 0.0, speed_limit=1.0)
    assert v == 1.0


def test_autonomous_speed_remains_normal_when_turbo_ceiling_increases():
    """共通上限2 m/sでも自律指令の選択では従来の1 m/sを維持する。"""
    a = make_control()
    a.max_linear_speed = 2.0
    a._emergency_stop_active = False
    a._drive_armed = True
    a.last_cmd_vel_joy = None
    a.last_cmd_vel_time = Stamp(0)
    a.last_cmd_vel = Twist()
    a.last_cmd_vel.linear.x = 2.0
    captured = []
    a.motor_control = lambda cmd, limit: captured.append((cmd, limit))
    a.command_selector()
    assert captured == [(a.last_cmd_vel, 1.0)]


def test_selector_rechecks_turbo_state_for_cached_twist():
    """最新Joyで変換をやり直し、同じTwistの保持中にもTurbo解除を反映する。"""
    a = make_control()
    a.max_linear_speed = 2.0
    a._emergency_stop_active = False
    a._drive_armed = True
    a.last_cmd_vel = None
    msg = Twist()
    msg.linear.x = 2.0
    a.cmd_vel_callback_joy(msg)
    captured = []
    a.motor_control = lambda cmd, limit: captured.append((cmd.linear.x, limit))
    a.joy_state_callback(SimpleNamespace(buttons=[0, 1]))
    a.command_selector()
    a.joy_state_callback(SimpleNamespace(buttons=[0, 0]))
    a.command_selector()
    assert captured == [(2.0, 2.0), (1.0, 1.0)]


def test_startup_gate_blocks_activation_and_discards_old_neutral():
    """接続済みでも初期化待ち中に励磁せず、許可後の新しい中立だけで許可する。"""
    a = make_control()
    a.get_logger = lambda: SimpleNamespace(info=lambda message: None,
                                          error=lambda message: pytest.fail(message))
    a.require_startup_ready = True
    a._startup_ready = False
    a._startup_ready_at = None
    a._startup_stop_pending = False
    a._drive_armed = False
    a._emergency_stop_active = False
    a.odrive_connected = True
    a._connected_at = 0.
    a._neutral_received_at = 0.
    activated = []
    a.left_motor.activate = lambda: activated.append('left')
    a.right_motor.activate = lambda: activated.append('right')
    a.command_selector()
    assert activated == [] and a._neutral_received_at is None
    a.startup_ready_callback(SimpleNamespace(data=True))
    a.command_selector()
    assert activated == []
    a.cmd_vel_callback_joy(Twist())
    a.command_selector()
    assert activated == ['left', 'right'] and a._drive_armed


def test_startup_heartbeat_loss_stops_and_revokes_autonomy():
    """古い許可messageや記録監視停止を無期限に許可として保持しない。"""
    a = make_control()
    a.require_startup_ready = True
    a._startup_ready = True
    a._startup_ready_at = 0.
    a._startup_stop_pending = False
    a._drive_armed = True
    a._neutral_received_at = 0.
    a.now_ns = 4000000000
    stopped = []
    a.stop_motors = lambda: stopped.append(True) or True
    a.command_selector()
    assert stopped == [True]
    assert not a._drive_armed and not a._autonomy_enabled
    assert a._neutral_received_at is None
