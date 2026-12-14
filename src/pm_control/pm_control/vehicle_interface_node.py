import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from rclpy.qos import qos_profile_sensor_data
from rclpy.expand_topic_name import expand_topic_name
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from rcl_interfaces.msg import ParameterDescriptor
from pm_msgs.msg import MotorState
from rclpy.time import Time
from .odrive_controller import MotorController
from .ascii_feedback import AsciiFeedback
from .motor_polling import FeedbackCache, PollingTiming
import math
import sys
import json
import time


class VehicleInterfaceNode(Node):
    def __init__(self):
        super().__init__(
            "vehicle_interface_node",
        )  # register the node

        # パラメータ宣言（launchから上書き可）
        self.declare_parameter("wheel_radius", 0.1)
        self.declare_parameter("tread_width", 0.36)
        self.declare_parameter("gear_ratio", 10.0)
        self.declare_parameter("max_whl_rps", 4.0)
        self.declare_parameter("max_linear_speed", 1.0)  # 全モードの絶対速度上限 [m/s]
        self.declare_parameter("joy_normal_max_linear_speed", 1.0)
        self.declare_parameter("joy_turbo_max_linear_speed", 2.0)
        self.declare_parameter("autonomous_max_linear_speed", 1.0)
        # Fibreの指令送信とフィードバック取得は別周期で動作する。
        self.declare_parameter('motor_command_rate_hz', 10.0, ParameterDescriptor(read_only=True))
        self.motor_command_rate_hz = float(self.get_parameter('motor_command_rate_hz').value)
        # 0.1秒の加速度dt上限と0.3秒の指令期限を保てる範囲に限定する。
        if not math.isfinite(self.motor_command_rate_hz) or not 10.0 <= self.motor_command_rate_hz <= 25.0:
            raise ValueError('motor_command_rate_hzは10〜25 Hzの有限値が必要です')
        self.declare_parameter("joy_state_topic", "/pm/joy")
        self.declare_parameter("joy_turbo_button", 1)

        self.declare_parameter("odrv_usb_port", "/dev/ttyACM0")
        self.declare_parameter("odrv_baud_rate", 115200)

        self.declare_parameter("mtr_axis_l", 0)
        self.declare_parameter("mtr_axis_r", 1)

        self.declare_parameter("cmd_vel_topic", "/cmd_vel_autonomy")
        self.declare_parameter("cmd_vel_joy_topic", "/cmd_vel_joy")
        self.declare_parameter("motor_state_topic", "/motor_state")
        self.declare_parameter("emergency_stop_topic", "/emergency_stop")

        self.declare_parameter("vel_ramp_rate", 15.0)
        self.declare_parameter("pos_gain", 30.0)
        self.declare_parameter("vel_gain", 0.225)
        self.declare_parameter("vel_integrator_gain", 0.75)
        self.declare_parameter("vel_integrator_limit", 2.0)

        self.declare_parameter("left_motor_sign", 1.0)
        self.declare_parameter("right_motor_sign", -1.0)

        # ------------------------
        # 車両旋回制約
        # ------------------------
        self.declare_parameter("min_turn_radius", 0.75)  # [m]
        self.declare_parameter("max_yaw_rate", 0.5)  # [rad/s]
        self.declare_parameter("max_yaw_accel", 0.5)  # [rad/s^2]
        self.declare_parameter("skid_steer_yaw_efficiency", 1.0)

        # joy入力の角度解釈
        self.declare_parameter("joy_max_turn_angle_deg", 45.0)  # [deg]
        self.declare_parameter("joy_side_stop_angle_deg", 80.0)  # [deg]

        # パラメータ取得
        self.wheel_radius = (
            self.get_parameter("wheel_radius").get_parameter_value().double_value
        )
        self.tread_width = (
            self.get_parameter("tread_width").get_parameter_value().double_value
        )
        self.gear_ratio = (
            self.get_parameter("gear_ratio").get_parameter_value().double_value
        )
        self.max_whl_rps = (
            self.get_parameter("max_whl_rps").get_parameter_value().double_value
        )

        self.odrv_usb_port = (
            self.get_parameter("odrv_usb_port").get_parameter_value().string_value
        )
        self.odrv_baud_rate = (
            self.get_parameter("odrv_baud_rate").get_parameter_value().integer_value
        )

        self.mtr_axis_l = (
            self.get_parameter("mtr_axis_l").get_parameter_value().integer_value
        )
        self.mtr_axis_r = (
            self.get_parameter("mtr_axis_r").get_parameter_value().integer_value
        )

        self.cmd_vel_topic = (
            self.get_parameter("cmd_vel_topic").get_parameter_value().string_value
        )
        self.cmd_vel_joy_topic = (
            self.get_parameter("cmd_vel_joy_topic").get_parameter_value().string_value
        )
        # 記録用出力を自律入力へ戻す設定は、指令の自己循環を生むため拒否する。
        output_topic = expand_topic_name('/cmd_vel', self.get_name(), self.get_namespace())
        if any(expand_topic_name(topic, self.get_name(), self.get_namespace()) == output_topic
               for topic in (self.cmd_vel_topic, self.cmd_vel_joy_topic)):
            raise ValueError('入力topicに記録用出力 /cmd_vel を指定できません')
        # publisher/subscriberの実際の解決名でもremap後の衝突を検査する。
        self.selected_cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # 記録・Simulator向け出力は指令送信周期と独立して10 Hzで最新値を送る。
        self._selected_cmd_vel = Twist()
        self.create_timer(0.1, self.publish_selected_cmd_vel)
        self.motor_state_topic = (
            self.get_parameter("motor_state_topic").get_parameter_value().string_value
        )
        self.emergency_stop_topic = (
            self.get_parameter("emergency_stop_topic")
            .get_parameter_value()
            .string_value
        )

        self.vel_ramp_rate = (
            self.get_parameter("vel_ramp_rate").get_parameter_value().double_value
        )
        self.pos_gain = (
            self.get_parameter("pos_gain").get_parameter_value().double_value
        )
        self.vel_gain = (
            self.get_parameter("vel_gain").get_parameter_value().double_value
        )
        self.vel_integrator_gain = (
            self.get_parameter("vel_integrator_gain").get_parameter_value().double_value
        )
        self.vel_integrator_limit = (
            self.get_parameter("vel_integrator_limit")
            .get_parameter_value()
            .double_value
        )

        self.left_motor_sign = (
            self.get_parameter("left_motor_sign").get_parameter_value().double_value
        )
        self.right_motor_sign = (
            self.get_parameter("right_motor_sign").get_parameter_value().double_value
        )

        self.min_turn_radius = (
            self.get_parameter("min_turn_radius").get_parameter_value().double_value
        )
        self.max_yaw_rate = (
            self.get_parameter("max_yaw_rate").get_parameter_value().double_value
        )
        self.max_yaw_accel = (
            self.get_parameter("max_yaw_accel").get_parameter_value().double_value
        )

        self.joy_max_turn_angle_deg = (
            self.get_parameter("joy_max_turn_angle_deg")
            .get_parameter_value()
            .double_value
        )
        self.joy_side_stop_angle_deg = (
            self.get_parameter("joy_side_stop_angle_deg")
            .get_parameter_value()
            .double_value
        )

        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        self.skid_steer_yaw_efficiency = float(
            self.get_parameter("skid_steer_yaw_efficiency").value)
        if not (math.isfinite(self.skid_steer_yaw_efficiency)
                and 0.0 < self.skid_steer_yaw_efficiency <= 1.0):
            raise ValueError("skid_steer_yaw_efficiency must be finite and in (0, 1]")
        self.joy_normal_max_linear_speed = float(
            self.get_parameter("joy_normal_max_linear_speed").value)
        self.joy_turbo_max_linear_speed = float(
            self.get_parameter("joy_turbo_max_linear_speed").value)
        self.autonomous_max_linear_speed = float(
            self.get_parameter("autonomous_max_linear_speed").value)
        self.joy_state_topic = str(self.get_parameter("joy_state_topic").value)
        self.joy_turbo_button = int(self.get_parameter("joy_turbo_button").value)
        self._joy_turbo_active = False
        self._joy_state_received_at = None
        # 不正な寸法・閾値を接続前に拒否し、ゼロ除算を避ける。
        positive = (self.wheel_radius, self.tread_width, self.gear_ratio,
                    self.max_whl_rps, self.max_linear_speed, self.min_turn_radius,
                    self.joy_normal_max_linear_speed, self.joy_turbo_max_linear_speed,
                    self.autonomous_max_linear_speed)
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("Vehicle geometry and speed limits must be finite and positive")
        if self.min_turn_radius <= self.tread_width / 2.0:
            raise ValueError("min_turn_radius must exceed tread_width / 2")
        if any(not math.isfinite(value) or value < 0.0
               for value in (self.max_yaw_rate, self.max_yaw_accel)):
            raise ValueError("Yaw limits must be finite and nonnegative")
        if not (0.0 < self.joy_max_turn_angle_deg
                < self.joy_side_stop_angle_deg <= 90.0):
            raise ValueError("Joystick angles must satisfy 0 < turn < stop <= 90")

        # display the set parameters
        self.print_parameters()

        # 走行用launchだけが中立インターロックを使用する。Core起動では本nodeを起動しない。
        self.declare_parameter('require_neutral_on_start', False)
        # boot用launchだけが有効化する。旧単体起動の公開動作は維持する。
        self.declare_parameter('require_startup_ready', False)
        self.require_startup_ready = bool(self.get_parameter('require_startup_ready').value)
        self._startup_ready = False
        self._startup_ready_at = None
        self._startup_stop_pending = False
        self.create_subscription(Bool, '/pm/startup/ready', self.startup_ready_callback, 10)
        self._startup_autonomy_ready_at = None
        self.create_subscription(Bool, '/pm/startup/autonomy_ready', self.startup_autonomy_ready_callback, 10)
        self.declare_parameter('vehicle_status_topic', '/pm/vehicle/status')
        # 実状態の追加USB読み取りは受入試験用。通常運用の負荷は変えない。
        self.declare_parameter('motor_state_diagnostics', False)
        # 位置は常に30Hzで実測。速度・電流だけ低頻度化でき、既定30Hzは従来動作。
        self.declare_parameter('motor_feedback_hz', 30.0)
        self.declare_parameter('motor_polling_timing_csv', '')
        self.declare_parameter('motor_feedback_transport', 'fibre',
                               ParameterDescriptor(read_only=True))
        self.declare_parameter('motor_ascii_rate_hz', 100.0,
                               ParameterDescriptor(read_only=True))
        self.declare_parameter('motor_ascii_command_rate_hz', 0.0,
                               ParameterDescriptor(read_only=True))
        self.declare_parameter('motor_ascii_schedule', 'fixed',
                               ParameterDescriptor(read_only=True))
        self._feedback_transport = self.get_parameter('motor_feedback_transport').value
        if self._feedback_transport not in ('fibre', 'ascii'):
            raise ValueError('motor_feedback_transportはfibreまたはasciiを指定してください')
        self._ascii_rate_hz = float(self.get_parameter('motor_ascii_rate_hz').value)
        if not math.isfinite(self._ascii_rate_hz) or not 10.0 <= self._ascii_rate_hz <= 100.0:
            raise ValueError('motor_ascii_rate_hzは10〜100 Hzの有限値が必要です')
        ascii_command_rate_hz = self.get_parameter('motor_ascii_command_rate_hz').value
        if ascii_command_rate_hz != 0.0 and not 10.0 <= ascii_command_rate_hz <= 100.0:
            raise ValueError('motor_ascii_command_rate_hzは0または10〜100 Hzを指定してください')
        self._ascii_schedule = self.get_parameter('motor_ascii_schedule').value
        if self._ascii_schedule not in ('fixed', 'resume_on_overrun'):
            raise ValueError('motor_ascii_scheduleはfixedまたはresume_on_overrunを指定してください')
        self._ascii_feedback = None
        self._ascii_fault = False
        self._ascii_missed_cycles = 0
        self._feedback_cache = FeedbackCache(float(self.get_parameter('motor_feedback_hz').value))
        timing_path = str(self.get_parameter('motor_polling_timing_csv').value)
        self._polling_timing = PollingTiming(timing_path) if timing_path else None
        self.require_neutral = (bool(self.get_parameter('require_neutral_on_start').value)
                                or self.require_startup_ready)
        self._drive_armed = not self.require_neutral
        self._emergency_stop_active = False
        self._neutral_received_at = None
        # 再起動後も自動再開しない。GUI等から明示的に許可されるまで自律指令を遮断。
        self._autonomy_enabled = False
        self._joy_received_monotonic = None
        self.create_service(SetBool, '/pm/vehicle/set_autonomy_enabled', self.set_autonomy_enabled)
        self._connected_at = None
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('vehicle_status_topic').value), 10)
        self.create_timer(0.5, self.publish_vehicle_status)

        # connect to odrive
        self.left_motor = None
        self.right_motor = None
        self.odrive_connected = False
        self.reconnect_in_progress = False

        self.reset_motion_limits()
        self.connect_odrive()
        self._reconnect_timer = self.create_timer(1.0, self.try_reconnect_odrive)

        # self.left_motor.get_velocity()

        # param definition related to subscriptions
        self.last_cmd_vel = None
        self.last_cmd_vel_time = None
        self.last_cmd_vel_joy = None
        self.last_cmd_vel_joy_time = None

        # Twistだけでは通常の斜め入力とTurboを区別できないため、既存Joyのボタンを監視する。
        # sensor QoSはbest_effort/reliable双方のJoy publisherから受信できる。
        self.create_subscription(Joy, self.joy_state_topic,
                                 self.joy_state_callback, qos_profile_sensor_data)
        # subscriber config
        autonomy_sub = self.create_subscription(Twist, self.cmd_vel_topic, self.cmd_vel_callback, 10)
        joy_sub = self.create_subscription(
            Twist, self.cmd_vel_joy_topic, self.cmd_vel_callback_joy, 10
        )
        if self.selected_cmd_vel_pub.topic_name in (autonomy_sub.topic_name, joy_sub.topic_name):
            raise ValueError('remap後の入力topicと記録用出力が衝突しています')
        self.create_subscription(
            Bool, self.emergency_stop_topic, self.emergency_stop_callback, 10
        )

        # ------------------------
        # other params
        # ------------------------
        # self.current_vel_left = 0.0
        # self.last_vel_left = 0.0
        # self.current_vel_right = 0.0
        # self.last_vel_right = 0.0
        # self.accumerated_ver_err_left = 0.0
        # self.accumerated_ver_err_right = 0.0

        # ASCIIの送信周期が0なら従来どおり読み取りと同じ周期で送る。個別に設定した場合も、
        # 同じexecutorで各コールバックを直列に処理し、USB接続を同時に使わない。
        if self._feedback_transport == 'ascii':
            self._ascii_period_ns = round(1e9 / self._ascii_rate_hz)
            steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
            separate_command = ascii_command_rate_hz > 0.0
            self._timer = self.create_timer(
                self._ascii_period_ns / 1e9,
                lambda: self.ascii_control_cycle(send_command=not separate_command),
                clock=steady_clock)
            if separate_command:
                self._ascii_command_timer = self.create_timer(
                    1.0 / ascii_command_rate_hz, self.command_selector, clock=steady_clock)
            self._ascii_grid_ns = time.monotonic_ns() + self._timer.time_until_next_call()
            self._motor_state_timer = None
        else:
            self._timer = self.create_timer(1.0 / self.motor_command_rate_hz, self.command_selector)
            self._motor_state_timer = self.create_timer(1.0 / 30.0, self.publish_motor_state)

        # vbus_voltageは変化が遅いため、ODriveからは1 Hzでのみ再取得する。
        # MotorStateには直近に取得した電圧を載せる。
        self._vbus_voltage = 0.0
        self._last_vbus_update_time = None
        self._vbus_update_period_sec = 1.0

        # publihser config
        self.motor_state_pub = self.create_publisher(
            MotorState, self.motor_state_topic, 10
        )

    def connect_odrive(self):
        """Connect/Re-Connect to ODrive and initialize both motors."""
        try:
            self._feedback_cache.reset()
            if self._feedback_transport == 'ascii':
                import serial
                port = serial.Serial(self.odrv_usb_port, self.odrv_baud_rate,
                                     write_timeout=0.02, exclusive=True)
                try:
                    self._ascii_feedback = AsciiFeedback(
                        port, (self.mtr_axis_l, self.mtr_axis_r))
                    self._ascii_feedback.synchronize()
                    self._ascii_missed_cycles = 0
                except Exception:
                    port.close()
                    self._ascii_feedback = None
                    raise
            self._drive_armed = not self.require_neutral and not self._emergency_stop_active
            self._neutral_received_at = None
            self.get_logger().info("connecting to ODrive...")
            self.left_motor = MotorController(
                self.mtr_axis_l,
                vel_ramp_rate=self.vel_ramp_rate,
                pos_gain=self.pos_gain,
                vel_gain=self.vel_gain,
                vel_integrator_gain=self.vel_integrator_gain,
                vel_integrator_limit=self.vel_integrator_limit,
                activate=not self.require_neutral and not self._emergency_stop_active,
            )

            self.right_motor = MotorController(
                self.mtr_axis_r,
                vel_ramp_rate=self.vel_ramp_rate,
                pos_gain=self.pos_gain,
                vel_gain=self.vel_gain,
                vel_integrator_gain=self.vel_integrator_gain,
                vel_integrator_limit=self.vel_integrator_limit,
                activate=not self.require_neutral and not self._emergency_stop_active,
            )

            self.left_cmd_rps = 0.0  # モータ指令値をpublishするために値を保存しておく変数（左）
            self.right_cmd_rps = 0.0  # モータ指令値をpublishするために値を保存しておく変数（右）
            self.reset_motion_limits()
            self.odrive_connected = True
            self._connected_at = time.monotonic()
            self.reconnect_in_progress = False

            # 再接続後の最初のMotorState publishでvbusを即時再取得する
            self._last_vbus_update_time = None

            self.get_logger().info("ODrive connected and initialized!")

        except Exception as e:
            self._close_ascii_feedback()
            # 右軸の接続失敗時にも先に接続した左軸をIDLEへ戻す。
            self.stop_motors()
            self.left_motor = None
            self.right_motor = None
            self.odrive_connected = False
            self.reconnect_in_progress = False
            self.get_logger().warn(f"ODrive connection failed: {e}")

    def cmd_vel_callback(self, msg):
        """許可中だけ自律入力の速度[m/s, rad/s]と受信時刻を保存する。"""
        if not self._autonomy_enabled:
            return
        self.last_cmd_vel = msg  # keep /cmd_vel_msg
        self.last_cmd_vel_time = (
            self.get_clock().now()
        )  # log the time when the msg received

    def cmd_vel_callback_joy(self, msg):
        """
        callback function when /cmd_vel_joy from gamepad has been received.
        joy_teleop由来の生Twistと鮮度を保存し、中立インターロックを更新する。
        """
        # 車両変換後のゼロは真横入力でも発生するため、生Twistの中立だけを使う。
        values = (float(msg.linear.x), float(msg.angular.z))
        # ゼロを含む全Joy Twistを手動介入として扱う。消えた後も自律許可を復帰しない。
        self._joy_received_monotonic = time.monotonic()
        self._autonomy_enabled = False
        self.last_cmd_vel = None
        self.last_cmd_vel_time = None
        if all(math.isfinite(v) and abs(v) < 1e-6 for v in values):
            self._neutral_received_at = time.monotonic()
        else:
            self._neutral_received_at = None
        # 元のTwistを保持し、制御周期ごとに最新のボタン状態で変換する。
        # ボタンを離した後も古いTurbo変換済み指令が残ることを避ける。
        self.last_cmd_vel_joy = msg
        self.last_cmd_vel_joy_time = self.get_clock().now()

    def set_autonomy_enabled(self, request, response):
        """明示許可と旧指令破棄。新しいJoyが届いている間は再開を拒否する。"""
        if request.data and not self.startup_autonomy_allowed():
            response.success = False
            response.message = '自律走行に必要な自己位置と記録の準備を待っています'
            return response
        if request.data and self._joy_received_monotonic is not None and time.monotonic() - self._joy_received_monotonic < 0.3:
            response.success = False
            response.message = 'Joy指令が継続中のため自律走行を許可できません'
            return response
        self._autonomy_enabled = bool(request.data)
        self.last_cmd_vel = None
        self.last_cmd_vel_time = None
        response.success = True
        response.message = '自律指令を許可しました' if request.data else '自律指令を無効化しました'
        return response

    def joy_state_callback(self, msg):
        """既存JoyのTurboボタンと受信時刻を保持する。欠損・無効番号は通常扱い。"""
        index = self.joy_turbo_button
        self._joy_turbo_active = (
            0 <= index < len(msg.buttons) and bool(msg.buttons[index]))
        self._joy_state_received_at = time.monotonic()

    def joy_speed_limit(self):
        """直近0.3秒の明示的なTurbo入力だけで高速側を許可する。"""
        received = self._joy_state_received_at
        if (self._joy_turbo_active and received is not None
                and 0.0 <= time.monotonic() - received < 0.3):
            return min(self.max_linear_speed, self.joy_turbo_max_linear_speed)
        return min(self.max_linear_speed, self.joy_normal_max_linear_speed)

    def map_joy_twist_to_vehicle_twist(self, msg, speed_limit=None):
        """
        joy_teleop由来のTwistを、車両的なTwistに変換する。

        前提:
        msg.linear.x  : 前後スティック入力相当
        msg.angular.z : 左右スティック入力相当

        挙動:
        - 正面/背面方向: 直進/後退
        - 斜め方向: 曲がりながら前進/後退
        - joy_max_turn_angle_deg で最大旋回強度に到達
        - joy_max_turn_angle_deg〜joy_side_stop_angle_deg では同じ最大旋回動作を維持
        - joy_side_stop_angle_deg以上、つまりほぼ真横入力では停止
        - 後退時は、スティックを倒した方向へ車体が進むようにyaw符号が自然に反転する
        """
        out = Twist()

        x = float(msg.linear.x)
        y = float(msg.angular.z)

        eps = 1e-6
        # 入力の異常値は停止扱いとし、通常・turbo・斜め入力を共通速度上限内に収める。
        if not (math.isfinite(x) and math.isfinite(y)):
            return out
        # modeごとの上限でノルムを丸め、通常の斜め入力をTurboと誤判定しない。
        if speed_limit is None:
            speed_limit = self.joy_normal_max_linear_speed
        r = min(math.hypot(x, y), speed_limit, self.max_linear_speed)

        # joy_teleop側でdeadzoneを処理する前提。
        # ここでは数値誤差レベルのみ停止扱いにする。
        if r < eps:
            return out

        # phi: 前後軸から見たスティック角度 [rad]
        phi = math.atan2(abs(y), abs(x))

        max_turn_angle = math.radians(self.joy_max_turn_angle_deg)
        side_stop_angle = math.radians(self.joy_side_stop_angle_deg)

        # ほぼ真横なら停止
        if phi >= side_stop_angle:
            return out

        # 前後方向がほぼゼロの場合も停止
        if abs(x) < eps:
            return out

        # ------------------------
        # 旋回強度
        # ------------------------
        # phi=0deg                  -> 0
        # phi=joy_max_turn_angle_deg -> 1
        # それ以上                 -> 1で飽和
        turn_strength = math.tan(phi) / max(math.tan(max_turn_angle), eps)
        turn_strength = self.clamp(turn_strength, 0.0, 1.0)

        # ------------------------
        # 速度指令
        # ------------------------
        # この段階では倒し量から希望速度を作る。旋回時の減速と時間方向の平滑化は
        # apply_motion_limitsでyaw制約と曲率から計算し、手動・自律指令へ共通適用する。
        direction = 1.0 if x > 0.0 else -1.0
        v = direction * r

        # ------------------------
        # 曲率
        # ------------------------
        # y>0: 左旋回, y<0: 右旋回。
        # omega = v * curvature とすることで、
        # 後退時にはyaw rateの符号が自然に反転する。
        turn_sign = 1.0 if y > 0.0 else -1.0
        curvature = turn_sign * turn_strength / max(self.min_turn_radius, eps)

        omega = v * curvature

        out.linear.x = v
        out.angular.z = omega

        return out

    def clamp(self, value, min_value, max_value):
        return max(min(value, max_value), min_value)

    def startup_ready_callback(self, msg):
        """初期化待ちに受けた古い中立を許可後に流用しない。許可は3秒で失効する。"""
        if bool(msg.data) != self._startup_ready:
            self._neutral_received_at = None
        self._startup_ready = bool(msg.data)
        self._startup_ready_at = time.monotonic()

    def startup_autonomy_ready_callback(self, msg):
        """自己位置初期化を含む自律走行の準備通知だけを保持する。"""
        self._startup_autonomy_ready_at = time.monotonic() if msg.data else None

    def startup_autonomy_allowed(self):
        """実機の起動監視を使う場合は、3秒以内の自律走行準備通知を要求する。"""
        if not getattr(self, 'require_startup_ready', False):
            return True
        stamp = self._startup_autonomy_ready_at
        return stamp is not None and time.monotonic() - stamp <= 3.0

    def command_selector(self):
        """check which command should be prioritized, from gamepad or autonomous driving software"""
        try:
            if getattr(self, 'require_startup_ready', False):
                if self._startup_stop_pending:
                    self._startup_stop_pending = not self.stop_motors()
                    self._neutral_received_at = None
                    self._selected_cmd_vel = Twist()
                    return
                # 自律走行用の自己位置の準備を失ったら、古い自律指令を破棄する。
                if self._autonomy_enabled and not self.startup_autonomy_allowed():
                    self._autonomy_enabled = False
                    self.last_cmd_vel = None
                    self.last_cmd_vel_time = None
                allowed = (self._startup_ready and self._startup_ready_at is not None
                           and time.monotonic()-self._startup_ready_at <= 3.)
                if not allowed:
                    # エンコーダ取得は継続し方位初期化の静止確認に使うが、励磁しない。
                    # 記録停止・監視node停止時もIDLEへ戻し、再許可後は新しい中立を要求。
                    if self._drive_armed or self._startup_stop_pending:
                        self._startup_stop_pending = not self.stop_motors()
                    self._drive_armed = False
                    self._neutral_received_at = None
                    self._autonomy_enabled = False
                    self._selected_cmd_vel = Twist()
                    return
            if self._emergency_stop_active:
                # モータ指令処理を通らない停止状態も、記録上はゼロとして示す。
                self._selected_cmd_vel = Twist()
                return
            if not self._drive_armed:
                self._selected_cmd_vel = Twist()
                # 再接続後にも新しい中立を要求する。ROS時刻停止中も鮮度を延長しない。
                neutral = self._neutral_received_at
                if (self.odrive_connected and neutral is not None
                        and self._connected_at is not None and neutral >= self._connected_at
                        and time.monotonic() - neutral < 0.3):
                    try:
                        self.left_motor.activate()
                        self.right_motor.activate()
                    except Exception:
                        self.stop_motors()
                        raise
                    self._drive_armed = True
                    self.last_cmd_vel = None
                    self.last_cmd_vel_time = None
                    self.reset_motion_limits()
                    self.get_logger().info('中立指令確認: 走行出力を許可しました')
                return
            now = self.get_clock().now()
            cmd = None
            speed_limit = min(self.max_linear_speed, self.autonomous_max_linear_speed)

            # prioritize /cmd_vel_joy from gamepad
            if self.last_cmd_vel_joy is not None:
                # check the command's newness
                if (now - self.last_cmd_vel_joy_time).nanoseconds < 0.3 * 1e9:
                    speed_limit = self.joy_speed_limit()
                    cmd = self.map_joy_twist_to_vehicle_twist(
                        self.last_cmd_vel_joy, speed_limit)

            # Joyが期限切れのときだけ、明示許可中の自律入力を選択する。
            if cmd is None and self._autonomy_enabled and self.last_cmd_vel is not None:
                # check the command's newness
                if (now - self.last_cmd_vel_time).nanoseconds < 0.3 * 1e9:
                    cmd = self.last_cmd_vel

            # control motor:
            self.motor_control(cmd, speed_limit)

        except Exception as e:
            self.get_logger().error(f"Exception in command_selector: {e}")

    def ascii_control_cycle(self, *, send_command=True):
        """フィードバックを取得し、周期を共有する設定では先に最新指令を送る。"""
        start = time.monotonic_ns()
        try:
            if send_command:
                self.command_selector()
            self.publish_motor_state()
        finally:
            if self._ascii_schedule == 'resume_on_overrun':
                done = time.monotonic_ns()
                # 固定枠を逃した場合だけ処理完了時刻を新しい基準にする。
                # 遅れを取り戻す際の最短開始間隔は、設定周期より0.5 msだけ短くする。
                self._ascii_grid_ns = max(self._ascii_grid_ns + self._ascii_period_ns, done)
                next_at = max(self._ascii_grid_ns, start + self._ascii_period_ns - 500_000)
                self._timer.timer_period_ns = max(1, next_at - time.monotonic_ns())
                self._timer.reset()

    def reset_motion_limits(self):
        """停止・切断・再接続時に最終指令の履歴をゼロへ戻す。"""
        self.prev_linear_speed_cmd = 0.0
        self.prev_yaw_rate_cmd = 0.0
        self.prev_yaw_rate_time = self.get_clock().now()

    def apply_motion_limits(self, lin_x, ang_z, speed_limit=None):
        """曲率とyaw制約から速度を適応的に落とし、速度とyawを独立に平滑化する。

        入力は車体中心速度[m/s]とyawレート[rad/s]。目標曲率を保持した定常速度を
        YAMLの車体yaw上限との滑らかな最小値で求め、速度の変化率は
        max_yaw_accel×Rmin[m/s²]から導く。スキッド補正は本処理の後で行い、
        車体の上限値・半径を係数で変更しない。過渡では曲率を厳密維持しない。
        停止・前後反転・異常入力、および速度/yaw/半径の絶対制限は変化率より優先する。
        """
        eps = 1e-6
        # 制限と履歴は車体座標の予測値。補正後の輪差yawはモータ変換時だけ扱う。
        # 小半径の実現に必要な内輪逆転は許容し、半径を暗黙に拡大しない。
        radius = self.min_turn_radius
        yaw_rate_limit = self.max_yaw_rate
        yaw_accel_limit = self.max_yaw_accel
        lin_x, ang_z = float(lin_x), float(ang_z)
        # mode上限は絶対上限以下。Turbo解除時は速度ランプより通常上限を優先する。
        speed_limit = (self.max_linear_speed if speed_limit is None
                       else min(self.max_linear_speed, speed_limit))
        now = self.get_clock().now()
        if not (math.isfinite(lin_x) and math.isfinite(ang_z)) or abs(lin_x) < eps:
            self.reset_motion_limits()
            return 0.0, 0.0

        # 正転中の後退要求などは、一度ゼロ指令を挟んで履歴をリセットする。
        if lin_x * self.prev_linear_speed_cmd < 0.0:
            self.reset_motion_limits()
            return 0.0, 0.0

        curvature = self.clamp(ang_z / lin_x,
                               -1.0 / radius, 1.0 / radius)
        target_v = self.clamp(lin_x, -speed_limit, speed_limit)
        if self.max_yaw_rate > 0.0:
            # p=4の滑らかな最小値。直進では減速せず、曲率が強いほど
            # |v|を車体yaw上限から求めるyaw_rate_limit/|curvature|以下へ近づける。
            ratio = abs(target_v * curvature) / yaw_rate_limit
            target_v /= math.hypot(1.0, ratio * ratio) ** 0.5

        # 遅延や時計巻き戻りで許容量を拡大しない。初回もゼロ履歴から立ち上げる。
        dt = self.clamp((now - self.prev_yaw_rate_time).nanoseconds * 1e-9, 0.0, 0.1)
        if self.max_yaw_accel > 0.0:
            # 前後加速度も車体yaw加速度から導く。曲率変更は下段のyaw slewで制限する。
            linear_accel = self.max_yaw_accel * self.min_turn_radius
            delta_v = linear_accel * dt
            lin_x = self.clamp(target_v, self.prev_linear_speed_cmd - delta_v,
                               self.prev_linear_speed_cmd + delta_v)
        else:
            lin_x = target_v
        lin_x = self.clamp(lin_x, -speed_limit, speed_limit)

        target_w = lin_x * curvature
        if self.max_yaw_rate > 0.0:
            target_w = self.clamp(target_w, -yaw_rate_limit, yaw_rate_limit)
        if self.max_yaw_accel > 0.0:
            delta_w = yaw_accel_limit * dt
            ang_z = self.clamp(target_w, self.prev_yaw_rate_cmd - delta_w,
                               self.prev_yaw_rate_cmd + delta_w)
        else:
            ang_z = target_w

        # 減速中に残るyawが小さな半径やその場旋回を作らないよう、最後に絶対制限する。
        # 実現不可能な組み合わせではyaw変化率より半径・yaw上限・停止を優先する。
        yaw_cap = abs(lin_x) / radius
        if self.max_yaw_rate > 0.0:
            yaw_cap = min(yaw_cap, yaw_rate_limit)
        ang_z = self.clamp(ang_z, -yaw_cap, yaw_cap)
        self.prev_linear_speed_cmd = lin_x
        self.prev_yaw_rate_cmd = ang_z
        self.prev_yaw_rate_time = now
        return lin_x, ang_z

    def motor_control(self, cmd, speed_limit=None):
        """Twist[m/s, rad/s]を左右モータ回転数[rps]へ変換して送る。

        車体制約、差動駆動変換、車輪回転数上限の順で処理する。最終車輪指令から
        逆算したTwistを履歴と/cmd_velへ反映し、タイムアウト時はゼロ指令を送る。
        """

        if cmd is not None:
            lin_x = float(cmd.linear.x)  # velocity (forward/backward)
            ang_z = float(cmd.angular.z)  # yaw rate command

            # 車両運動制約を適用
            lin_x, ang_z = self.apply_motion_limits(lin_x, ang_z, speed_limit)

            wheel_perimeter = self.wheel_radius * 2.0 * math.pi

            # 制約済みの予測車体yawを左右輪差へ変換する。補正はここで一度だけ行う。
            wheel_yaw = ang_z / self.skid_steer_yaw_efficiency
            v_left = (lin_x - wheel_yaw * self.tread_width / 2.0) / wheel_perimeter
            v_right = (lin_x + wheel_yaw * self.tread_width / 2.0) / wheel_perimeter

            # 左右速度比を保ったまま、ホイール最大速度内に収める
            max_abs_whl_rps = max(abs(v_left), abs(v_right))

            if max_abs_whl_rps > self.max_whl_rps:
                scale = self.max_whl_rps / max_abs_whl_rps
                v_left *= scale
                v_right *= scale

            # convert to motor rps
            mtr_left_rps = v_left * self.gear_ratio
            mtr_right_rps = v_right * self.gear_ratio

            # 車輪の絶対制限後に車体Twistを逆算し、次周期の履歴と記録・Simulator入力を一致させる。
            lin_x = (v_left + v_right) * wheel_perimeter / 2.0
            # 記録・Simulator・次周期の履歴は、補正前と同じ車体Twistの意味で統一する。
            # これは実測yawではなく、eta一定と仮定した最終車輪指令からの予測値。
            ang_z = (self.skid_steer_yaw_efficiency
                     * (v_right - v_left) * wheel_perimeter / self.tread_width)
            self.prev_linear_speed_cmd = lin_x
            self.prev_yaw_rate_cmd = ang_z
            limited_cmd = Twist()
            limited_cmd.linear.x = lin_x
            limited_cmd.angular.z = ang_z
            self._selected_cmd_vel = limited_cmd

        else:
            mtr_left_rps = 0.0
            mtr_right_rps = 0.0

            # 指令タイムアウトは停止を優先し、再開時もゼロ履歴から立ち上げる。
            self.reset_motion_limits()

            zero_cmd = Twist()
            self._selected_cmd_vel = zero_cmd

        if not self.odrive_connected:
            self.left_cmd_rps = 0.0
            self.right_cmd_rps = 0.0
            return

        try:
            left_rps = self.left_motor_sign * mtr_left_rps
            right_rps = self.right_motor_sign * mtr_right_rps
            if self._ascii_feedback is not None and self._ascii_feedback.valid:
                self._ascii_feedback.write_velocity(left_rps, right_rps)
            else:
                # 再同期中は非ゼロ指令を止める。タイムアウトによるゼロはFibreで送る。
                if self._ascii_feedback is not None and (left_rps or right_rps):
                    return
                self.left_motor.set_velocity(left_rps)
                self.right_motor.set_velocity(right_rps)

            # keep command values in vehicle coordinate convention
            self.left_cmd_rps = mtr_left_rps
            self.right_cmd_rps = mtr_right_rps

        except Exception as e:
            self.mark_odrive_disconnected(e)

    def publish_selected_cmd_vel(self):
        """制御周期で更新済みの車体指令を10 Hzで記録・Simulatorへ送る。"""
        self.selected_cmd_vel_pub.publish(self._selected_cmd_vel)

    def publish_motor_state(self):
        """モータ制御情報を取得しpublishする関数"""
        if not self.odrive_connected:
            return

        if self._ascii_feedback is not None:
            self.publish_ascii_motor_state()
            return

        timing = self._polling_timing
        start = time.perf_counter() if timing else None
        wall_ns = time.time_ns() if timing else None
        position_end = feedback_end = voltage_end = None
        refreshed = False
        status = 'read_error'
        try:
            msg = MotorState()

            # オドメトリに使う位置情報を最優先で連続取得する
            position_read_start = self.get_clock().now()

            left_pos_turns = float(
                self.left_motor_sign
                * self.left_motor.get_position()
            )
            right_pos_turns = float(
                self.right_motor_sign
                * self.right_motor.get_position()
            )

            position_read_end = self.get_clock().now()

            # 左右位置取得区間の中点を代表時刻とする
            midpoint_ns = (
                position_read_start.nanoseconds
                + position_read_end.nanoseconds
            ) // 2

            msg.stamp = Time(
                nanoseconds=midpoint_ns,
                clock_type=position_read_start.clock_type,
            ).to_msg()

            msg.left_pos_turns = left_pos_turns
            msg.right_pos_turns = right_pos_turns
            if timing:
                position_end = time.perf_counter()

            # 速度指令値
            msg.left_cmd_rps = float(self.left_cmd_rps)
            msg.right_cmd_rps = float(self.right_cmd_rps)

            # モータ回転速度（実績）
            # 制御指令はこのfeedbackを使わない。低頻度指定時は直近の速度・電流を
            # 保持するが、位置は上で毎回実測する。stampは位置の代表時刻のまま。
            # Iqも速度と同じ周期で取得し、車両座標の速度符号補正は適用しない。
            values, refreshed = self._feedback_cache.get(lambda: (
                float(self.left_motor_sign * self.left_motor.get_velocity()),
                float(self.right_motor_sign * self.right_motor.get_velocity()),
                float(self.left_motor.get_bus_current()),
                float(self.left_motor.get_iq_measured()),
                float(self.right_motor.get_iq_measured())))
            (msg.left_vel_rps, msg.right_vel_rps, msg.ibus_a,
             msg.left_iq_measured_a, msg.right_iq_measured_a) = values
            if timing:
                feedback_end = time.perf_counter()

            # 電源電圧
            # ODriveからの実読出しは1 Hzに抑え、それ以外の周期では直近値を再利用する。
            now = self.get_clock().now()
            if (
                self._last_vbus_update_time is None
                or (now - self._last_vbus_update_time).nanoseconds
                >= self._vbus_update_period_sec * 1e9
            ):
                self._vbus_voltage = float(self.left_motor.get_vbus_voltage())
                self._last_vbus_update_time = now

            msg.vbus_voltage = self._vbus_voltage
            if timing:
                voltage_end = time.perf_counter()

            # publish
            self.motor_state_pub.publish(msg)
            status = 'ok'

            pass

        except Exception as e:
            self.mark_odrive_disconnected(e)
        finally:
            if timing:
                timing.add(wall_ns, start, position_end, feedback_end, voltage_end,
                           time.perf_counter(), refreshed, status)

    def publish_ascii_motor_state(self):
        """全応答を確認後、計測値と直近の電圧を配信する。"""
        clock = self.get_clock()
        try:
            # 前周期に応答が欠けた場合は、識別子を受け取ってから計測を再開する。
            # 再同期に失敗した場合も、このコールバックを欠測1回と数える。
            if not self._ascii_feedback.valid:
                self._ascii_feedback.synchronize()
            stamp, axes, currents, voltage = self._ascii_feedback.read(
                lambda: clock.now().nanoseconds)
        except (OSError, ValueError) as error:
            # 単発の欠測ではFibre指令に触れない。過去値で補間した計測も配信しない。
            self._ascii_missed_cycles += 1
            if self._ascii_missed_cycles >= 3:
                self.mark_odrive_disconnected(
                    f'ASCIIモータ計測が3周期連続で欠測しました: {error}')
            return

        try:
            msg = MotorState()
            msg.stamp = Time(nanoseconds=stamp, clock_type=clock.clock_type).to_msg()
            msg.left_cmd_rps = float(self.left_cmd_rps)
            msg.right_cmd_rps = float(self.right_cmd_rps)
            msg.left_pos_turns, msg.left_vel_rps = (
                value * self.left_motor_sign for value in axes[0])
            msg.right_pos_turns, msg.right_vel_rps = (
                value * self.right_motor_sign for value in axes[1])
            msg.ibus_a, msg.left_iq_measured_a, msg.right_iq_measured_a = currents
            msg.vbus_voltage = voltage
            self.motor_state_pub.publish(msg)
        except Exception as error:
            self.mark_odrive_disconnected(error)
        else:
            # 配信できた計測の前後だけを比較し、途切れていない欠測を数える。
            self._ascii_missed_cycles = 0

    def _close_ascii_feedback(self):
        """通信異常時にポートと計測キャッシュを破棄する。"""
        feedback, self._ascii_feedback = self._ascii_feedback, None
        if feedback is not None:
            try:
                feedback.port.close()
            except OSError as error:
                self.get_logger().warning(f'ASCIIポートを閉じられませんでした: {error}')

    def destroy_node(self):
        """通常の停止処理後に診断CSVを保存し、制御中のファイルI/Oを避ける。"""
        self._close_ascii_feedback()
        if self._polling_timing is not None:
            try:
                self._polling_timing.save()
            except OSError as exc:
                self.get_logger().error('モータ読取り診断の保存失敗: '+str(exc))
        return super().destroy_node()

    def emergency_stop_callback(self, msg):
        """緊急停止は再起動までラッチする。GUIの走行許可とは別の安全経路。"""
        if msg.data:
            self._emergency_stop_active = True
            # 次の送信周期まで古い速度指令を再送しない。
            self._selected_cmd_vel = Twist()
            self.reset_motion_limits()
            self.left_cmd_rps = self.right_cmd_rps = 0.0
            self.stop_motors()
            self.get_logger().warn("Emergency STOP activated!")

    def stop_motors(self):
        """正常終了でも各軸へゼロとIDLEを送る。片軸の失敗で他軸を飛ばさない。"""
        self._drive_armed = False
        # 停止後、次の記録周期に停止前の指令を出さない。
        self._selected_cmd_vel = Twist()
        succeeded = True
        for motor in (self.left_motor, self.right_motor):
            if motor is None:
                continue
            try:
                motor.set_velocity(0.0)
            except Exception as exc:
                succeeded = False
                self.get_logger().error('停止ゼロ指令に失敗: {}'.format(exc))
            try:
                # set_idleの旧実装は例外を握りつぶすため、ここでは結果を隠さない。
                from odrive.enums import AXIS_STATE_IDLE
                motor.axis.requested_state = AXIS_STATE_IDLE
            except Exception as exc:
                succeeded = False
                self.get_logger().error('ODrive IDLE指令に失敗: {}'.format(exc))

        return succeeded

    def publish_vehicle_status(self):
        """Managerへ接続・中立待ち・緊急停止を通知。実際の回転有無とは区別する。"""
        message = String()
        status = {
            'connected': self.odrive_connected,
            'armed': self._drive_armed and self.odrive_connected,
            'emergency_stop': self._emergency_stop_active,
            'autonomy_enabled': self._autonomy_enabled,
            'startup_ready_required': self.require_startup_ready,
            'startup_ready': (self._startup_ready and self._startup_ready_at is not None
                              and time.monotonic()-self._startup_ready_at <= 3.),
        }
        # ODriveを所有する本ノード内でのみ実状態を読む。別プロセスから
        # USBを開くと競合するため、試験時だけ既存2 Hz通知に検証値を追加する。
        # armedはソフトウェアの許可であり、実際のclosed-loop成立とは異なる。
        if self.get_parameter('motor_state_diagnostics').value and self.odrive_connected:
            try:
                status['axes'] = [
                    {'current_state': int(motor.axis.current_state),
                     'error': int(motor.axis.error),
                     'input_vel': float(motor.axis.controller.input_vel)}
                    for motor in (self.left_motor, self.right_motor)
                ]
            except Exception as exc:
                # 読み取り失敗をenabledと誤認しない。通常制御への指令は行わない。
                status['motor_state_read_error'] = str(exc)
        message.data = json.dumps(status)
        self._status_pub.publish(message)

    def print_parameters(self):
        header = f"{'Parameter':<20} {'Value':<20}"
        separator = "-" * 42
        lines = [header, separator]
        for key, value in [
            ("wheel_radius", self.wheel_radius),
            ("tread_width", self.tread_width),
            ("gear_ratio", self.gear_ratio),
            ("max_whl_rps", self.max_whl_rps),
            ("max_linear_speed", self.max_linear_speed),
            ("joy_normal_max_linear_speed", self.joy_normal_max_linear_speed),
            ("joy_turbo_max_linear_speed", self.joy_turbo_max_linear_speed),
            ("autonomous_max_linear_speed", self.autonomous_max_linear_speed),
            ("motor_command_rate_hz", self.motor_command_rate_hz),
            ("joy_state_topic", self.joy_state_topic),
            ("joy_turbo_button", self.joy_turbo_button),
            ("odrv_usb_port", self.odrv_usb_port),
            ("odrv_baud_rate", self.odrv_baud_rate),
            ("mtr_axis_l", self.mtr_axis_l),
            ("mtr_axis_r", self.mtr_axis_r),
            ("cmd_vel_topic", self.cmd_vel_topic),
            ("cmd_vel_joy_topic", self.cmd_vel_joy_topic),
            ("motor_state_topic", self.motor_state_topic),
            ("emergency_stop_topic", self.emergency_stop_topic),
            ("vel_ramp_rate", self.vel_ramp_rate),
            ("pos_gain", self.pos_gain),
            ("vel_gain", self.vel_gain),
            ("vel_integrator_gain", self.vel_integrator_gain),
            ("vel_integrator_limit", self.vel_integrator_limit),
            ("min_turn_radius", self.min_turn_radius),
            ("max_yaw_rate", self.max_yaw_rate),
            ("max_yaw_accel", self.max_yaw_accel),
            ("skid_steer_yaw_efficiency", self.skid_steer_yaw_efficiency),
            ("joy_max_turn_angle_deg", self.joy_max_turn_angle_deg),
            ("joy_side_stop_angle_deg", self.joy_side_stop_angle_deg),
        ]:
            lines.append(f"{key:<20} {str(value):<20}")
        self.get_logger().info("\n".join(lines))

    def try_reconnect_odrive(self):
        """Try reconnecting to ODrive when disconnected."""
        if self.odrive_connected:
            return

        if self.reconnect_in_progress or self._ascii_fault:
            return

        self.reconnect_in_progress = True
        self.get_logger().warn("ODrive disconnected. Trying to reconnect...")
        self.connect_odrive()

    def mark_odrive_disconnected(self, reason):
        """Mark ODrive as disconnected."""
        if self._feedback_transport == 'ascii':
            self._ascii_fault = True
        if self.odrive_connected:
            self.get_logger().error(f"ODrive disconnected: {reason}")

        self._close_ascii_feedback()
        self.stop_motors()
        self.reset_motion_limits()
        self.odrive_connected = False
        self.left_motor = None
        self.right_motor = None
        self.left_cmd_rps = 0.0
        self.right_cmd_rps = 0.0
        self._last_vbus_update_time = None


def main(args=None):
    rclpy.init(args=args)  # Initialize ROS2
    node = VehicleInterfaceNode()  # Create node instance

    try:
        rclpy.spin(node)  # Keep node running
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down gracefully...")  # Log clean shutdown
    finally:
        # SIGINT後にROS contextが無効でもUSB経由の停止処理を必ず実行する。
        stopped = node.stop_motors()
        node.destroy_node()
        if rclpy.ok():  # Prevent multiple shutdown calls
            rclpy.shutdown()  # Shutdown ROS2 cleanly
        # USB停止指令の失敗はnodeの終了コードにも反映する。詳細はjournalへ残す。
        sys.exit(0 if stopped else 1)


if __name__ == "__main__":
    main()
