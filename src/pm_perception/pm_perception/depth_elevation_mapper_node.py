"""timestamp整合したOAK depthからrobot-centric rolling elevation mapを作るnode。

hot pathはdepth画像をsamplingし、固定NumPy arrayの`odom` mapへ直接fusionする。full
PointCloud2は意図的に生成しない。camera-to-odomとbase-to-odomの両transformは画像header
stampでlookupする。debug mapと任意cloudは低rateで生成し、可視化がJetson runtime costを
左右しないようにする。
"""

from collections import deque
import csv
import os
from pathlib import Path
import time
import threading

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA

from pm_perception.depth_projection import sampled_points, transform_points
from pm_perception.rolling_elevation_grid import RollingElevationGrid
from pm_perception.terrain_features import compute_terrain_features
from pm_perception.mapper_replay_trace import MapperReplayTrace


def stamp_to_ns(stamp):
    """ROS header stampをfloating-point誤差なしに整数nsへ変換する。"""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def retry_period_from_rate_hz(rate_hz):
    """正のTF retry周波数をrclpy timer用の秒周期に変換する。"""
    rate_hz = float(rate_hz)
    if not np.isfinite(rate_hz) or rate_hz <= 0.0:
        raise ValueError("tf_retry_rate_hz must be a finite value > 0")
    return 1.0 / rate_hz


def yaw_from_quaternion(quaternion):
    """TF geometry helperを使わず、平面robot headingを返す。"""
    return float(np.arctan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    ))


class _MeasuredTransformListener(TransformListener):
    """TF listenerのsubscription callback負荷を任意計測する薄いwrapper。

    TFの受信・Buffer登録は親クラスへそのまま委譲する。計測有効時だけwall timeと
    callback内のtransform数を数え、5秒周期の性能ログで集計値を取り出す。
    専用TF thread比較時も統計の更新・回収を保護する。TF登録自体はlock外で親へ委譲し、
    BufferCore内部の同期を使用する。画像やTF messageの複製は行わない。
    """

    def __init__(self, buffer, node, diagnostics_enabled=False, *, qos=None):
        self.diagnostics_enabled = bool(diagnostics_enabled)
        self._diagnostic_counters = self._empty_counters()
        self._diagnostic_lock = threading.Lock()
        super().__init__(buffer, node, qos=qos)

    @staticmethod
    def _empty_counters():
        """dynamic/staticそれぞれの直近集計区間を初期化する。"""
        return {
            "dynamic_calls": 0,
            "dynamic_transforms": 0,
            "dynamic_time_ms": 0.0,
            "dynamic_max_ms": 0.0,
            "static_calls": 0,
            "static_transforms": 0,
            "static_time_ms": 0.0,
            "static_max_ms": 0.0,
        }

    def callback(self, data):
        """dynamic `/tf` callbackを通常処理し、必要なときだけ所要時間を集計する。"""
        if not self.diagnostics_enabled:
            return super().callback(data)
        started = time.perf_counter()
        try:
            return super().callback(data)
        finally:
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            with self._diagnostic_lock:
                counters = self._diagnostic_counters
                counters["dynamic_calls"] += 1
                counters["dynamic_transforms"] += len(data.transforms)
                counters["dynamic_time_ms"] += elapsed_ms
                counters["dynamic_max_ms"] = max(counters["dynamic_max_ms"], elapsed_ms)

    def static_callback(self, data):
        """`/tf_static` callbackも同じ方法で測る（TF登録自体は変更しない）。"""
        if not self.diagnostics_enabled:
            return super().static_callback(data)
        started = time.perf_counter()
        try:
            return super().static_callback(data)
        finally:
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            with self._diagnostic_lock:
                counters = self._diagnostic_counters
                counters["static_calls"] += 1
                counters["static_transforms"] += len(data.transforms)
                counters["static_time_ms"] += elapsed_ms
                counters["static_max_ms"] = max(counters["static_max_ms"], elapsed_ms)

    def take_diagnostics(self):
        """直近log区間のTF callback統計を返し、次の区間用にゼロクリアする。"""
        with self._diagnostic_lock:
            counters = self._diagnostic_counters
            self._diagnostic_counters = self._empty_counters()
            return counters


class DepthElevationMapper(Node):
    """samplingしたdepthを固定allocationの`odom` 2.5D gridへ直接fusionする。

    `elevation`はodom-z layerのままとする。`relative_elevation`は暫定camera対地高さで
    正規化した別の診断layerであり、globalに一貫したheight mapとして扱ってはならない。
    """

    def __init__(self):
        super().__init__("depth_elevation_mapper")
        defaults = {
            "depth_topic": "/oak/depth/image_raw",
            "camera_info_topic": "/oak/depth/camera_info",
            # historyは暫定3。reliabilityは独立に設定し、既定BEST_EFFORTを維持する。
            "depth_subscription_queue_depth": 3,
            "depth_subscription_reliability": "best_effort",
            "map_frame": "odom",
            "base_frame": "base_link",
            "camera_frame_override": "",
            "map_size_x": 6.0,
            "map_size_y": 6.0,
            "resolution": 0.05,
            "nominal_camera_height_above_ground": 0.40,
            "min_depth": 0.4,
            "max_depth": 4.0,
            "pixel_stride": 4,
            # depth header間隔は通常約100 msでも、bagに約50 msの短周期が含まれる。
            # 25 Hz上限（40 ms間隔）ならその揺れを落とさず、異常な高頻度入力には上限を残せる。
            "max_processing_rate": 25.0,
            "pending_queue_size": 5,
            "tf_wait_timeout": 0.25,
            # exact timestamp TFが未着のdepthだけを再確認するtimer周期。
            # 既定100 Hzは従来動作を保ち、負荷比較では30/20 Hzへ変更する。
            "tf_retry_rate_hz": 100.0,
            "ground_merge_threshold": 0.20,
            "obstacle_min_height": 0.20,
            "measurement_variance": 0.0025,
            "depth_variance_per_meter_sq": 0.0004,
            "observation_decay_time": 8.0,
            "obstacle_confidence_min": 0.15,
            "allow_fallback_intrinsics": True,
            "fallback_fx": 574.28826904,
            "fallback_fy": 574.28826904,
            "fallback_cx": 354.75085449,
            "fallback_cy": 215.23262024,
            "fallback_width": 640,
            "fallback_height": 400,
            "publish_debug_occupancy": True,
            "publish_debug_pointcloud": False,
            "debug_publish_rate": 2.0,
            "debug_elevation_min": -0.5,
            "debug_elevation_max": 0.5,
            "publish_stage2_debug_layers": True,
            "debug_relative_elevation_min": -0.30,
            "debug_relative_elevation_max": 0.30,
            "debug_variance_max": 0.02,
            "debug_count_saturation": 10,
            "debug_age_max": 5.0,
            "debug_obstacle_height_max": 0.20,
            "publish_stage3_debug_layers": True,
            "feature_max_observation_age": 3.0,
            # 0なら従来どおり任意の観測時刻を使う。正値ならground受理時刻に
            # 基づいてfeature計算の時間窓を制限する（比較実験用）。
            "feature_max_accepted_ground_age": 0.0,
            "feature_neighborhood_radius_cells": 1,
            "feature_min_neighbors": 5,
            "step_min_side_neighbors": 2,
            "hazard_slope_limit_deg": 20.0,
            "hazard_roughness_limit": 0.03,
            "hazard_step_limit": 0.07,
            "hazard_obstacle_height_limit": 0.20,
            "debug_slope_max_deg": 20.0,
            "debug_roughness_max": 0.03,
            "debug_step_height_max": 0.07,
            "publish_hazard_cause_markers": False,
            "hazard_marker_max_points": 2500,
            "hazard_marker_z_offset": 0.04,
            "performance_log_period": 5.0,
            # CPU/DDS/executor切り分け用。通常runtimeではcallback毎の時計取得を行わない。
            "diagnostic_callback_timing": False,
            # Foxy executorが選んだentityと処理時間を取る追加診断。通常runtimeでは無効。
            "diagnostic_executor_timing": False,
            # 空ならmain()がPIDと時刻を含む一意な/tmp CSV名を作る。
            "diagnostic_executor_csv_path": "",
            "diagnostic_executor_flush_period_sec": 1.0,
            # 通常は同じexecutorでTFを受信。比較時のみ専用node/threadへ移す。
            "tf_listener_dedicated_thread": False,
            "dynamic_tf_subscription_queue_depth": 100,
            # 空文字列なら診断配列・CSVを作らない。bag forensic専用の明示opt-in。
            "forensic_output_dir": "",
            "replay_trace_output_dir": "",
            "forensic_roi_forward_min_m": 0.25,
            "forensic_roi_forward_max_m": 4.5,
            "forensic_roi_half_width_m": 0.60,
            # 走行評価CSVから渡されたmap stamp・絶対cellだけに診断対象を限定する。
            "forensic_targets_csv": "",
            # 対象cellだけ、受理した全depth callbackをCSV化するoffline専用スイッチ。
            "forensic_frame_events": False,
            "forensic_frame_neighbor_radius_cells": 0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def value(name):
            return self.get_parameter(name).value

        self.depth_topic = str(value("depth_topic"))
        self.camera_info_topic = str(value("camera_info_topic"))
        self.depth_subscription_queue_depth = int(
            value("depth_subscription_queue_depth")
        )
        if self.depth_subscription_queue_depth < 1:
            raise ValueError("depth_subscription_queue_depth must be >= 1")
        self.depth_subscription_reliability = str(value("depth_subscription_reliability"))
        if self.depth_subscription_reliability not in ("best_effort", "reliable"):
            raise ValueError("depth_subscription_reliability must be best_effort or reliable")
        self.map_frame = str(value("map_frame"))
        self.base_frame = str(value("base_frame"))
        self.camera_frame_override = str(value("camera_frame_override"))
        self.min_depth = float(value("min_depth"))
        self.max_depth = float(value("max_depth"))
        self.nominal_camera_height_above_ground = float(
            value("nominal_camera_height_above_ground")
        )
        self.pixel_stride = int(value("pixel_stride"))
        # 上限はdepthのheader stamp間隔で守る。arrival wall timeやlatest TFへ置き換えない。
        self.minimum_period_ns = int(
            1e9 / max(float(value("max_processing_rate")), 0.001)
        )
        self.pending_queue_size = int(value("pending_queue_size"))
        self.tf_wait_timeout = float(value("tf_wait_timeout"))
        self.tf_retry_rate_hz = float(value("tf_retry_rate_hz"))
        self.tf_retry_period_sec = retry_period_from_rate_hz(
            self.tf_retry_rate_hz
        )
        self.ground_merge_threshold = float(value("ground_merge_threshold"))
        self.obstacle_min_height = float(value("obstacle_min_height"))
        self.measurement_variance = float(value("measurement_variance"))
        self.depth_variance_per_meter_sq = float(
            value("depth_variance_per_meter_sq")
        )
        self.observation_decay_time = float(value("observation_decay_time"))
        self.obstacle_confidence_min = float(value("obstacle_confidence_min"))
        self.allow_fallback_intrinsics = bool(value("allow_fallback_intrinsics"))
        self.fallback = (
            float(value("fallback_fx")), float(value("fallback_fy")),
            float(value("fallback_cx")), float(value("fallback_cy")),
            int(value("fallback_width")), int(value("fallback_height")),
        )
        self.publish_debug_occupancy = bool(value("publish_debug_occupancy"))
        self.publish_debug_pointcloud = bool(value("publish_debug_pointcloud"))
        self.debug_elevation_min = float(value("debug_elevation_min"))
        self.debug_elevation_max = float(value("debug_elevation_max"))
        self.publish_stage2_debug_layers = bool(
            value("publish_stage2_debug_layers")
        )
        self.debug_relative_elevation_min = float(
            value("debug_relative_elevation_min")
        )
        self.debug_relative_elevation_max = float(
            value("debug_relative_elevation_max")
        )
        self.debug_variance_max = float(value("debug_variance_max"))
        self.debug_count_saturation = int(value("debug_count_saturation"))
        self.debug_age_max = float(value("debug_age_max"))
        self.debug_obstacle_height_max = float(
            value("debug_obstacle_height_max")
        )
        self.publish_stage3_debug_layers = bool(
            value("publish_stage3_debug_layers")
        )
        self.feature_max_observation_age = float(
            value("feature_max_observation_age")
        )
        self.feature_max_accepted_ground_age = float(
            value("feature_max_accepted_ground_age")
        )
        if self.feature_max_accepted_ground_age < 0.0:
            raise ValueError("feature_max_accepted_ground_age must be >= 0")
        self.feature_neighborhood_radius_cells = int(
            value("feature_neighborhood_radius_cells")
        )
        self.feature_min_neighbors = int(value("feature_min_neighbors"))
        self.step_min_side_neighbors = int(value("step_min_side_neighbors"))
        self.hazard_slope_limit_deg = float(value("hazard_slope_limit_deg"))
        self.hazard_roughness_limit = float(value("hazard_roughness_limit"))
        self.hazard_step_limit = float(value("hazard_step_limit"))
        self.hazard_obstacle_height_limit = float(
            value("hazard_obstacle_height_limit")
        )
        self.debug_slope_max_deg = float(value("debug_slope_max_deg"))
        self.debug_roughness_max = float(value("debug_roughness_max"))
        self.debug_step_height_max = float(value("debug_step_height_max"))
        self.publish_hazard_cause_markers = bool(
            value("publish_hazard_cause_markers")
        )
        self.hazard_marker_max_points = int(value("hazard_marker_max_points"))
        self.hazard_marker_z_offset = float(value("hazard_marker_z_offset"))
        self.performance_log_period = float(value("performance_log_period"))
        self.diagnostic_callback_timing = bool(
            value("diagnostic_callback_timing")
        )
        self.diagnostic_executor_timing = bool(
            value("diagnostic_executor_timing")
        )
        self.diagnostic_executor_csv_path = str(
            value("diagnostic_executor_csv_path")
        ).strip()
        self.diagnostic_executor_flush_period_sec = float(
            value("diagnostic_executor_flush_period_sec")
        )
        self.tf_listener_dedicated_thread = bool(value("tf_listener_dedicated_thread"))
        dynamic_tf_depth = value("dynamic_tf_subscription_queue_depth")
        if type(dynamic_tf_depth) is not int or dynamic_tf_depth < 1:
            raise ValueError("dynamic_tf_subscription_queue_depthには正の整数を指定してください")
        self.tf_listener_node = None
        self.tf_listener_worker = None
        if self.diagnostic_executor_flush_period_sec <= 0.0:
            raise ValueError("diagnostic_executor_flush_period_sec must be > 0")
        self.forensic_output_dir = str(value("forensic_output_dir")).strip()
        self.forensic_roi_forward_min_m = float(value("forensic_roi_forward_min_m"))
        self.forensic_roi_forward_max_m = float(value("forensic_roi_forward_max_m"))
        self.forensic_roi_half_width_m = float(value("forensic_roi_half_width_m"))
        self.forensic_targets_csv = str(value("forensic_targets_csv")).strip()
        self.forensic_frame_events = bool(value("forensic_frame_events"))
        self.forensic_frame_neighbor_radius_cells = int(
            value("forensic_frame_neighbor_radius_cells")
        )
        self.forensic_enabled = bool(self.forensic_output_dir)
        # 空ならファイル・JSON生成なし。通常runtimeの投影・融合アルゴリズムは変更しない。
        trace_dir = str(value("replay_trace_output_dir")).strip()
        self.replay_trace = (MapperReplayTrace(
            trace_dir, {name: value(name) for name in defaults}
        ) if trace_dir else None)
        if self.forensic_frame_events and not (
            self.forensic_enabled and self.forensic_targets_csv
        ):
            raise ValueError("forensic_frame_events requires output_dir and targets_csv")
        if not 0 <= self.forensic_frame_neighbor_radius_cells <= 2:
            raise ValueError("forensic_frame_neighbor_radius_cells must be 0..2")
        self.forensic_target_cells = set()
        self.forensic_target_spatial_cells = set()
        if self.forensic_targets_csv:
            target_path = Path(self.forensic_targets_csv)
            with target_path.open(encoding="utf-8", newline="") as stream:
                reader = csv.DictReader(stream)
                required = {"map_stamp_ns", "odom_cell_x", "odom_cell_y"}
                if not required.issubset(reader.fieldnames or []):
                    raise ValueError(
                        "forensic target CSV must contain map_stamp_ns, odom_cell_x, odom_cell_y"
                    )
                for row in reader:
                    cell = (int(row["odom_cell_x"]), int(row["odom_cell_y"]))
                    if row["map_stamp_ns"].strip():
                        self.forensic_target_cells.add(
                            (int(row["map_stamp_ns"]), cell[0], cell[1])
                        )
                    else:
                        # 空stampは同じodom-cell座標を全replay時刻で記録する空間target。
                        self.forensic_target_spatial_cells.add(cell)
        if self.forensic_frame_events and not self.forensic_target_spatial_cells:
            raise ValueError(
                "forensic_frame_events requires targets with empty map_stamp_ns"
            )
        # 地形平面のsupportも追う場合だけ、depth frameのCSV対象を周囲へ広げる。
        # 2 Hzのhazard snapshot対象は元の中心セル集合のまま保持する。
        radius = self.forensic_frame_neighbor_radius_cells
        self.forensic_frame_target_cells = {
            (x + dx, y + dy)
            for x, y in self.forensic_target_spatial_cells
            for dx in range(-radius, radius + 1)
            for dy in range(-radius, radius + 1)
        }

        self.grid = RollingElevationGrid(
            float(value("map_size_x")), float(value("map_size_y")),
            float(value("resolution")), forensic=self.forensic_enabled,
        )
        self.latest_base_pose = None
        self.forensic_cells_file = None
        self.forensic_support_file = None
        self.forensic_cells_writer = None
        self.forensic_support_writer = None
        self.forensic_events_file = None
        self.forensic_pixels_file = None
        self.forensic_events_writer = None
        self.forensic_pixels_writer = None
        if self.forensic_enabled:
            # 出力先を排他的に作成し、過去のdiagnostic CSVを誤って上書きしない。
            output_dir = Path(self.forensic_output_dir)
            output_dir.mkdir(parents=True, exist_ok=True)
            cell_path = output_dir / "hazard_cells.csv"
            support_path = output_dir / "plane_support.csv"
            if cell_path.exists() or support_path.exists():
                raise RuntimeError(
                    "forensic output already exists; choose a fresh directory: {}".format(
                        output_dir
                    )
                )
            self.forensic_cells_file = cell_path.open(
                "x", encoding="utf-8", newline=""
            )
            self.forensic_support_file = support_path.open(
                "x", encoding="utf-8", newline=""
            )
            self.forensic_cells_writer = csv.DictWriter(
                self.forensic_cells_file, fieldnames=self.forensic_cell_fields()
            )
            self.forensic_support_writer = csv.DictWriter(
                self.forensic_support_file, fieldnames=self.forensic_support_fields()
            )
            self.forensic_cells_writer.writeheader()
            self.forensic_support_writer.writeheader()
            if self.forensic_frame_events:
                # 画像ごとのCSVはmap publish 2 Hzとは独立。対象cell以外は記録しない。
                self.forensic_events_file = (output_dir / "frame_events.csv").open(
                    "x", encoding="utf-8", newline=""
                )
                self.forensic_pixels_file = (output_dir / "frame_pixels.csv").open(
                    "x", encoding="utf-8", newline=""
                )
                self.forensic_events_writer = csv.DictWriter(
                    self.forensic_events_file, fieldnames=self.forensic_event_fields()
                )
                self.forensic_pixels_writer = csv.DictWriter(
                    self.forensic_pixels_file, fieldnames=self.forensic_pixel_fields()
                )
                self.forensic_events_writer.writeheader()
                self.forensic_pixels_writer.writeheader()
        # bounded FIFOはdepth stampに対応するTF/CameraInfoだけを待つ。TF欠落時にもlatencyと
        # memoryを制限できる。ここで最新transformを使うと移動中robotのmapが空間的にずれる。
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        # 動的TFの受信待ち履歴だけを設定する。撮像時刻での補間に使うバッファと、
        # 後から起動したノードにも届く静的TFのQoSは従来の設定を使う。
        dynamic_tf_qos = QoSProfile(
            depth=dynamic_tf_depth,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        tf_owner = self
        if self.tf_listener_dedicated_thread:
            # 同じnodeを複数executorへ入れない。global topic remapを継承しつつ、
            # launchの__node remapだけは専用名で上書きする。TF以外の処理は登録しない。
            self.tf_listener_node = Node(
                "depth_elevation_mapper_tf_listener", context=self.context,
                namespace=self.get_namespace(),
                cli_args=["--ros-args", "-r", "__node:=depth_elevation_mapper_tf_listener"],
                start_parameter_services=False, enable_rosout=False,
            )
            tf_owner = self.tf_listener_node
        if self.diagnostic_callback_timing:
            # 診断中だけlistener wrapperを使う。通常運用ではTF hot pathへ追加dispatchすら
            # 持ち込まず、Foxy標準listenerをそのまま使う。
            self.tf_listener = _MeasuredTransformListener(
                self.tf_buffer, tf_owner, diagnostics_enabled=True, qos=dynamic_tf_qos
            )
        else:
            self.tf_listener = TransformListener(self.tf_buffer, tf_owner, qos=dynamic_tf_qos)
        self.pending = deque()
        # executor診断ON時だけ画像ごとの完了イベントを保持する。CSVへの書込みは
        # executor側の既存batch処理に委譲し、画像処理中にflushしない。
        self.diagnostic_fusion_events = deque()
        self.camera_info = None
        self.last_processed_stamp_ns = -1
        if self.diagnostic_callback_timing:
            # launch overrideが実効化したことをruntime logで確認できるようにする。
            # 計測値は5秒周期でまとめ、通常運用では追加ログ・時刻計測を行わない。
            self.get_logger().info(
                "mapper callback timing diagnostics ENABLED; "
                "per-frame queue wait and callback timings will be logged"
            )
        self.debug_period_sec = 1.0 / max(float(value("debug_publish_rate")), 0.001)
        # 最初のTF付きdepth処理が完了するまでは空mapを出さない。その後は新規fusionがなくても
        # 固定周期で評価し、観測ageに応じたfeatureのunknown化を止めない。
        self.has_fused_depth = False
        self.processing_times_ms = deque(maxlen=100)
        self.feature_times_ms = deque(maxlen=100)
        self.debug_times_ms = deque(maxlen=100)
        # 有効化された場合だけ、受信間隔・stamp間隔・受信時age・callback占有時間と
        # queue滞留時間を最大200件保持する。5秒ごとに消去し、bag全長に比例する増加を防ぐ。
        self.diagnostic_depth_header_intervals_ms = deque(maxlen=200)
        self.diagnostic_depth_arrival_intervals_ms = deque(maxlen=200)
        self.diagnostic_depth_age_ms = deque(maxlen=200)
        self.diagnostic_depth_callback_ms = deque(maxlen=200)
        self.diagnostic_depth_queue_wait_ms = deque(maxlen=200)
        self.diagnostic_stage2_publish_ms = deque(maxlen=200)
        self.diagnostic_last_depth_stamp_ns = None
        self.diagnostic_last_depth_arrival_sec = None
        self.diagnostic_processed_frames_total = 0
        self.diagnostic_retry_calls = 0
        self.diagnostic_retry_fused_frames = 0
        self.diagnostic_retry_time_ms = 0.0
        self.diagnostic_retry_max_ms = 0.0
        self.last_performance_log = time.monotonic()
        self.dropped_tf = 0
        self.dropped_rate = 0
        self.dropped_queue = 0
        self.dropped_camera_info = 0
        # 直近周期の件数を分け、topic記録Hzとmapper完了Hzを比較する。
        self.window_depth_received = 0
        self.window_depth_fused = 0
        self.window_debug_cycles = 0
        self.window_dropped_tf = 0
        self.window_dropped_rate = 0
        self.window_dropped_queue = 0
        self.window_dropped_camera_info = 0
        self.warned_fallback = False
        self.latest_heading_yaw = 0.0

        self.create_subscription(
            CameraInfo, self.camera_info_topic, self.camera_info_callback, 1
        )
        # 履歴深度とreliabilityだけをparameterから選ぶ。durability等はsensor-data
        # profileのまま。RELIABLEは遅延・再送負荷を増やし得るため既定にはしない。
        sensor_qos = qos_profile_sensor_data
        depth_subscription_qos = QoSProfile(
            history=sensor_qos.history,
            depth=self.depth_subscription_queue_depth,
            reliability=(ReliabilityPolicy.RELIABLE if self.depth_subscription_reliability == "reliable"
                         else ReliabilityPolicy.BEST_EFFORT),
            durability=sensor_qos.durability,
            deadline=sensor_qos.deadline,
            lifespan=sensor_qos.lifespan,
            liveliness=sensor_qos.liveliness,
            liveliness_lease_duration=sensor_qos.liveliness_lease_duration,
            avoid_ros_namespace_conventions=(
                sensor_qos.avoid_ros_namespace_conventions
            ),
        )
        self.depth_subscription = self.create_subscription(
            Image, self.depth_topic, self.depth_callback, depth_subscription_qos
        )
        # 通常時は元のcallbackを直接timerへ登録する。診断時だけwrapperを通して、
        # TF待ちqueueの再確認timerがexecutorを占有する時間も測る。
        retry_callback = (
            self.diagnostic_retry_timer_callback
            if self.diagnostic_callback_timing else self.process_pending
        )
        self.retry_timer = self.create_timer(
            self.tf_retry_period_sec, retry_callback
        )
        self.debug_timer = self.create_timer(
            self.debug_period_sec, self.debug_timer_callback
        )
        # 以下のOccupancyGrid publisherはすべて可視化診断用であり、Nav2 costではない。private
        # nameにして、実験中のAPIを既存planner/localisation interfaceから隔離する。
        self.occupancy_publisher = self.create_publisher(
            OccupancyGrid, "~/elevation_debug", 1
        )
        self.pointcloud_publisher = self.create_publisher(
            PointCloud2, "~/elevation_points_debug", 1
        )
        self.relative_elevation_publisher = self.create_publisher(
            OccupancyGrid, "~/relative_elevation_debug", 1
        )
        self.variance_publisher = self.create_publisher(
            OccupancyGrid, "~/elevation_variance_debug", 1
        )
        self.count_publisher = self.create_publisher(
            OccupancyGrid, "~/observation_count_debug", 1
        )
        self.age_publisher = self.create_publisher(
            OccupancyGrid, "~/observation_age_debug", 1
        )
        self.obstacle_publisher = self.create_publisher(
            OccupancyGrid, "~/obstacle_height_debug", 1
        )
        self.slope_publisher = self.create_publisher(
            OccupancyGrid, "~/slope_debug", 1
        )
        self.roughness_publisher = self.create_publisher(
            OccupancyGrid, "~/roughness_debug", 1
        )
        self.step_height_publisher = self.create_publisher(
            OccupancyGrid, "~/step_height_debug", 1
        )
        self.hazard_publisher = self.create_publisher(
            OccupancyGrid, "~/terrain_hazard_debug", 1
        )
        self.hazard_cause_publisher = self.create_publisher(
            OccupancyGrid, "~/terrain_hazard_cause_debug", 1
        )
        self.hazard_cause_marker_publisher = self.create_publisher(
            Marker, "~/terrain_hazard_cause_markers", 1
        )
        self.get_logger().info(
            "depth-to-elevation mapper ready; all TF lookups use depth stamps; "
            "nominal camera height above ground=%.2f m (Stage 2 reference); "
            "depth QoS KEEP_LAST depth=%d reliability=%s"
            % (
                self.nominal_camera_height_above_ground,
                self.depth_subscription_queue_depth,
                self.depth_subscription_reliability,
            )
        )
        # A/B試験時にYAMLよりlaunch overrideが優先されたことをログで確認する。
        # hazard評価周期はStage 2 debug出力の比較中も2 Hzに固定する。
        self.get_logger().info(
            "mapper experiment settings: tf_retry_rate_hz=%.1f, "
            "debug_publish_rate=%.2f, publish_stage2_debug_layers=%s, "
            "pending_queue_size=%d"
            % (
                self.tf_retry_rate_hz,
                1.0 / max(self.debug_period_sec, 1e-9),
                self.publish_stage2_debug_layers,
                self.pending_queue_size,
            )
        )

    def camera_info_callback(self, message):
        """使用可能なpinhole calibrationだけを保持し、画像サイズは後で照合する。"""
        if message.k[0] > 0.0 and message.k[4] > 0.0:
            self.camera_info = message

    def depth_callback(self, message):
        """入力をrate制限した後、短いexact-TF待ちqueueへ入れる。

        queue内で最も古い画像を捨てることで、一時的なTF停止後に古いdepthを処理するより現在の
        mapを優先する。受理する各画像のpose/time対応を守れるため、最新TFへの置換よりdropが
        安全である。受信数はrate制限前に記録する。
        fusion完了数との比較に使い、入力と処理の欠落箇所を区別する。
        """
        if not self.diagnostic_callback_timing:
            self._depth_callback_impl(message)
            return

        # 画像timestamp間隔はpublisherが生成した周期、arrival間隔はexecutorがcallbackを
        # 開始した周期である。両者の差とheader ageから、受信待ち・callback遅延を推定する。
        callback_started = time.perf_counter()
        arrival_sec = time.monotonic()
        stamp_ns = stamp_to_ns(message.header.stamp)
        if self.diagnostic_last_depth_stamp_ns is not None:
            self.diagnostic_depth_header_intervals_ms.append(
                (stamp_ns - self.diagnostic_last_depth_stamp_ns) / 1e6
            )
            self.diagnostic_depth_arrival_intervals_ms.append(
                (arrival_sec - self.diagnostic_last_depth_arrival_sec) * 1000.0
            )
        self.diagnostic_last_depth_stamp_ns = stamp_ns
        self.diagnostic_last_depth_arrival_sec = arrival_sec
        # ROS clockを使うためbagのuse_sim_timeにも揃う。負値も補正せず記録し、clock不整合を
        # 遅延と誤認しないようにする。
        self.diagnostic_depth_age_ms.append(
            (self.get_clock().now().nanoseconds - stamp_ns) / 1e6
        )
        try:
            self._depth_callback_impl(message)
        finally:
            self.diagnostic_depth_callback_ms.append(
                (time.perf_counter() - callback_started) * 1000.0
            )

    def _depth_callback_impl(self, message):
        """従来の受信・rate gate・FIFO処理。診断の有無でmap入力動作を変えない。"""
        callback_start_ns = time.monotonic_ns() if self.diagnostic_executor_timing else None
        self.window_depth_received += 1
        stamp_ns = stamp_to_ns(message.header.stamp)
        if (
            self.last_processed_stamp_ns >= 0
            and stamp_ns - self.last_processed_stamp_ns < self.minimum_period_ns
        ):
            self.dropped_rate += 1
            self.window_dropped_rate += 1
            return
        self.pending.append((time.monotonic(), message, callback_start_ns))
        while len(self.pending) > self.pending_queue_size:
            self.pending.popleft()
            self.dropped_queue += 1
            self.window_dropped_queue += 1
        self.process_pending()

    @staticmethod
    def _diagnostic_sample_summary(samples):
        """少数の診断sampleをログ向けのmean/max/min文字列へ変換する。"""
        if not samples:
            return "n=0"
        values = np.asarray(samples, dtype=np.float64)
        return "n=%d mean=%.2f max=%.2f min=%.2f ms" % (
            values.size, float(values.mean()), float(values.max()),
            float(values.min()),
        )

    def diagnostic_retry_timer_callback(self):
        """設定周波数のTF-wait retry timerからの処理時間を集計する。"""
        started = time.perf_counter()
        frames_before = self.diagnostic_processed_frames_total
        try:
            self.process_pending()
        finally:
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            self.diagnostic_retry_calls += 1
            self.diagnostic_retry_time_ms += elapsed_ms
            self.diagnostic_retry_max_ms = max(
                self.diagnostic_retry_max_ms, elapsed_ms
            )
            self.diagnostic_retry_fused_frames += (
                self.diagnostic_processed_frames_total - frames_before
            )

    def intrinsics_for(self, message):
        """この画像geometryに対応する場合だけcalibrationを返す。

        EEPROM fallbackはCameraInfoを持たない古いbag専用である。別streamへ640x400の
        calibrationを暗黙適用しないよう、設定済みwidth/heightでguardする。
        """
        info = self.camera_info
        if info is not None and info.width == message.width and info.height == message.height:
            return float(info.k[0]), float(info.k[4]), float(info.k[2]), float(info.k[5])
        fx, fy, cx, cy, width, height = self.fallback
        if self.allow_fallback_intrinsics and width == message.width and height == message.height:
            if not self.warned_fallback:
                self.get_logger().warn(
                    "CameraInfo unavailable; using configured EEPROM fallback intrinsics"
                )
                self.warned_fallback = True
            return fx, fy, cx, cy
        return None

    def process_pending(self):
        """exactな入力が揃ったqueue画像をtimestamp順に処理する。

        queue先頭は後続frameを短時間blockする。これによりfusionの時間順を保ち、bag replay中の
        timeout方針も決定的になる。time zero（最新TF）でのlookupは許可しない。
        """
        if self.tf_listener_worker is not None and self.tf_listener_worker.error is not None:
            raise RuntimeError("TF worker failed") from self.tf_listener_worker.error
        while self.pending:
            arrival, message, callback_start_ns = self.pending[0]
            intrinsics = self.intrinsics_for(message)
            if intrinsics is None:
                if time.monotonic() - arrival <= self.tf_wait_timeout:
                    return
                self.pending.popleft()
                self.dropped_camera_info += 1
                self.window_dropped_camera_info += 1
                self.get_logger().warn("dropping depth frame: no matching CameraInfo")
                continue
            source_frame = self.camera_frame_override or message.header.frame_id
            stamp = Time.from_msg(message.header.stamp)
            try:
                camera_tf = self.tf_buffer.lookup_transform(
                    self.map_frame, source_frame, stamp
                )
                base_tf = self.tf_buffer.lookup_transform(
                    self.map_frame, self.base_frame, stamp
                )
            except TransformException as error:
                if time.monotonic() - arrival <= self.tf_wait_timeout:
                    return
                self.pending.popleft()
                self.dropped_tf += 1
                self.window_dropped_tf += 1
                self.get_logger().warn(
                    "dropping depth frame after timestamped TF timeout: " + str(error)
                )
                continue
            self.pending.popleft()
            if self.diagnostic_callback_timing:
                # enqueueからCameraInfo/exact TFが揃い、frame処理を開始できるまでの時間。
                # callback内ですぐ処理された場合は短く、TF待ちtimerで再試行された場合は
                # その待ち時間とFIFO先行frameによる滞留も含む。
                self.diagnostic_depth_queue_wait_ms.append(
                    (time.monotonic() - arrival) * 1000.0
                )
            # callback開始時刻をpending画像と一緒に運ぶ。retry timerで後から融合しても
            # 別画像のcallback時刻やtimer開始時刻に置き換えない。
            fusion_start_ns = time.monotonic_ns() if callback_start_ns is not None else None
            self.process_frame(message, intrinsics, camera_tf, base_tf,
                               callback_start_ns, fusion_start_ns,
                               None if fusion_start_ns is None else
                               (fusion_start_ns/1e9-arrival)*1000.0)

    def _update_grid(self, points_camera, points_map, stamp_ns, camera_tf,
                     pixel_u, pixel_v, axial_depth):
        """時間融合する地図では、距離に応じた分散と地面の基準高さを求める。"""
        # OAKのaxial depthをEuclidean optical-frame rangeへ変換する。単純な`a+b*r^2`
        # modelは意図的に保守的である。遠方sampleがcellを支配しないようにするもので、
        # 校正済みOAK-D noise modelを主張するものではない。
        ranges = np.linalg.norm(points_camera, axis=1)
        point_variance = (
            self.measurement_variance
            + self.depth_variance_per_meter_sq * ranges * ranges
        )
        # `camera_z - nominal height`は、この画像stampにおける水平groundの期待odom zで
        # ある。これを差し引くと、元のodom-z mapを変更せずにlocal-height layerを作れる。
        relative_offset = (
            self.nominal_camera_height_above_ground
            - camera_tf.transform.translation.z
        )
        return self.grid.fuse_points(
            points_map[:, 0], points_map[:, 1], points_map[:, 2], stamp_ns,
            self.ground_merge_threshold, self.obstacle_min_height,
            point_variance, relative_offset, self.observation_decay_time,
            pixel_u=pixel_u if self.forensic_enabled else None,
            pixel_v=pixel_v if self.forensic_enabled else None,
            axial_depth=axial_depth if self.forensic_enabled else None,
            source_pose=self.latest_base_pose if self.forensic_enabled else None,
        )

    def process_frame(self, message, intrinsics, camera_tf, base_tf,
                      callback_start_ns=None, fusion_start_ns=None, queue_wait_ms=None):
        """1画像をback-projectし、そのstampでtransformしてcellへfusionする。"""
        started = time.perf_counter()
        stamp_ns = stamp_to_ns(message.header.stamp)
        if (
            self.last_processed_stamp_ns >= 0
            and stamp_ns - self.last_processed_stamp_ns < self.minimum_period_ns
        ):
            self.dropped_rate += 1
            self.window_dropped_rate += 1
            return
        self.last_processed_stamp_ns = stamp_ns

        fx, fy, cx, cy = intrinsics
        sampled = sampled_points(
            message, fx, fy, cx, cy, self.pixel_stride,
            self.min_depth, self.max_depth,
            return_pixels=self.forensic_enabled,
        )
        if self.forensic_enabled:
            points_camera, pixel_u, pixel_v, axial_depth = sampled
        else:
            points_camera = sampled
        # base poseはcamera_tfと同じ画像stampから得る。そのXYでrolling windowをrecenterし、
        # yawはStage 3 step cueのsupport方向gateにだけ使う。追加のmap transformではない。
        translation = base_tf.transform.translation
        self.latest_heading_yaw = yaw_from_quaternion(base_tf.transform.rotation)
        if self.forensic_enabled:
            q = base_tf.transform.rotation
            base_roll = float(np.arctan2(
                2.0 * (q.w * q.x + q.y * q.z),
                1.0 - 2.0 * (q.x * q.x + q.y * q.y),
            ))
            base_pitch = float(np.arcsin(np.clip(
                2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0,
            )))
            self.latest_base_pose = (
                translation.x, translation.y, translation.z,
                base_roll, base_pitch, self.latest_heading_yaw,
            )
        self.grid.recenter(translation.x, translation.y)
        if points_camera.size:
            points_map = transform_points(points_camera, camera_tf.transform)
            observed_cells = self._update_grid(
                points_camera, points_map, stamp_ns, camera_tf,
                pixel_u if self.forensic_enabled else None,
                pixel_v if self.forensic_enabled else None,
                axial_depth if self.forensic_enabled else None)
            if self.forensic_frame_events:
                self.write_forensic_frame_events(
                    stamp_ns, points_map, pixel_u, pixel_v, axial_depth,
                    intrinsics, camera_tf.transform,
                )
        else:
            observed_cells = 0

        if self.replay_trace is not None:
            self.replay_trace.fusion(stamp_ns, message.header.frame_id, intrinsics,
                                     message.width, message.height, camera_tf, base_tf)

        if callback_start_ns is not None:
            # grid更新（診断用forensic処理を含む）が戻った境界を記録する。
            # counter更新・性能ログ・後続hazard評価はこの完了時刻に含めない。
            completed_ns = time.monotonic_ns()
            completed_wall_ns = time.time_ns()
            self.diagnostic_fusion_events.append({
                "record_type": "fusion", "monotonic_ns": completed_ns,
                "message_stamp_ns": stamp_to_ns(message.header.stamp),
                "callback_start_monotonic_ns": callback_start_ns,
                "fusion_end_monotonic_ns": completed_ns,
                "fusion_end_wall_time_ns": completed_wall_ns,
                "header_to_fusion_ms": (completed_wall_ns-stamp_to_ns(message.header.stamp))/1e6,
                "header_to_callback_ms": (completed_wall_ns-completed_ns+callback_start_ns
                                          -stamp_to_ns(message.header.stamp))/1e6,
                "callback_to_fusion_ms": (completed_ns-callback_start_ns)/1e6,
                "queue_wait_ms": queue_wait_ms,
                "fusion_processing_ms": (completed_ns-fusion_start_ns)/1e6,
            })

        # callback受信数と分け、TF lookupとdepth fusion完了後に数える。
        # 受信Hzとの差から、callback以降でdropした件数を確認できる。
        self.window_depth_fused += 1
        # depthが一時的に途切れても、以後は固定周期snapshotでcell ageを進められる。
        # timer自体は最初のTF付きdepth処理が終わるまでは抑止する。
        self.has_fused_depth = True
        if self.diagnostic_callback_timing:
            self.diagnostic_processed_frames_total += 1

        # Hazard計算・debug message生成はdepth callbackに直結させず、2 Hz timerへ委譲する。
        # timerはmap変更通知を待たず、融合処理と同じexecutor内で最新gridを周期評価する。
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        self.processing_times_ms.append(elapsed_ms)
        now = time.monotonic()
        if now - self.last_performance_log >= self.performance_log_period:
            values = np.asarray(self.processing_times_ms)
            feature_values = np.asarray(self.feature_times_ms)
            debug_values = np.asarray(self.debug_times_ms)
            window_duration = max(now - self.last_performance_log, 1e-3)
            diagnostic_suffix = ""
            if self.diagnostic_callback_timing:
                tf_stats = self.tf_listener.take_diagnostics()
                dynamic_occupancy = (
                    100.0 * tf_stats["dynamic_time_ms"]
                    / (window_duration * 1000.0)
                )
                static_occupancy = (
                    100.0 * tf_stats["static_time_ms"]
                    / (window_duration * 1000.0)
                )
                retry_occupancy = (
                    100.0 * self.diagnostic_retry_time_ms
                    / (window_duration * 1000.0)
                )
                diagnostic_suffix = (
                    "; diag depth_header_dt=[%s], depth_arrival_dt=[%s], "
                    "depth_age=[%s], depth_callback=[%s], depth_queue_wait=[%s], "
                    "stage2_debug_publish=[%s]; "
                    "tf=%d msg/%.1f s, %d transform/%.1f s, "
                    "cb=%.3f ms mean/%.3f ms max/%.1f%% one-core; "
                    "tf_static=%d msg/%.1f s, %d transform/%.1f s, "
                    "cb=%.3f ms mean/%.3f ms max/%.1f%% one-core; "
                    "retry_timer=%.1f call/s, %.1f fused frame/s, "
                    "cb=%.3f ms mean/%.3f ms max/%.1f%% one-core"
                    % (
                        self._diagnostic_sample_summary(
                            self.diagnostic_depth_header_intervals_ms
                        ),
                        self._diagnostic_sample_summary(
                            self.diagnostic_depth_arrival_intervals_ms
                        ),
                        self._diagnostic_sample_summary(self.diagnostic_depth_age_ms),
                        self._diagnostic_sample_summary(
                            self.diagnostic_depth_callback_ms
                        ),
                        self._diagnostic_sample_summary(
                            self.diagnostic_depth_queue_wait_ms
                        ),
                        self._diagnostic_sample_summary(
                            self.diagnostic_stage2_publish_ms
                        ),
                        tf_stats["dynamic_calls"],
                        tf_stats["dynamic_calls"] / window_duration,
                        tf_stats["dynamic_transforms"],
                        tf_stats["dynamic_transforms"] / window_duration,
                        tf_stats["dynamic_time_ms"]
                        / max(tf_stats["dynamic_calls"], 1),
                        tf_stats["dynamic_max_ms"],
                        dynamic_occupancy,
                        tf_stats["static_calls"],
                        tf_stats["static_calls"] / window_duration,
                        tf_stats["static_transforms"],
                        tf_stats["static_transforms"] / window_duration,
                        tf_stats["static_time_ms"]
                        / max(tf_stats["static_calls"], 1),
                        tf_stats["static_max_ms"],
                        static_occupancy,
                        self.diagnostic_retry_calls / window_duration,
                        self.diagnostic_retry_fused_frames / window_duration,
                        self.diagnostic_retry_time_ms
                        / max(self.diagnostic_retry_calls, 1),
                        self.diagnostic_retry_max_ms,
                        retry_occupancy,
                    )
                )
            self.get_logger().info(
                "terrain %.1f s window: depth_cb=%.2f Hz, fusion=%.2f Hz, "
                "snapshot=%.2f Hz, drops(rate/tf/queue/info)="
                "%d/%d/%d/%d; "
                "frame %.2f ms mean / %.2f ms max, feature %.2f ms mean, "
                "debug %.2f ms mean / %.2f ms max, sampled=%d, cells=%d%s"
                % (
                    window_duration,
                    self.window_depth_received / window_duration,
                    self.window_depth_fused / window_duration,
                    self.window_debug_cycles / window_duration,
                    self.window_dropped_rate,
                    self.window_dropped_tf,
                    self.window_dropped_queue,
                    self.window_dropped_camera_info,
                    float(values.mean()), float(values.max()),
                    float(feature_values.mean()) if feature_values.size else 0.0,
                    float(debug_values.mean()) if debug_values.size else 0.0,
                    float(debug_values.max()) if debug_values.size else 0.0,
                    points_camera.shape[0], observed_cells,
                    diagnostic_suffix,
                )
            )
            self.last_performance_log = now
            self.window_depth_received = 0
            self.window_depth_fused = 0
            self.window_debug_cycles = 0
            self.window_dropped_tf = 0
            self.window_dropped_rate = 0
            self.window_dropped_queue = 0
            self.window_dropped_camera_info = 0
            if self.diagnostic_callback_timing:
                self.diagnostic_depth_header_intervals_ms.clear()
                self.diagnostic_depth_arrival_intervals_ms.clear()
                self.diagnostic_depth_age_ms.clear()
                self.diagnostic_depth_callback_ms.clear()
                self.diagnostic_depth_queue_wait_ms.clear()
                self.diagnostic_stage2_publish_ms.clear()
                self.diagnostic_retry_calls = 0
                self.diagnostic_retry_fused_frames = 0
                self.diagnostic_retry_time_ms = 0.0
                self.diagnostic_retry_max_ms = 0.0

    @staticmethod
    def forensic_event_fields():
        """毎depth処理の対象cell更新と撮像時刻TFを保存するCSV列。"""
        return [
            "source_stamp_ns", "odom_cell_x", "odom_cell_y", "sample_count",
            "frame_min_world_z_m", "frame_max_world_z_m", "fusion_mode",
            "ground_before_m", "ground_after_m", "relative_before_m",
            "relative_after_m", "base_x_m", "base_y_m", "base_z_m",
            "base_roll_rad", "base_pitch_rad", "base_yaw_rad",
            "camera_x_m", "camera_y_m", "camera_z_m", "camera_qx",
            "camera_qy", "camera_qz", "camera_qw", "fx", "fy", "cx", "cy",
        ]

    @staticmethod
    def forensic_pixel_fields():
        """対象cellに入った間引き済みraw depth候補点のCSV列。"""
        return [
            "source_stamp_ns", "odom_cell_x", "odom_cell_y", "pixel_u",
            "pixel_v", "axial_depth_m", "world_x_m", "world_y_m", "world_z_m",
        ]

    def write_forensic_frame_events(
            self, stamp_ns, points_map, pixel_u, pixel_v, axial_depth,
            intrinsics, camera_tf):
        """対象odom cellへの全depth更新を、次frameに上書きされる前に書き出す。

        処理済みframeに限るためrate/TF dropした画像は数えない。pixel CSVはstride後の
        点だけを含む。通常運用ではこの関数へ到達せず、追加の全点cell計算も発生しない。
        """
        targets = self.forensic_frame_target_cells
        if not targets:
            return
        grid = self.grid
        observed = grid.last_frame_observed_slots
        selected = [
            (int(grid.world_x[slot]), int(grid.world_y[slot]), int(slot))
            for slot in observed
            if (int(grid.world_x[slot]), int(grid.world_y[slot])) in targets
        ]
        if not selected:
            return
        # 同じ5 cm cellに入った候補の全zとpixelを保存し、後からmedianや
        # ray再投影を正確に試せるようにする。対象が少数なのでPython側の走査を限定できる。
        cell_x = np.floor(points_map[:, 0] / grid.resolution).astype(np.int64)
        cell_y = np.floor(points_map[:, 1] / grid.resolution).astype(np.int64)
        source = grid.last_source
        t = camera_tf.translation
        q = camera_tf.rotation
        fx, fy, cx, cy = intrinsics
        bx, by, bz, br, bp, byaw = self.latest_base_pose
        for x, y, slot in selected:
            self.forensic_events_writer.writerow({
                "source_stamp_ns": stamp_ns, "odom_cell_x": x, "odom_cell_y": y,
                "sample_count": int(source["sample_count"][slot]),
                "frame_min_world_z_m": float(source["min_world_z"][slot]),
                "frame_max_world_z_m": float(source["max_world_z"][slot]),
                "fusion_mode": int(source["fusion_mode"][slot]),
                "ground_before_m": float(source["ground_before"][slot]),
                "ground_after_m": float(source["ground_after"][slot]),
                "relative_before_m": float(source["relative_before"][slot]),
                "relative_after_m": float(source["relative_after"][slot]),
                "base_x_m": bx, "base_y_m": by, "base_z_m": bz,
                "base_roll_rad": br, "base_pitch_rad": bp, "base_yaw_rad": byaw,
                "camera_x_m": t.x, "camera_y_m": t.y, "camera_z_m": t.z,
                "camera_qx": q.x, "camera_qy": q.y, "camera_qz": q.z,
                "camera_qw": q.w, "fx": fx, "fy": fy, "cx": cx, "cy": cy,
            })
            indices = np.flatnonzero((cell_x == x) & (cell_y == y))
            for index in indices:
                self.forensic_pixels_writer.writerow({
                    "source_stamp_ns": stamp_ns, "odom_cell_x": x,
                    "odom_cell_y": y, "pixel_u": int(pixel_u[index]),
                    "pixel_v": int(pixel_v[index]),
                    "axial_depth_m": float(axial_depth[index]),
                    "world_x_m": float(points_map[index, 0]),
                    "world_y_m": float(points_map[index, 1]),
                    "world_z_m": float(points_map[index, 2]),
                })
        # launch停止でNode.destroy_node()が呼ばれない場合もある。診断は少数cellに
        # 限定したoffline実行なので、各対象frameの終わりに両CSVを同期して末尾欠落を防ぐ。
        self.forensic_events_file.flush()
        self.forensic_pixels_file.flush()

    @staticmethod
    def forensic_cell_fields():
        """hazard cellごとに一行保存するCSV列を返す。"""
        return [
            "map_stamp_ns", "cell_i", "cell_j", "odom_cell_x", "odom_cell_y",
            "cell_center_x_m", "cell_center_y_m", "forward_m", "lateral_m",
            "hazard", "max_cause", "slope_deg", "roughness_m", "step_m",
            "obstacle_m", "plane_support_count", "step_front_support",
            "step_rear_support", "plane_a", "plane_b", "plane_c",
            "residual_rms_m", "residual_min_m", "residual_max_m",
            "cumulative_observation_count", "cell_age_s", "latest_source_stamp_ns",
            "latest_source_age_s", "frame_sample_count", "frame_min_world_z_m",
            "frame_max_world_z_m", "frame_min_pixel_u", "frame_min_pixel_v",
            "frame_min_axial_depth_m", "frame_max_pixel_u", "frame_max_pixel_v",
            "frame_max_axial_depth_m", "ground_before_fusion_m",
            "ground_after_fusion_m", "relative_ground_before_m",
            "relative_ground_after_m", "fusion_mode", "capture_base_x_m",
            "capture_base_y_m", "capture_base_z_m", "capture_roll_deg",
            "capture_pitch_deg", "capture_yaw_deg",
            "previous_ground_input_stamp_ns", "previous_ground_input_world_z_m",
            "previous_ground_input_relative_z_m", "previous_ground_input_pixel_u",
            "previous_ground_input_pixel_v", "previous_ground_input_depth_m",
            "previous_ground_input_base_z_m", "previous_ground_input_roll_deg",
            "previous_ground_input_pitch_deg", "previous_ground_input_yaw_deg",
            "last_accepted_ground_input_stamp_ns", "last_accepted_ground_input_world_z_m",
            "last_accepted_ground_input_relative_z_m", "last_accepted_ground_input_pixel_u",
            "last_accepted_ground_input_pixel_v", "last_accepted_ground_input_depth_m",
            "last_accepted_ground_input_base_z_m", "last_accepted_ground_input_roll_deg",
            "last_accepted_ground_input_pitch_deg", "last_accepted_ground_input_yaw_deg",
        ]

    @staticmethod
    def forensic_support_fields():
        """平面fit支持点ごとの生値・残差を保存するCSV列を返す。"""
        return [
            "map_stamp_ns", "target_cell_x", "target_cell_y", "target_hazard",
            "target_max_cause", "support_cell_x", "support_cell_y", "dx_cells",
            "dy_cells", "relative_elevation_m", "age_s", "plane_residual_m",
            "frame_sample_count", "frame_min_world_z_m", "frame_max_world_z_m",
            "frame_min_pixel_u", "frame_min_pixel_v", "frame_min_axial_depth_m",
            "frame_max_pixel_u", "frame_max_pixel_v", "frame_max_axial_depth_m",
            "ground_before_fusion_m", "ground_after_fusion_m", "fusion_mode",
            "latest_source_stamp_ns", "capture_base_x_m", "capture_base_y_m",
            "capture_base_z_m", "capture_roll_deg", "capture_pitch_deg",
            "capture_yaw_deg",
        ]

    @staticmethod
    def _csv_value(value):
        """NaN/Infやunknown sentinelを空欄にし、numpy scalarをCSV互換値にする。"""
        if isinstance(value, (float, np.floating)):
            return float(value) if np.isfinite(value) else ""
        if isinstance(value, (int, np.integer)):
            return int(value)
        return value

    def write_forensic_diagnostics(self, stamp, layers, features):
        """現在の黒hazardと平面supportだけをpixel由来までたどって追記する。

        この処理は`forensic_output_dir`指定時だけ呼ばれる。ROIはロボット前方4.5 m以内、
        左右0.60 mに限定し、地図全域の大量な点・ROS message生成を避ける。
        """
        if not self.forensic_enabled or self.latest_base_pose is None:
            return
        hazard = features["hazard"]
        if self.forensic_target_spatial_cells:
            # 追跡対象の同じ絶対odom-cellを時系列に見るmode。hazardの有無に関係なく
            # 観測済みcellを出し、黒になる直前のground fusion履歴も残す。
            abs_x = self.grid.origin_cell_x + np.arange(self.grid.width, dtype=np.int64)
            abs_y = self.grid.origin_cell_y + np.arange(self.grid.height, dtype=np.int64)
            world_x, world_y = np.meshgrid(abs_x, abs_y)
            target_mask = np.zeros((self.grid.height, self.grid.width), dtype=np.bool_)
            for target_x, target_y in self.forensic_target_spatial_cells:
                local_x = target_x - self.grid.origin_cell_x
                local_y = target_y - self.grid.origin_cell_y
                slot = (np.mod(target_y, self.grid.height) * self.grid.width
                        + np.mod(target_x, self.grid.width))
                if (0 <= local_x < self.grid.width and 0 <= local_y < self.grid.height
                        and self.grid.world_x[slot] == target_x
                        and self.grid.world_y[slot] == target_y
                        and self.grid.observation_count[slot] > 0):
                    target_mask[local_y, local_x] = True
            rows, cols = np.nonzero(target_mask)
        else:
            rows, cols = np.nonzero(np.isfinite(hazard) & (hazard >= 1.0))
        if rows.size == 0:
            return

        base_x, base_y, _base_z, base_roll, base_pitch, base_yaw = self.latest_base_pose
        center_x = self.grid.origin_x + (cols + 0.5) * self.grid.resolution
        center_y = self.grid.origin_y + (rows + 0.5) * self.grid.resolution
        dx = center_x - base_x
        dy = center_y - base_y
        forward = dx * np.cos(base_yaw) + dy * np.sin(base_yaw)
        lateral = -dx * np.sin(base_yaw) + dy * np.cos(base_yaw)
        if self.forensic_target_cells or self.forensic_target_spatial_cells:
            # 2段階replayでは経路評価が選んだ正確なmap stampとabsolute cellのみを残す。
            absolute_x = self.grid.origin_cell_x + cols
            absolute_y = self.grid.origin_cell_y + rows
            if self.forensic_target_spatial_cells:
                # 時刻stampのないtargetは危険セルでなくても全観測時点で書く。
                selected = np.ones(rows.size, dtype=np.bool_)
            else:
                selected = np.fromiter(
                    ((stamp_to_ns(stamp), int(cell_x), int(cell_y))
                     in self.forensic_target_cells
                     for cell_x, cell_y in zip(absolute_x, absolute_y)),
                    dtype=np.bool_, count=rows.size,
                )
        else:
            selected = (
                (forward >= self.forensic_roi_forward_min_m)
                & (forward <= self.forensic_roi_forward_max_m)
                & (np.abs(lateral) <= self.forensic_roi_half_width_m)
            )
        rows, cols = rows[selected], cols[selected]
        center_x, center_y = center_x[selected], center_y[selected]
        forward, lateral = forward[selected], lateral[selected]
        if rows.size == 0:
            return

        source = self.grid.forensic_layers()
        stamp_ns = stamp_to_ns(stamp)
        resolution = self.grid.resolution
        radius = max(1, self.feature_neighborhood_radius_cells)
        relative = layers["relative_elevation"]
        age = layers["age_seconds"]
        fresh = (np.isfinite(relative) & np.isfinite(age)
                 & (age <= self.feature_max_observation_age))
        origin_cell_x = self.grid.origin_cell_x
        origin_cell_y = self.grid.origin_cell_y

        for row, col, world_x, world_y, fwd, lat in zip(
                rows, cols, center_x, center_y, forward, lateral):
            cell_x = origin_cell_x + int(col)
            cell_y = origin_cell_y + int(row)
            src = {name: values[row, col] for name, values in source.items()}
            source_stamp = int(src["stamp_ns"])
            cell_row = {
                "map_stamp_ns": stamp_ns,
                "cell_i": int(col), "cell_j": int(row),
                "odom_cell_x": cell_x, "odom_cell_y": cell_y,
                "cell_center_x_m": float(world_x), "cell_center_y_m": float(world_y),
                "forward_m": float(fwd), "lateral_m": float(lat),
                "hazard": self._csv_value(hazard[row, col]),
                "max_cause": int(features["max_cause"][row, col]),
                "slope_deg": self._csv_value(features["slope_deg"][row, col]),
                "roughness_m": self._csv_value(features["roughness"][row, col]),
                "step_m": self._csv_value(features["step_height"][row, col]),
                "obstacle_m": self._csv_value(layers["obstacle_height"][row, col]),
                "plane_support_count": int(features["support_count"][row, col]),
                "step_front_support": int(features["step_support_forward"][row, col]),
                "step_rear_support": int(features["step_support_rear"][row, col]),
                "plane_a": self._csv_value(features["plane_a"][row, col]),
                "plane_b": self._csv_value(features["plane_b"][row, col]),
                "plane_c": self._csv_value(features["plane_c"][row, col]),
                "residual_rms_m": self._csv_value(features["residual_rms"][row, col]),
                "residual_min_m": self._csv_value(features["residual_min"][row, col]),
                "residual_max_m": self._csv_value(features["residual_max"][row, col]),
                "cumulative_observation_count": int(layers["count"][row, col]),
                "cell_age_s": self._csv_value(age[row, col]),
                "latest_source_stamp_ns": source_stamp,
                "latest_source_age_s": max(0.0, (stamp_ns - source_stamp) / 1e9),
                "frame_sample_count": int(src["sample_count"]),
                "frame_min_world_z_m": self._csv_value(src["min_world_z"]),
                "frame_max_world_z_m": self._csv_value(src["max_world_z"]),
                "frame_min_pixel_u": self._csv_value(src["min_pixel_u"]),
                "frame_min_pixel_v": self._csv_value(src["min_pixel_v"]),
                "frame_min_axial_depth_m": self._csv_value(src["min_depth_m"]),
                "frame_max_pixel_u": self._csv_value(src["max_pixel_u"]),
                "frame_max_pixel_v": self._csv_value(src["max_pixel_v"]),
                "frame_max_axial_depth_m": self._csv_value(src["max_depth_m"]),
                "ground_before_fusion_m": self._csv_value(src["ground_before"]),
                "ground_after_fusion_m": self._csv_value(src["ground_after"]),
                "relative_ground_before_m": self._csv_value(src["relative_before"]),
                "relative_ground_after_m": self._csv_value(src["relative_after"]),
                "fusion_mode": int(src["fusion_mode"]),
                "capture_base_x_m": float(src["base_x"]),
                "capture_base_y_m": float(src["base_y"]),
                "capture_base_z_m": float(src["base_z"]),
                "capture_roll_deg": float(np.degrees(src["base_roll"])),
                "capture_pitch_deg": float(np.degrees(src["base_pitch"])),
                "capture_yaw_deg": float(np.degrees(src["base_yaw"])),
            }
            # fusion前に保存しておいた旧accepted sampleと、fusion後の最新accepted inputを
            # 出す。mode 0なら最新accepted inputは以前のままなので、現在frame candidateと
            # 比較して棄却理由を追いやすい。平均値そのものの全入力履歴ではない点に注意する。
            for prefix, output_prefix in (
                    ("previous_ground_input_", "previous_ground_input_"),
                    ("ground_input_", "last_accepted_ground_input_")):
                cell_row[output_prefix + "stamp_ns"] = self._csv_value(
                    src[prefix + "stamp_ns"])
                cell_row[output_prefix + "world_z_m"] = self._csv_value(
                    src[prefix + "world_z"])
                cell_row[output_prefix + "relative_z_m"] = self._csv_value(
                    src[prefix + "relative_z"])
                cell_row[output_prefix + "pixel_u"] = self._csv_value(
                    src[prefix + "pixel_u"])
                cell_row[output_prefix + "pixel_v"] = self._csv_value(
                    src[prefix + "pixel_v"])
                cell_row[output_prefix + "depth_m"] = self._csv_value(
                    src[prefix + "depth_m"])
                cell_row[output_prefix + "base_z_m"] = self._csv_value(
                    src[prefix + "base_z"])
                cell_row[output_prefix + "roll_deg"] = self._csv_value(
                    np.degrees(src[prefix + "base_roll"]))
                cell_row[output_prefix + "pitch_deg"] = self._csv_value(
                    np.degrees(src[prefix + "base_pitch"]))
                cell_row[output_prefix + "yaw_deg"] = self._csv_value(
                    np.degrees(src[prefix + "base_yaw"]))
                if cell_row[output_prefix + "stamp_ns"] == 0:
                    cell_row[output_prefix + "stamp_ns"] = ""
                for pixel_column in ("pixel_u", "pixel_v"):
                    if cell_row[output_prefix + pixel_column] == -1:
                        cell_row[output_prefix + pixel_column] = ""
            self.forensic_cells_writer.writerow(cell_row)

            # 目標cellの平面を作った「同じ時点でfreshな近傍」だけを書き、各残差を再計算。
            a = features["plane_a"][row, col]
            b = features["plane_b"][row, col]
            c = features["plane_c"][row, col]
            for support_row in range(max(0, int(row) - radius),
                                     min(self.grid.height, int(row) + radius + 1)):
                for support_col in range(max(0, int(col) - radius),
                                         min(self.grid.width, int(col) + radius + 1)):
                    if not fresh[support_row, support_col]:
                        continue
                    sx = origin_cell_x + support_col
                    sy = origin_cell_y + support_row
                    offset_x = support_col - int(col)
                    offset_y = support_row - int(row)
                    residual = ""
                    if np.isfinite(a) and np.isfinite(b) and np.isfinite(c):
                        residual = float(
                            relative[support_row, support_col]
                            - (a * offset_x * resolution
                               + b * offset_y * resolution + c)
                        )
                    neighbor = {name: values[support_row, support_col]
                                for name, values in source.items()}
                    self.forensic_support_writer.writerow({
                        "map_stamp_ns": stamp_ns,
                        "target_cell_x": cell_x, "target_cell_y": cell_y,
                        "target_hazard": float(hazard[row, col]),
                        "target_max_cause": int(features["max_cause"][row, col]),
                        "support_cell_x": sx, "support_cell_y": sy,
                        "dx_cells": offset_x, "dy_cells": offset_y,
                        "relative_elevation_m": float(relative[support_row, support_col]),
                        "age_s": float(age[support_row, support_col]),
                        "plane_residual_m": residual,
                        "frame_sample_count": int(neighbor["sample_count"]),
                        "frame_min_world_z_m": self._csv_value(neighbor["min_world_z"]),
                        "frame_max_world_z_m": self._csv_value(neighbor["max_world_z"]),
                        "frame_min_pixel_u": self._csv_value(neighbor["min_pixel_u"]),
                        "frame_min_pixel_v": self._csv_value(neighbor["min_pixel_v"]),
                        "frame_min_axial_depth_m": self._csv_value(neighbor["min_depth_m"]),
                        "frame_max_pixel_u": self._csv_value(neighbor["max_pixel_u"]),
                        "frame_max_pixel_v": self._csv_value(neighbor["max_pixel_v"]),
                        "frame_max_axial_depth_m": self._csv_value(neighbor["max_depth_m"]),
                        "ground_before_fusion_m": self._csv_value(neighbor["ground_before"]),
                        "ground_after_fusion_m": self._csv_value(neighbor["ground_after"]),
                        "fusion_mode": int(neighbor["fusion_mode"]),
                        "latest_source_stamp_ns": int(neighbor["stamp_ns"]),
                        "capture_base_x_m": self._csv_value(neighbor["base_x"]),
                        "capture_base_y_m": self._csv_value(neighbor["base_y"]),
                        "capture_base_z_m": self._csv_value(neighbor["base_z"]),
                        "capture_roll_deg": self._csv_value(
                            np.degrees(neighbor["base_roll"])),
                        "capture_pitch_deg": self._csv_value(
                            np.degrees(neighbor["base_pitch"])),
                        "capture_yaw_deg": self._csv_value(
                            np.degrees(neighbor["base_yaw"])),
                    })

        # 2 Hzのpublish単位でflushし、bag再生が中断しても診断結果を残す。
        self.forensic_cells_file.flush()
        self.forensic_support_file.flush()

    def debug_timer_callback(self):
        """最初のfusion後、timer周期でterrain/Hazard snapshotを作る。

        callback内で重いfeature計算を行うとdepth画像headerのjitterがsnapshot頻度へ伝播する。
        ROS timerで周期を決め、timer時刻でlayer ageとdebug message stampを評価する。新しいdepth
        fusionがないtickも省略しない。欠測中にobservation ageだけ進みfeatureがunknownになる状態も
        publishでき、古いHazard mapが更新されないまま残ることを防ぐ。
        executorは通常single-threadedなので、grid更新処理とsnapshot読み出しは直列に保たれる。
        """
        if not self.has_fused_depth:
            return

        stamp = self.get_clock().now().to_msg()
        debug_started = time.perf_counter()
        self.publish_debug(stamp)
        if getattr(self, "replay_trace", None) is not None:
            self.replay_trace.snapshot(stamp_to_ns(stamp))
        self.debug_times_ms.append(
            (time.perf_counter() - debug_started) * 1000.0
        )
        self.window_debug_cycles += 1

    def publish_debug(self, stamp):
        """一貫したgrid snapshotから低rateの検査layerをpublishする。"""
        layers = self.grid.stage2_layers(
            self.measurement_variance, stamp_to_ns(stamp),
            self.obstacle_confidence_min, self.observation_decay_time,
            include_accepted_ground_age=(
                self.feature_max_accepted_ground_age > 0.0
            ),
        )
        elevation = layers["elevation"]
        valid = layers["count"] > 0
        if self.publish_debug_occupancy:
            self.occupancy_publisher.publish(self.make_debug_grid(
                stamp, elevation, valid, self.debug_elevation_min,
                self.debug_elevation_max,
            ))
            if self.publish_stage2_debug_layers:
                # Stage 2 snapshot配列はhazard計算でも利用するため共通で取得済み。
                # この区間は5個のOccupancyGrid生成とpublish呼び出しだけを計測し、
                # A/Bでlayer出力を止めた効果をfeature計算時間と分けて見る。
                stage2_started = (
                    time.perf_counter()
                    if self.diagnostic_callback_timing else None
                )
                try:
                    self.relative_elevation_publisher.publish(self.make_debug_grid(
                        stamp, layers["relative_elevation"], valid,
                        self.debug_relative_elevation_min,
                        self.debug_relative_elevation_max,
                    ))
                    self.variance_publisher.publish(self.make_debug_grid(
                        stamp, layers["variance"], valid, 0.0,
                        self.debug_variance_max,
                    ))
                    self.count_publisher.publish(self.make_debug_grid(
                        stamp, layers["count"].astype(np.float32), valid, 0.0,
                        float(max(1, self.debug_count_saturation)),
                    ))
                    self.age_publisher.publish(self.make_debug_grid(
                        stamp, layers["age_seconds"], valid, 0.0,
                        self.debug_age_max,
                    ))
                    obstacle_valid = np.isfinite(layers["obstacle_height"])
                    self.obstacle_publisher.publish(self.make_debug_grid(
                        stamp, layers["obstacle_height"], obstacle_valid, 0.0,
                        self.debug_obstacle_height_max,
                    ))
                finally:
                    if stage2_started is not None:
                        self.diagnostic_stage2_publish_ms.append(
                            (time.perf_counter() - stage2_started) * 1000.0
                        )
            if self.publish_stage3_debug_layers:
                # featureにはrelative elevationを使い、common-mode odom-z offsetがterrain
                # shapeに見えることを抑える。局所平面supportが不足してもobstacle evidenceは
                # 独立に有効であり、compute_terrain_features()がそのように扱う。
                feature_started = time.perf_counter()
                # 比較モードではground融合に採用された観測の時刻だけで近傍を選ぶ。
                # obstacle layerはground featureと独立なので、従来どおり別途評価される。
                if self.feature_max_accepted_ground_age > 0.0:
                    feature_age = layers["accepted_ground_age_seconds"]
                    feature_max_age = self.feature_max_accepted_ground_age
                else:
                    feature_age = layers["age_seconds"]
                    feature_max_age = self.feature_max_observation_age
                features = compute_terrain_features(
                    layers["relative_elevation"], feature_age,
                    self.grid.resolution, feature_max_age,
                    self.feature_neighborhood_radius_cells,
                    self.feature_min_neighbors, self.hazard_slope_limit_deg,
                    self.hazard_roughness_limit, self.hazard_step_limit,
                    layers["obstacle_height"],
                    self.hazard_obstacle_height_limit, self.latest_heading_yaw,
                    self.step_min_side_neighbors,
                    include_diagnostics=self.forensic_enabled,
                )
                self.feature_times_ms.append(
                    (time.perf_counter() - feature_started) * 1000.0
                )
                self.slope_publisher.publish(self.make_debug_grid(
                    stamp, features["slope_deg"], np.isfinite(features["slope_deg"]),
                    0.0, self.debug_slope_max_deg,
                ))
                self.roughness_publisher.publish(self.make_debug_grid(
                    stamp, features["roughness"], np.isfinite(features["roughness"]),
                    0.0, self.debug_roughness_max,
                ))
                self.step_height_publisher.publish(self.make_debug_grid(
                    stamp, features["step_height"], np.isfinite(features["step_height"]),
                    0.0, self.debug_step_height_max,
                ))
                self.hazard_publisher.publish(self.make_debug_grid(
                    stamp, features["hazard"], np.isfinite(features["hazard"]),
                    0.0, 1.0,
                ))
                cause_valid = features["max_cause"] > 0
                self.hazard_cause_publisher.publish(self.make_debug_grid(
                    stamp, features["max_cause"].astype(np.float32),
                    cause_valid, 0.0, 4.0,
                ))
                if self.publish_hazard_cause_markers:
                    self.hazard_cause_marker_publisher.publish(
                        self.make_hazard_cause_marker(
                            stamp, elevation, features["hazard"],
                            features["max_cause"],
                        )
                    )
                if self.forensic_enabled:
                    self.write_forensic_diagnostics(stamp, layers, features)
        if self.publish_debug_pointcloud:
            self.pointcloud_publisher.publish(
                self.make_pointcloud(stamp, elevation, valid)
            )

    def destroy_node(self):
        """終了時にforensic CSVを閉じ、最後のbufferも確実にflushする。"""
        if getattr(self, "replay_trace", None) is not None:
            self.replay_trace.close()
        for stream in (self.forensic_cells_file, self.forensic_support_file,
                       self.forensic_events_file, self.forensic_pixels_file):
            if stream is not None and not stream.closed:
                stream.flush()
                stream.close()
        return super().destroy_node()

    def make_debug_grid(self, stamp, layer, valid, minimum, maximum):
        """1個のscalar layerを可視化専用OccupancyGridへ符号化する。

        Nav2 costではない。値は0--100へ線形符号化し、-1は未観測である。RVizの`map` paletteは
        通常のOccupancyGrid方向（0白、100黒、-1灰）で描画する。この変換をdebug publish rateに
        留めることで、depth fusion hot pathでのimage/message処理を避ける。
        """
        message = OccupancyGrid()
        message.header.stamp = stamp
        message.header.frame_id = self.map_frame
        message.info.resolution = self.grid.resolution
        message.info.width = self.grid.width
        message.info.height = self.grid.height
        message.info.origin.position.x = self.grid.origin_x
        message.info.origin.position.y = self.grid.origin_y
        message.info.origin.orientation.w = 1.0
        encoded = np.full(layer.shape, -1, dtype=np.int8)
        span = max(maximum - minimum, 1e-6)
        encoded[valid] = np.clip(
            np.rint(100.0 * (layer[valid] - minimum) / span), 0, 100
        ).astype(np.int8)
        message.data = encoded.ravel().tolist()
        return message

    def make_hazard_cause_marker(self, stamp, elevation, hazard, cause):
        """RVizで明示的に有効化したときだけ、上限付き色cubeをpublishする。

        Markerはsaturated（hazard >= 1）cellだけを表す。上限によりPoint/Color messageの無制限
        な増加を防ぐ。これはofflineでの説明補助であり、完全なterrain-map表現ではない。
        """
        message = Marker()
        message.header.stamp = stamp
        message.header.frame_id = self.map_frame
        message.ns = "terrain_hazard_cause"
        message.id = 0
        message.type = Marker.CUBE_LIST
        message.action = Marker.ADD
        message.pose.orientation.w = 1.0
        message.scale.x = self.grid.resolution
        message.scale.y = self.grid.resolution
        message.scale.z = 0.03
        message.lifetime.sec = 1
        rows, cols = np.nonzero((hazard >= 1.0) & (cause > 0))
        if rows.size > max(0, self.hazard_marker_max_points):
            selection = np.linspace(
                0, rows.size - 1, self.hazard_marker_max_points, dtype=np.intp
            )
            rows, cols = rows[selection], cols[selection]
        colors = (
            (1.0, 0.15, 0.15),  # slope: red
            (0.15, 0.85, 0.15),  # roughness: green
            (1.0, 0.8, 0.05),  # forward step: yellow
            (0.9, 0.1, 0.9),  # obstacle: magenta
        )
        for row, col in zip(rows, cols):
            point = Point()
            point.x = self.grid.origin_x + (col + 0.5) * self.grid.resolution
            point.y = self.grid.origin_y + (row + 0.5) * self.grid.resolution
            point.z = elevation[row, col] + self.hazard_marker_z_offset
            message.points.append(point)
            red, green, blue = colors[cause[row, col] - 1]
            message.colors.append(ColorRGBA(r=red, g=green, b=blue, a=0.9))
        return message

    def make_pointcloud(self, stamp, elevation, valid):
        """任意RViz検査用に、有効cellあたりground pointを1個作る。

        ROS PointCloud2のallocateとserializeを行うため既定OFFとし、depth fusionやterrain
        featureでは使用しない。
        """
        rows, cols = np.nonzero(valid)
        points = np.empty((rows.size, 3), dtype=np.float32)
        points[:, 0] = self.grid.origin_x + (cols + 0.5) * self.grid.resolution
        points[:, 1] = self.grid.origin_y + (rows + 0.5) * self.grid.resolution
        points[:, 2] = elevation[rows, cols]
        message = PointCloud2()
        message.header.stamp = stamp
        message.header.frame_id = self.map_frame
        message.height = 1
        message.width = points.shape[0]
        message.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 12
        message.row_step = 12 * points.shape[0]
        message.data = points.tobytes()
        message.is_dense = True
        return message


def main(args=None, node_factory=DepthElevationMapper):
    rclpy.init(args=args)
    # 通常運用は既存node。独立frame診断だけ同じ終了・TF処理を別gridで使う。
    node = node_factory()
    executor = None
    try:
        output_path = node.diagnostic_executor_csv_path
        if node.diagnostic_executor_timing and not output_path:
            output_path = "/tmp/pm_mapper_executor_%s_%d.csv" % (
                time.strftime("%Y%m%d_%H%M%S"), os.getpid()
            )
        if node.tf_listener_dedicated_thread:
            from pm_perception.tf_listener_worker import TransformListenerWorker
            # TF側も計測する場合は別CSVにし、thread別CPU/scheduler待ちを照合する。
            tf_csv = str(Path(output_path).with_suffix(".tf.csv")) if output_path else None
            node.tf_listener_worker = TransformListenerWorker(
                node.tf_listener_node,
                tf_csv if node.diagnostic_executor_timing else None,
                node.diagnostic_executor_flush_period_sec,
            )
            node.get_logger().info("TF listener dedicated thread ENABLED")
        if node.diagnostic_executor_timing:
            # 標準executorのSingleThreaded動作は維持し、計測したい試験でだけ
            # callback dispatch前後を記録する同順序のwrapperへ切り替える。
            from pm_perception.executor_diagnostics import (
                MeasuredSingleThreadedExecutor,
            )

            executor = MeasuredSingleThreadedExecutor(
                node,
                output_path,
                node.diagnostic_executor_flush_period_sec,
            )
            executor.add_node(node)
            executor.spin()
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.tf_listener_worker is not None:
            node.tf_listener_worker.close()
        if node.tf_listener_node is not None:
            node.tf_listener.unregister()
            node.tf_listener_node.destroy_node()
        if executor is not None:
            executor.remove_node(node)
            executor.shutdown()
            executor.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
