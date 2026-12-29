"""
vision_node.py (v0.5.3 -- 3-core NPU parallel + PortalStateMachine + debug capture)

Arsitektur:
  1. 3 instance CvModel pada ARM/RK3588, masing-masing di-pin ke NPU core
     berbeda (core_mask 1, 2, 4 -> NPU_CORE_0, NPU_CORE_1, NPU_CORE_2)
  2. Frame capture berjalan di thread sendiri (_capture_thread) agar tidak
     terblokir GUI preview; decision logic juga berjalan di thread capture
  3. 3 inference worker thread mengambil frame dari deque dan menjalankan
     inferensi NPU secara paralel
  4. Hasil inferensi terbaru (ordered by frame_id) diproses oleh
     PortalStateMachine + decide_command + CommandStabilizer lalu di-publish
  5. Preview GUI (cv2.imshow/waitKey) berjalan di thread terpisah dan penulisan
     video debug (cv2.VideoWriter) berjalan di thread writer sendiri, sehingga
     X11/SSH yang macet atau simpan video tidak pernah memblokir ROS main thread
  6. Foto/rekam video bisa dipicu tombol S/R/Q di jendela preview atau lewat
     ROS topic debug_command (start|stop|toggle|photo) tanpa bergantung X11
"""

from __future__ import annotations

# ============================================================================
# ENV VAR RKNN OPTIMIZATION -- HARUS DI-SET SEBELUM import rknnlite/CvModel
# ============================================================================
import math
import os
import platform

os.environ.setdefault("RKNN_NPU_CORE", "0,1,2")
os.environ.setdefault("RKNN_OPTIMIZE", "1")
os.environ.setdefault("RKNN_TARGET_PLATFORM", "rk3588")
os.environ.setdefault("RKNN_MEM_OPTIMIZE", "1")
os.environ.setdefault("RKNN_BATCH_SIZE", "1")
os.environ.setdefault("OMP_NUM_THREADS", "8")
os.environ.setdefault("RKNN_NUM_THREADS", "3")

import signal
import subprocess
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from typing import Any

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String

from vision_avoidance_ros2.command_logic import (
    CommandStabilizer,
    CommandThresholds,
    PortalStateMachine,
    decide_command,
    emergency_stop_required,
)
from vision_avoidance_ros2.cv_model import CvModel
from vision_avoidance_ros2.distance_estimator import CameraGeometry, estimate_ground_distance
from vision_avoidance_ros2.edge_refiner import (
    EdgeBBoxRefiner,
    EdgeRefinementConfig,
    EdgeRefinementSmoother,
)
from vision_avoidance_ros2.metrics import CvMetricsWindow, CvTelemetryWriter
from vision_avoidance_ros2.obstacle_classifier import ObstacleClassifier, ObstacleType
from vision_avoidance_ros2.obstacle_tracker import ObstacleTracker
from vision_avoidance_ros2.yolo_pipeline import (
    YoloParseStats,
    filter_by_size,
    nms_by_center,
    parse_yolo_output_with_stats,
    prepare_yolo_input,
)


@dataclass(frozen=True)
class InferenceResult:
    frame_id: int
    captured_at: float
    frame: np.ndarray
    obstacles: list[Any] | None
    parse_stats: YoloParseStats | None
    inference_started_at: float
    input_bytes: int
    detections_count: int | None


class _VideoRecorder:
    """Menulis frame debug terbaru ke VideoWriter pada thread terpisah.

    Frame yang di-submit disimpan sebagai "latest frame" (slot tunggal), lalu
    thread writer menuliskannya pada FPS target. Jika inferensi lebih lambat
    dari FPS target, frame terakhir diulang (sama seperti preview timer lama)
    sehingga durasi video tetap sesuai waktu nyata. Antrean tidak pernah
    menumpuk, dan stop/release tidak memblokir pemanggil.
    """

    def __init__(
        self,
        writer: cv2.VideoWriter,
        path: str,
        fps: float,
        logger,
    ) -> None:
        self._writer = writer
        self._path = path
        self._fps = max(1.0, float(fps))
        self._logger = logger
        self._frame_lock = threading.Lock()
        self._latest_frame: np.ndarray | None = None
        self._stop_event = threading.Event()
        self.frames_written = 0
        self.error: Exception | None = None
        self._started_at = time.perf_counter()
        self._thread = threading.Thread(
            target=self._run, daemon=True, name="debug-video-writer"
        )
        self._thread.start()

    @property
    def path(self) -> str:
        return self._path

    @property
    def stop_requested(self) -> bool:
        return self._stop_event.is_set()

    def is_alive(self) -> bool:
        return self._thread.is_alive()

    def submit(self, frame: np.ndarray) -> None:
        if self._stop_event.is_set():
            return
        with self._frame_lock:
            self._latest_frame = frame

    def stop(self) -> None:
        self._stop_event.set()

    def join(self, timeout: float | None = None) -> bool:
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def _run(self) -> None:
        period = 1.0 / self._fps
        next_tick = time.perf_counter()
        try:
            while not self._stop_event.is_set():
                delay = next_tick - time.perf_counter()
                if delay > 0.0 and self._stop_event.wait(delay):
                    break
                with self._frame_lock:
                    frame = self._latest_frame
                if frame is not None:
                    self._writer.write(frame)
                    self.frames_written += 1
                now = time.perf_counter()
                next_tick += period
                if next_tick < now:
                    # Writer lebih lambat dari target FPS: resync, jangan backlog.
                    next_tick = now + period
        except Exception as exc:
            self.error = exc
            self._logger.error(f"Error saat menulis video debug '{self._path}': {exc}")
        finally:
            try:
                self._writer.release()
            except Exception as exc:
                if self.error is None:
                    self.error = exc
                    self._logger.error(
                        f"Gagal menutup video debug '{self._path}': {exc}"
                    )
            elapsed = max(1e-6, time.perf_counter() - self._started_at)
            if self.error is None:
                self._logger.info(
                    f"Rekaman debug disimpan: {self._path} "
                    f"({self.frames_written} frame, {elapsed:.1f}s, "
                    f"target {self._fps:.1f} FPS)."
                )
            else:
                self._logger.error(
                    f"Rekaman debug mungkin rusak/tidak lengkap: {self._path}"
                )


class VisionAvoidanceNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_avoidance_node")

        self._declare_parameters()
        p = self.get_parameter
        self._validate_ros_parameters(p)

        self.camera_index = p("camera_index").value
        self.frame_width = p("frame_width").value
        self.frame_height = p("frame_height").value
        self.publish_topic = p("publish_topic").value
        self.capture_rate_hz = p("capture_rate_hz").value
        self.max_inference_result_age_seconds = p("max_inference_result_age_seconds").value
        self.debug_view = p("debug_view").value
        self.telemetry_enabled = p("telemetry_enabled").value
        self.diagnostics_log_every_n = p("diagnostics_log_every_n").value
        self.frame_buffer_size = max(1, int(p("frame_buffer_size").value))
        self.command_stability_frames = max(1, int(p("command_stability_frames").value))
        self.obstacle_confirmation_frames = max(
            1, int(p("obstacle_confirmation_frames").value)
        )
        self.obstacle_hold_seconds = max(0.0, float(p("obstacle_hold_seconds").value))

        model_path = p("model_path").value
        if not model_path.strip():
            raise RuntimeError(
                "Parameter 'model_path' wajib diisi (tanpa ekstensi file), contoh:\n"
                "  ros2 run vision_avoidance_ros2 vision_node --ros-args "
                "-p model_path:=/path/ke/best"
            )

        config_path = p("class_mapping_path").value
        if not config_path:
            share_dir = get_package_share_directory("vision_avoidance_ros2")
            config_path = os.path.join(share_dir, "config", "class_mapping.yaml")
        cfg = self._load_yaml_config(config_path)
        self._validate_yaml_config(cfg, config_path, self.frame_height)

        self.class_names: list[str] = cfg.get("class_names", [])

        self.conf_threshold = float(cfg.get("confidence_threshold", 0.5))
        self.nms_iou_threshold = float(cfg.get("nms_iou_threshold", 0.45))
        self.nms_center_distance = float(cfg.get("nms_center_distance", 20))
        self.min_box_area = float(cfg.get("min_box_area", 900))
        self.max_box_area_ratio = float(cfg.get("max_box_area_ratio", 0.6))
        self.model_input_size = int(cfg.get("model_input_size", 640))

        self.classifier = ObstacleClassifier(
            class_mapping=cfg.get("class_mapping", {}),
            ground_contact_classes=cfg.get("ground_contact_classes", []),
            vertical_aspect_ratio=float(cfg.get("vertical_aspect_ratio", 1.4)),
            horizontal_aspect_ratio=float(cfg.get("horizontal_aspect_ratio", 1.4)),
        )

        # ---------------- Ground-plane distance (opsional) ----------------
        dist_cfg = cfg.get("distance", {}) or {}
        self.distance_enabled = bool(dist_cfg.get("use_distance_based", False))
        self.geometry: CameraGeometry | None = None
        if self.distance_enabled:
            try:
                self.geometry = CameraGeometry(
                    camera_height=float(dist_cfg["camera_height"]),
                    camera_tilt_deg=float(dist_cfg["camera_tilt_deg"]),
                    focal_length_y=float(dist_cfg["focal_length_y"]),
                    principal_point_y=float(dist_cfg["principal_point_y"]),
                )
                self.get_logger().info(
                    f"Ground-plane distance AKTIF. horizon_y perkiraan = "
                    f"{self.geometry.horizon_y:.1f} px (cek README bagian kalibrasi "
                    f"kalau nilai ini terasa tidak sesuai gambar nyata)."
                )
            except (KeyError, ValueError) as exc:
                self.distance_enabled = False
                self.get_logger().error(
                    f"Config 'distance' tidak lengkap/valid ({exc}), "
                    "ground-plane distance dinonaktifkan, fallback ke area_ratio."
                )

        self.thresholds = CommandThresholds(
            near_threshold_duck=p("near_threshold_duck").value,
            near_threshold_turn=p("near_threshold_turn").value,
            near_threshold_stop=p("near_threshold_stop").value,
            center_zone_min=p("center_zone_min").value,
            center_zone_max=p("center_zone_max").value,
            top_zone_max=p("top_zone_max").value,
            near_distance_stop_m=(
                float(dist_cfg["near_distance_stop_m"])
                if self.distance_enabled and "near_distance_stop_m" in dist_cfg
                else None
            ),
            near_distance_turn_m=(
                float(dist_cfg["near_distance_turn_m"])
                if self.distance_enabled and "near_distance_turn_m" in dist_cfg
                else None
            ),
            near_distance_duck_m=(
                float(dist_cfg["near_distance_duck_m"])
                if self.distance_enabled and "near_distance_duck_m" in dist_cfg
                else None
            ),
        )
        self._command_stabilizer = CommandStabilizer(self.command_stability_frames)
        self._obstacle_tracker = ObstacleTracker(
            confirmation_frames=self.obstacle_confirmation_frames,
            hold_seconds=self.obstacle_hold_seconds,
        )

        # ---------------- Edge-based bbox refinement (opsional) ----------------
        self.edge_refine_enabled = bool(p("edge_refine_enabled").value)
        self._edge_config = self._build_edge_refinement_config(
            cfg, enabled=self.edge_refine_enabled
        )
        self._edge_refiner: EdgeBBoxRefiner | None = None
        self._edge_smoother: EdgeRefinementSmoother | None = None
        if self.edge_refine_enabled:
            self._edge_refiner = EdgeBBoxRefiner(self._edge_config)
            if self._edge_config.smoothing_enabled:
                self._edge_smoother = EdgeRefinementSmoother(
                    alpha=self._edge_config.smoothing_alpha,
                    min_iou=self._edge_config.smoothing_min_iou,
                    max_age_s=self._edge_config.smoothing_max_age_s,
                    max_side_jump_ratio=self._edge_config.smoothing_max_side_jump_ratio,
                )
            self.get_logger().info(
                "YOLO + edge-based bbox refinement AKTIF untuk kelas "
                f"{list(self._edge_config.class_names)} "
                f"(smoothing={'on' if self._edge_smoother else 'off'})."
            )
        else:
            self.get_logger().info(
                "YOLO + edge-based bbox refinement nonaktif "
                "(set edge_refine_enabled:=true untuk mengaktifkan)."
            )

        self._portal_state_machine = PortalStateMachine(
            portal_class_name=p("portal_class_name").value,
            stop_area_ratio=p("portal_stop_area_ratio").value,
            verification_frames=p("portal_verification_frames").value,
            duck_frames=p("portal_duck_frames").value,
            verification_confidence=p("portal_verification_confidence").value,
        )

        # ---------------- Model: 3 instance NPU core (parallel di ARM) ----------------
        is_arm = platform.machine().lower() in ("aarch64", "arm64")
        self._models: list[CvModel] = []
        self._model_core_masks = [1, 2, 4] if is_arm else [0]
        self._model_locks = [threading.Lock() for _ in self._model_core_masks]
        self._models_ready = False
        self._model_retry_running = True
        self._model_retry_stop = threading.Event()
        try:
            for i, core_mask in enumerate(self._model_core_masks):
                m = CvModel(model_path, self.get_logger(), core_mask=core_mask)
                m.initialize()
                self._models.append(m)
                self.get_logger().info(f"Model core {i} (mask={core_mask}) siap.")
            self._models_ready = True
            self._warm_up_models()
        except Exception as e:
            for m in self._models:
                m.release()
            self._models.clear()
            self._models_ready = False
            self.get_logger().error(
                f"Gagal memuat model vision: {e}. Node tetap berjalan (graceful "
                "degradation) tapi TIDAK akan mempublish command sampai "
                "model berhasil dimuat ulang."
            )

        self._model_retry_thread = threading.Thread(
            target=self._model_retry_loop, daemon=True
        )
        self._model_retry_thread.start()

        # ---------------- Telemetry (opsional) ----------------
        self._telemetry_writer: CvTelemetryWriter | None = None
        self._telemetry_window: CvMetricsWindow | None = None
        if self.telemetry_enabled:
            os.makedirs("logs", exist_ok=True)
            self._telemetry_writer = CvTelemetryWriter("logs")
            self._telemetry_window = CvMetricsWindow(1.0)
            self.get_logger().info("Telemetry aktif, log ditulis ke folder 'logs/'.")

        # ---------------- Popup preview & debug capture (opsional) ----------------
        self._popup_preview_enabled = False
        self._preview_window_name = "vision_avoidance debug"
        self._preview_window_opened = False
        self._debug_capture_dir = os.path.expanduser(str(p("debug_capture_dir").value))
        self._preview_fps = min(max(float(p("preview_fps").value), 1.0), 30.0)
        self._recording_fps = min(max(float(self.capture_rate_hz), 1.0), 30.0)
        self._preview_scale = float(p("preview_scale").value)
        self._preview_stop_event = threading.Event()
        self._preview_thread: threading.Thread | None = None
        self._recording_lock = threading.Lock()
        self._active_recorder: _VideoRecorder | None = None
        self._recorders: list[_VideoRecorder] = []
        self._debug_command_topic = str(p("debug_command_topic").value)
        if self.debug_view:
            preview_requested = bool(p("preview_enabled").value)
            if preview_requested and self._has_local_display():
                self._popup_preview_enabled = True
                self.get_logger().info(
                    f"Dev popup preview aktif di thread terpisah "
                    f"({self._preview_fps:.1f} FPS, skala {self._preview_scale:.2f})."
                )
                self.get_logger().info(
                    "Tombol debug: S=foto, R=mulai/berhenti rekam, Q/Esc=tutup preview. "
                    f"Hasil disimpan di '{self._debug_capture_dir}'."
                )
            else:
                reason = (
                    "preview_enabled=false"
                    if not preview_requested
                    else "tidak ada local display (headless)"
                )
                self.get_logger().warn(
                    f"Jendela preview dinonaktifkan ({reason}); rendering frame debug dan "
                    f"kontrol via topic '{self._debug_command_topic}' tetap aktif."
                )

        self._diagnostics_frame_counter = 0
        self._last_command: str | None = None

        # FPS tracking untuk debug view
        self._fps_counter = 0
        self._fps_start_time = time.perf_counter()
        self._current_fps = 0.0

        # ---------------- Frame buffer + latest_result (shared) ----------------
        self._frame_buffer: deque[tuple[int, float, np.ndarray]] = deque(
            maxlen=self.frame_buffer_size
        )
        self._frame_buffer_lock = threading.Lock()
        self._next_frame_id = 0
        self._highest_result_frame_id = 0
        self._latest_result: InferenceResult | None = None
        self._result_lock = threading.Lock()
        self._stats = {
            "processed": 0,
            "dropped": 0,
            "stale_results": 0,
            "superseded_results": 0,
            "out_of_order_results": 0,
        }
        self._last_stale_result_log_time = 0.0

        self._preview_lock = threading.Lock()
        self._latest_preview_frame: np.ndarray | None = None
        self._latest_debug_frame: np.ndarray | None = None
        self._preview_frame_new = False

        self._running = True

        # ---------------- Camera ----------------
        self._camera_retry_count = 0
        self._camera_read_failures = 0
        self._camera_read_fail_threshold = 5
        self._camera_backoff_s = 1.0
        self._camera_max_backoff_s = 10.0
        self._camera_reopen_cooldown_s = 1.0
        self._camera_next_retry_time = 0.0
        self._camera_last_warn_time = 0.0
        self._camera_warn_interval_s = 5.0
        self.cap: cv2.VideoCapture | None = None
        self._open_camera()

        # Kesehatan capture thread (dibaca main thread, tanpa lock di hot path)
        self._capture_healthy = True
        self._capture_last_success_time = time.time()
        self._capture_last_error_log_time = 0.0

        # ---------------- Publisher & kontrol debug via topic ----------------
        self.publisher_ = self.create_publisher(String, self.publish_topic, 10)
        self._debug_command_sub = None
        if self.debug_view:
            self._debug_command_sub = self.create_subscription(
                String,
                self._debug_command_topic,
                self._debug_command_callback,
                10,
            )
            self.get_logger().info(
                f"Kontrol debug via ROS topic '{self._debug_command_topic}' aktif "
                "(start|stop|toggle|photo)."
            )

        # Worker threads (3 paralel di ARM, 1 di non-ARM)
        self._worker_threads: list[threading.Thread] = []
        for i in range(len(self._model_core_masks)):
            t = threading.Thread(
                target=self._inference_worker,
                args=(i,),
                daemon=True,
                name=f"inference-core-{i}",
            )
            t.start()
            self._worker_threads.append(t)
            self.get_logger().info(f"Worker thread core {i} dimulai.")

        # Capture di thread sendiri supaya preview GUI / I/O video tidak
        # memblokir capture frame kamera maupun decision loop.
        self._capture_thread = threading.Thread(
            target=self._capture_loop, daemon=True, name="camera-capture"
        )
        self._capture_thread.start()

        self._capture_health_timer = self.create_timer(
            1.0, self._capture_health_callback
        )

        if self._popup_preview_enabled:
            self._start_preview_thread()

        core_desc = "3-core NPU parallel (core 0,1,2)" if len(self._model_core_masks) == 3 else "single-worker"
        self.get_logger().info(
            f"vision_avoidance_node siap. Publish ke '{self.publish_topic}'. "
            f"Capture @ {self.capture_rate_hz} Hz | {core_desc} | "
            f"Model ready: {self._models_ready}."
        )

    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("frame_width", 640)
        self.declare_parameter("frame_height", 480)
        self.declare_parameter("publish_topic", "/quadruped/cmd_vision")
        self.declare_parameter("capture_rate_hz", 15.0)
        self.declare_parameter("max_inference_result_age_seconds", 0.5)
        self.declare_parameter("frame_buffer_size", 2)

        self.declare_parameter("model_path", "")
        self.declare_parameter("class_mapping_path", "")

        self.declare_parameter("near_threshold_duck", 0.06)
        self.declare_parameter("near_threshold_turn", 0.05)
        self.declare_parameter("near_threshold_stop", 0.15)
        self.declare_parameter("center_zone_min", 0.30)
        self.declare_parameter("center_zone_max", 0.70)
        self.declare_parameter("top_zone_max", 0.55)

        self.declare_parameter("debug_view", False)
        self.declare_parameter("preview_enabled", True)
        self.declare_parameter("preview_fps", 15.0)
        self.declare_parameter("preview_scale", 1.0)
        self.declare_parameter("debug_command_topic", "/vision_avoidance/debug_command")
        self.declare_parameter("telemetry_enabled", False)
        self.declare_parameter("debug_capture_dir", "captures")
        self.declare_parameter("diagnostics_log_every_n", 30)
        self.declare_parameter("command_stability_frames", 3)
        self.declare_parameter("obstacle_confirmation_frames", 3)
        self.declare_parameter("obstacle_hold_seconds", 0.30)

        self.declare_parameter("portal_class_name", "Portal")
        self.declare_parameter("portal_stop_area_ratio", 0.12)
        self.declare_parameter("portal_verification_frames", 5)
        self.declare_parameter("portal_duck_frames", 10)
        self.declare_parameter("portal_verification_confidence", 0.70)
        self.declare_parameter("edge_refine_enabled", False)

    @staticmethod
    def _validate_ros_parameters(get_parameter) -> None:
        integer_ranges = {
            "camera_index": 0,
            "frame_width": 1,
            "frame_height": 1,
            "frame_buffer_size": 1,
            "diagnostics_log_every_n": 0,
            "command_stability_frames": 1,
            "obstacle_confirmation_frames": 1,
            "portal_verification_frames": 1,
            "portal_duck_frames": 1,
        }
        for name, minimum in integer_ranges.items():
            value = get_parameter(name).value
            if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
                raise ValueError(f"Parameter '{name}' harus integer >= {minimum}")

        numeric_ranges = {
            "capture_rate_hz": (0.0, None),
            "max_inference_result_age_seconds": (0.0, None),
            "preview_fps": (0.0, None),
            "preview_scale": (0.0, 1.0),
            "obstacle_hold_seconds": (0.0, None),
            "near_threshold_duck": (0.0, 1.0),
            "near_threshold_turn": (0.0, 1.0),
            "near_threshold_stop": (0.0, 1.0),
            "center_zone_min": (0.0, 1.0),
            "center_zone_max": (0.0, 1.0),
            "top_zone_max": (0.0, 1.0),
            "portal_stop_area_ratio": (0.0, 1.0),
            "portal_verification_confidence": (0.0, 1.0),
        }
        for name, (minimum, maximum) in numeric_ranges.items():
            value = get_parameter(name).value
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"Parameter '{name}' harus berupa angka finite")
            try:
                is_finite = math.isfinite(value)
            except OverflowError:
                is_finite = False
            if (
                not is_finite
                or value < minimum
                or (maximum is not None and value > maximum)
            ):
                bounds = f"[{minimum}, {maximum}]" if maximum is not None else f">= {minimum}"
                raise ValueError(f"Parameter '{name}' harus angka finite dalam {bounds}")

        if get_parameter("center_zone_min").value >= get_parameter("center_zone_max").value:
            raise ValueError("Parameter 'center_zone_min' harus lebih kecil dari 'center_zone_max'")
        for name in ("capture_rate_hz", "max_inference_result_age_seconds", "preview_fps"):
            if get_parameter(name).value <= 0.0:
                raise ValueError(f"Parameter '{name}' harus lebih besar dari 0")
        if get_parameter("preview_scale").value <= 0.0:
            raise ValueError("Parameter 'preview_scale' harus lebih besar dari 0")

        for name in (
            "model_path",
            "class_mapping_path",
            "publish_topic",
            "debug_capture_dir",
            "debug_command_topic",
            "portal_class_name",
        ):
            value = get_parameter(name).value
            if not isinstance(value, str):
                raise ValueError(f"Parameter '{name}' harus berupa string")
            if name in ("publish_topic", "debug_command_topic", "portal_class_name") and not value.strip():
                raise ValueError(f"Parameter '{name}' tidak boleh kosong")

        for name in ("debug_view", "preview_enabled", "telemetry_enabled", "edge_refine_enabled"):
            if not isinstance(get_parameter(name).value, bool):
                raise ValueError(f"Parameter '{name}' harus boolean")

    @staticmethod
    def _load_yaml_config(path: str) -> dict[str, Any]:
        if not os.path.isfile(path):
            raise FileNotFoundError(f"File konfigurasi YAML tidak ditemukan: {path}")
        try:
            with open(path, "r", encoding="utf-8") as f:
                config = yaml.safe_load(f)
        except (OSError, yaml.YAMLError) as exc:
            raise ValueError(f"Gagal membaca konfigurasi YAML '{path}': {exc}") from exc
        if not isinstance(config, dict):
            raise ValueError(f"Root konfigurasi YAML '{path}' harus berupa mapping")
        return config

    @staticmethod
    def _validate_yaml_config(
        config: dict[str, Any], config_path: str, frame_height: int
    ) -> None:
        def fail(field: str, requirement: str) -> None:
            raise ValueError(f"Konfigurasi '{config_path}': '{field}' {requirement}")

        def require_number(
            field: str,
            value: Any,
            minimum: float,
            maximum: float | None = None,
            *,
            minimum_exclusive: bool = False,
        ) -> float:
            valid_type = isinstance(value, (int, float)) and not isinstance(value, bool)
            if not valid_type:
                fail(field, "harus berupa angka finite")
            try:
                numeric_value = float(value)
            except (OverflowError, ValueError):
                fail(field, "harus berupa angka finite")
            if not math.isfinite(numeric_value):
                fail(field, "harus berupa angka finite")
            if numeric_value < minimum or (minimum_exclusive and numeric_value == minimum):
                fail(field, f"harus {'>' if minimum_exclusive else '>='} {minimum}")
            if maximum is not None and numeric_value > maximum:
                fail(field, f"harus <= {maximum}")
            return numeric_value

        class_names = config.get("class_names")
        if (
            not isinstance(class_names, list)
            or not class_names
            or any(not isinstance(name, str) or not name.strip() for name in class_names)
        ):
            fail("class_names", "harus berupa list nama kelas string yang tidak kosong")
        if len(set(class_names)) != len(class_names):
            fail("class_names", "tidak boleh berisi nama kelas duplikat")

        class_mapping = config.get("class_mapping", {})
        if not isinstance(class_mapping, dict):
            fail("class_mapping", "harus berupa mapping nama kelas ke tipe obstacle")
        for class_name, obstacle_type in class_mapping.items():
            if class_name not in class_names:
                fail("class_mapping", f"memuat kelas '{class_name}' yang tidak ada di class_names")
            if not isinstance(obstacle_type, str) or obstacle_type.lower() not in ("vertical", "horizontal"):
                fail(f"class_mapping.{class_name}", "harus bernilai 'vertical' atau 'horizontal'")

        ground_classes = config.get("ground_contact_classes", [])
        if not isinstance(ground_classes, list) or any(
            not isinstance(name, str) or name not in class_names for name in ground_classes
        ):
            fail("ground_contact_classes", "harus berupa list nama kelas yang terdaftar")

        require_number("confidence_threshold", config.get("confidence_threshold", 0.5), 0.0, 1.0)
        require_number("nms_iou_threshold", config.get("nms_iou_threshold", 0.45), 0.0, 1.0)
        require_number("nms_center_distance", config.get("nms_center_distance", 20), 0.0)
        require_number("min_box_area", config.get("min_box_area", 900), 0.0, minimum_exclusive=True)
        require_number("max_box_area_ratio", config.get("max_box_area_ratio", 0.6), 0.0, 1.0, minimum_exclusive=True)
        require_number("vertical_aspect_ratio", config.get("vertical_aspect_ratio", 1.4), 0.0, minimum_exclusive=True)
        require_number("horizontal_aspect_ratio", config.get("horizontal_aspect_ratio", 1.4), 0.0, minimum_exclusive=True)

        model_input_size = config.get("model_input_size", 640)
        if isinstance(model_input_size, bool) or not isinstance(model_input_size, int) or model_input_size <= 0:
            fail("model_input_size", "harus integer positif")

        distance = config.get("distance", {})
        if not isinstance(distance, dict):
            fail("distance", "harus berupa mapping")
        use_distance_based = distance.get("use_distance_based", False)
        if not isinstance(use_distance_based, bool):
            fail("distance.use_distance_based", "harus boolean")

        geometry_fields = (
            "camera_height",
            "camera_tilt_deg",
            "focal_length_y",
            "principal_point_y",
        )
        if use_distance_based:
            missing = [field for field in geometry_fields if field not in distance]
            if missing:
                fail("distance", f"kurang parameter wajib: {', '.join(missing)}")

        for field in geometry_fields:
            if field not in distance:
                continue
            value = require_number(f"distance.{field}", distance[field], 0.0)
            if field in ("camera_height", "focal_length_y") and value <= 0.0:
                fail(f"distance.{field}", "harus > 0")
            if field == "camera_tilt_deg" and value >= 90.0:
                fail("distance.camera_tilt_deg", "harus < 90 derajat")
            if field == "principal_point_y" and value > frame_height:
                fail("distance.principal_point_y", f"tidak boleh melebihi frame_height ({frame_height})")

        for field in ("near_distance_stop_m", "near_distance_turn_m", "near_distance_duck_m"):
            if field in distance:
                require_number(f"distance.{field}", distance[field], 0.0, minimum_exclusive=True)

        if "edge_refinement" in config:
            edge = config.get("edge_refinement")
            if not isinstance(edge, dict):
                fail("edge_refinement", "harus berupa mapping")
            edge_classes = edge.get("class_names", ["Portal", "Tiang"])
            if (
                not isinstance(edge_classes, list)
                or not edge_classes
                or any(
                    not isinstance(name, str) or name not in class_names
                    for name in edge_classes
                )
            ):
                fail(
                    "edge_refinement.class_names",
                    "harus berupa list nama kelas yang terdaftar di class_names",
                )
            if len(set(edge_classes)) != len(edge_classes):
                fail("edge_refinement.class_names", "tidak boleh berisi duplikat")

            edge_topology = edge.get("topology")
            known_topology_names = {
                name for name, _ in EdgeRefinementConfig().topology
            }
            if edge_topology is not None:
                if not isinstance(edge_topology, dict) or not edge_topology:
                    fail(
                        "edge_refinement.topology",
                        "harus berupa mapping kelas -> topologi",
                    )
                for cls_name, topo in edge_topology.items():
                    if not isinstance(cls_name, str) or cls_name not in edge_classes:
                        fail(
                            "edge_refinement.topology",
                            f"kelas '{cls_name}' harus terdaftar di edge_refinement.class_names",
                        )
                    if topo not in ("portal", "pole"):
                        fail(
                            "edge_refinement.topology",
                            f"topologi '{topo}' untuk '{cls_name}' harus 'portal' atau 'pole'",
                        )
            configured_topology = edge_topology or {}
            for cls_name in edge_classes:
                if (
                    cls_name not in configured_topology
                    and cls_name not in known_topology_names
                ):
                    fail(
                        "edge_refinement.topology",
                        f"kelas '{cls_name}' belum punya mapping topologi ('portal'/'pole')",
                    )

            edge_number_ranges: dict[str, tuple[float, float, bool]] = {
                "roi_margin_ratio": (0.0, 0.5, False),
                "max_line_tilt_deg": (0.0, 45.0, False),
                "min_vertical_line_ratio": (0.0, 1.0, True),
                "min_vertical_coverage_ratio": (0.0, 1.0, True),
                "min_horizontal_line_ratio": (0.0, 1.0, True),
                "min_top_bar_span_ratio": (0.0, 1.0, True),
                "max_side_shift_ratio": (0.0, 1.0, True),
                "min_size_ratio": (0.0, 1.0, True),
                "max_size_ratio": (1.0, 2.0, False),
                "pole_max_side_shift_ratio": (0.0, 1.0, True),
                "pole_min_width_ratio": (0.0, 1.0, True),
                "smoothing_alpha": (0.0, 1.0, True),
                "smoothing_min_iou": (0.0, 1.0, False),
                "smoothing_max_side_jump_ratio": (0.0, 1.0, True),
                "smoothing_max_age_s": (0.0, 60.0, True),
            }
            checked: dict[str, float] = {}
            for key, (minimum, maximum, exclusive) in edge_number_ranges.items():
                if key in edge:
                    checked[key] = require_number(
                        f"edge_refinement.{key}",
                        edge[key],
                        minimum,
                        maximum,
                        minimum_exclusive=exclusive,
                    )
            if (
                "min_size_ratio" in checked
                and "max_size_ratio" in checked
                and checked["min_size_ratio"] > checked["max_size_ratio"]
            ):
                fail(
                    "edge_refinement.min_size_ratio",
                    "tidak boleh lebih besar dari max_size_ratio",
                )
            if "smoothing_enabled" in edge and not isinstance(
                edge["smoothing_enabled"], bool
            ):
                fail("edge_refinement.smoothing_enabled", "harus boolean")

    @staticmethod
    def _build_edge_refinement_config(
        config: dict[str, Any], *, enabled: bool
    ) -> EdgeRefinementConfig:
        raw = config.get("edge_refinement") or {}
        defaults = EdgeRefinementConfig()
        names = raw.get("class_names", defaults.class_names)
        topology = dict(defaults.topology)
        raw_topology = raw.get("topology")
        if isinstance(raw_topology, dict):
            topology.update(
                (str(name), str(topo)) for name, topo in raw_topology.items()
            )
        return EdgeRefinementConfig(
            enabled=enabled,
            class_names=tuple(str(name) for name in names),
            topology=tuple(topology.items()),
            roi_margin_ratio=float(raw.get("roi_margin_ratio", defaults.roi_margin_ratio)),
            max_line_tilt_deg=float(raw.get("max_line_tilt_deg", defaults.max_line_tilt_deg)),
            min_vertical_line_ratio=float(
                raw.get("min_vertical_line_ratio", defaults.min_vertical_line_ratio)
            ),
            min_vertical_coverage_ratio=float(
                raw.get("min_vertical_coverage_ratio", defaults.min_vertical_coverage_ratio)
            ),
            min_horizontal_line_ratio=float(
                raw.get("min_horizontal_line_ratio", defaults.min_horizontal_line_ratio)
            ),
            min_top_bar_span_ratio=float(
                raw.get("min_top_bar_span_ratio", defaults.min_top_bar_span_ratio)
            ),
            max_side_shift_ratio=float(
                raw.get("max_side_shift_ratio", defaults.max_side_shift_ratio)
            ),
            min_size_ratio=float(raw.get("min_size_ratio", defaults.min_size_ratio)),
            max_size_ratio=float(raw.get("max_size_ratio", defaults.max_size_ratio)),
            pole_max_side_shift_ratio=float(
                raw.get(
                    "pole_max_side_shift_ratio",
                    defaults.pole_max_side_shift_ratio,
                )
            ),
            pole_min_width_ratio=float(
                raw.get("pole_min_width_ratio", defaults.pole_min_width_ratio)
            ),
            smoothing_enabled=bool(
                raw.get("smoothing_enabled", defaults.smoothing_enabled)
            ),
            smoothing_alpha=float(raw.get("smoothing_alpha", defaults.smoothing_alpha)),
            smoothing_min_iou=float(
                raw.get("smoothing_min_iou", defaults.smoothing_min_iou)
            ),
            smoothing_max_side_jump_ratio=float(
                raw.get(
                    "smoothing_max_side_jump_ratio",
                    defaults.smoothing_max_side_jump_ratio,
                )
            ),
            smoothing_max_age_s=float(
                raw.get("smoothing_max_age_s", defaults.smoothing_max_age_s)
            ),
        )

    @staticmethod
    def _has_local_display() -> bool:
        if platform.system() == "Windows":
            return True
        return bool(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"))

    def _apply_camera_controls(self) -> None:
        """Cegah kamera (mis. Logitech C615) turun ke 15 FPS saat auto-exposure."""
        device = f"/dev/video{self.camera_index}"
        try:
            result = subprocess.run(
                ["v4l2-ctl", "-d", device, "--set-ctrl=exposure_auto_priority=0"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2.0,
                check=False,
            )
            if result.returncode != 0:
                self.get_logger().warn(
                    f"Gagal set exposure_auto_priority=0 di {device}; "
                    "kamera bisa turun ke 15 FPS saat cahaya redup."
                )
        except Exception as exc:
            self.get_logger().warn(f"v4l2-ctl tidak tersedia/gagal ({exc}).")

    def _schedule_camera_retry(self) -> float:
        """Catat satu kegagalan kamera dan hitung backoff berikutnya."""
        self._camera_retry_count += 1
        delay = min(self._camera_backoff_s, self._camera_max_backoff_s)
        self._camera_backoff_s = min(
            self._camera_backoff_s * 2.0, self._camera_max_backoff_s
        )
        self._camera_next_retry_time = time.time() + delay
        return delay

    def _open_camera(self) -> bool:
        """Buka kamera V4L2 + YUYV, dengan fallback default backend bila gagal."""
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
        self._apply_camera_controls()
        # Urutan penting untuk C615: FOURCC dulu, FPS terakhir; BUFFERSIZE=2
        # mencegah driver turun ke 15 FPS.
        cap = None
        try:
            cap = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                cap = cv2.VideoCapture(self.camera_index)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
            cap.set(cv2.CAP_PROP_FPS, self.capture_rate_hz)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        except Exception as exc:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            self.cap = None
            delay = self._schedule_camera_retry()
            self.get_logger().error(
                f"Gagal membuka kamera index {self.camera_index} ({exc}); "
                f"retry dalam {delay:.1f} detik."
            )
            return False

        self.cap = cap
        if not cap.isOpened():
            delay = self._schedule_camera_retry()
            self.get_logger().error(
                f"Tidak bisa membuka kamera index {self.camera_index} "
                f"(percobaan {self._camera_retry_count}); "
                f"retry dalam {delay:.1f} detik."
            )
            return False

        self._camera_retry_count = 0
        self._camera_read_failures = 0
        self._camera_backoff_s = 1.0
        self._camera_next_retry_time = time.time() + self._camera_reopen_cooldown_s
        aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        afps = cap.get(cv2.CAP_PROP_FPS)
        self.get_logger().info(
            f"Camera verified: {aw}x{ah} @ {afps:.1f} FPS "
            f"(target {self.capture_rate_hz:.1f})"
        )
        return True

    def _warm_up_models(self, models: list[CvModel] | None = None) -> None:
        models = self._models if models is None else models
        if not models:
            return
        try:
            dummy_frame = np.zeros((self.frame_height, self.frame_width, 3), dtype=np.uint8)
            input_tensor, _, _, _ = prepare_yolo_input(dummy_frame, self.model_input_size)
            data_format = models[0].preferred_data_format
            if data_format == "nchw":
                input_tensor = input_tensor.astype(np.float32) / 255.0
                input_tensor = np.transpose(input_tensor, (0, 3, 1, 2))
            for i, m in enumerate(models):
                t0 = time.perf_counter()
                m.infer(inputs=[input_tensor], data_format=data_format)
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                self.get_logger().info(f"Warm-up model core {i} selesai ({elapsed_ms:.1f} ms).")
        except Exception:
            self.get_logger().warn("Model warm-up gagal (dilewati, tidak fatal).")

    def _reload_model(self, new_model_path: str) -> bool:
        self.get_logger().info(f"Mencoba reload model dari: {new_model_path}")
        replacement_models: list[CvModel] = []
        try:
            for i, core_mask in enumerate(self._model_core_masks):
                m = CvModel(new_model_path, self.get_logger(), core_mask=core_mask)
                try:
                    m.initialize()
                except Exception:
                    m.release()
                    raise
                replacement_models.append(m)
                self.get_logger().info(f"Model core {i} (mask={core_mask}) reload OK.")
            self._warm_up_models(replacement_models)

            if not getattr(self, "_running", True):
                for m in replacement_models:
                    m.release()
                return False

            acquired_locks = []
            try:
                for model_lock in self._model_locks:
                    model_lock.acquire()
                    acquired_locks.append(model_lock)
                if not getattr(self, "_running", True):
                    for m in replacement_models:
                        m.release()
                    replacement_models = []
                    return False
                old_models = self._models
                self._models = replacement_models
                self._models_ready = True
                replacement_models = []
                for old_model in old_models:
                    old_model.release()
            finally:
                for model_lock in reversed(acquired_locks):
                    model_lock.release()

            self.get_logger().info(f"Model berhasil reload dari: {new_model_path}")
            return True
        except Exception as e:
            for m in replacement_models:
                m.release()
            self.get_logger().error(f"Gagal reload model dari {new_model_path}: {e}")
            return False

    def _model_retry_loop(self) -> None:
        while self._model_retry_running and not self._model_retry_stop.is_set():
            if not self._models_ready:
                try:
                    model_path = self.get_parameter("model_path").value
                    if model_path:
                        self.get_logger().info("Retry otomatis: mencoba memuat model lagi...")
                        self._reload_model(model_path)
                except Exception as e:
                    self.get_logger().error(f"Error saat retry load model: {e}")
            if self._model_retry_stop.wait(30.0):
                break

    # ------------------------------------------------------------------
    # CAPTURE (thread sendiri, supaya tidak diblokir preview GUI)
    # ------------------------------------------------------------------
    def _capture_loop(self) -> None:
        period = 1.0 / max(self.capture_rate_hz, 1e-3)
        next_time = time.perf_counter()
        while self._running:
            try:
                self._capture_once()
            except Exception as exc:
                self._capture_healthy = False
                now = time.time()
                if (now - self._capture_last_error_log_time) >= self._camera_warn_interval_s:
                    self.get_logger().error(
                        f"Capture loop error (thread tetap hidup): {exc}"
                    )
                    self._capture_last_error_log_time = now
                time.sleep(0.05)
                next_time = time.perf_counter()
                continue

            if self.capture_rate_hz < 29.0:
                next_time += period
                delay = next_time - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                elif delay < -period:
                    next_time = time.perf_counter()

    def _capture_once(self) -> None:
        now = time.time()
        if self.cap is None or not self.cap.isOpened():
            self._capture_healthy = False
            if now >= self._camera_next_retry_time:
                self.get_logger().warn(
                    "Kamera tidak terbuka; mencoba reopen "
                    f"(percobaan {self._camera_retry_count + 1})."
                )
                self._open_camera()
            if self.cap is None or not self.cap.isOpened():
                time.sleep(0.02)
                return
            now = time.time()

        read_error = ""
        try:
            ok, frame = self.cap.read()
        except Exception as exc:
            ok, frame = False, None
            read_error = str(exc)[:120]

        if not ok or frame is None:
            now = time.time()
            self._camera_read_failures += 1
            self._capture_healthy = False
            reason = f" ({read_error})" if read_error else ""
            self._log_camera_warning(
                now,
                "Gagal membaca frame dari webcam "
                f"({self._camera_read_failures}/{self._camera_read_fail_threshold})"
                f"{reason}.",
            )
            if (
                self._camera_read_failures >= self._camera_read_fail_threshold
                and now >= self._camera_next_retry_time
            ):
                self.get_logger().warn(
                    f"Kamera gagal membaca {self._camera_read_failures} frame "
                    "berturut-turut; mencoba reopen."
                )
                self._camera_read_failures = 0
                self._open_camera()
            return

        self._capture_healthy = True
        self._capture_last_success_time = now
        self._camera_read_failures = 0
        self._camera_retry_count = 0
        self._camera_next_retry_time = 0.0

        self._next_frame_id += 1
        frame_item = (self._next_frame_id, time.perf_counter(), frame)
        with self._frame_buffer_lock:
            dropped_frame = len(self._frame_buffer) >= self._frame_buffer.maxlen
            if dropped_frame:
                self._frame_buffer.popleft()
            self._frame_buffer.append(frame_item)
        if dropped_frame:
            self._increment_stat("dropped")

        if not self._models_ready and self.debug_view:
            with self._preview_lock:
                self._latest_debug_frame = frame
                if self._popup_preview_enabled:
                    self._latest_preview_frame = frame
                    self._preview_frame_new = True
            recorder = self._active_recorder_for_submit()
            if recorder is not None:
                recorder.submit(frame)

        self._process_latest_result()

    def _log_camera_warning(self, now: float, message: str) -> None:
        if (now - self._camera_last_warn_time) >= self._camera_warn_interval_s:
            self.get_logger().warn(message)
            self._camera_last_warn_time = now

    def _capture_health_callback(self) -> None:
        """Watchdog 1 Hz: deteksi thread mati atau frame yang berhenti mengalir."""
        if not self._running:
            return
        now = time.time()
        thread = getattr(self, "_capture_thread", None)
        if thread is not None and not thread.is_alive():
            if (now - self._capture_last_error_log_time) >= self._camera_warn_interval_s:
                self.get_logger().error(
                    "Capture thread berhenti; tidak ada frame baru. "
                    "Restart node diperlukan."
                )
                self._capture_last_error_log_time = now
            return

        stale_s = now - self._capture_last_success_time
        if stale_s >= 3.0:
            if (now - self._capture_last_error_log_time) >= self._camera_warn_interval_s:
                self.get_logger().warn(
                    f"Tidak ada frame sukses selama {stale_s:.1f} detik "
                    f"(capture_healthy={self._capture_healthy})."
                )
                self._capture_last_error_log_time = now

    @staticmethod
    def _clamp_bbox(
        bbox: tuple[int, int, int, int], frame_w: int, frame_h: int
    ) -> tuple[int, int, int, int]:
        x, y, w, h = (int(v) for v in bbox)
        x = max(0, min(x, frame_w - 1))
        y = max(0, min(y, frame_h - 1))
        w = max(1, min(w, frame_w - x))
        h = max(1, min(h, frame_h - y))
        return (x, y, w, h)

    def _rebuild_obstacle(
        self,
        obstacle,
        bbox: tuple[int, int, int, int],
        frame_w: int,
        frame_h: int,
    ):
        x, y, w, h = self._clamp_bbox(bbox, frame_w, frame_h)
        distance_m = None
        if (
            self.distance_enabled
            and self.geometry is not None
            and self.classifier.has_ground_reference(obstacle.class_name, w, h)
        ):
            distance_m = estimate_ground_distance(float(y + h), self.geometry)
        return self.classifier.build_obstacle(
            bbox=(x, y, w, h),
            class_name=obstacle.class_name,
            confidence=obstacle.confidence,
            frame_width=frame_w,
            frame_height=frame_h,
            distance_m=distance_m,
        )

    def _refine_obstacles(
        self, frame: np.ndarray, obstacles, now: float
    ) -> list[Any]:
        """Refinement edge-based untuk deteksi frame ini; selalu fallback aman.

        Dipanggil dari thread decision/capture (berurutan), bukan dari worker
        inference paralel, supaya instance LSD dan smoother tidak diakses
        bersamaan.
        """
        refiner = self._edge_refiner
        if refiner is None or not obstacles:
            return list(obstacles)
        frame_h, frame_w = frame.shape[:2]
        refined: list[Any] = []
        for obstacle in obstacles:
            result = refiner.refine(frame, obstacle.bbox, obstacle.class_name)
            if not result.applied:
                refined.append(obstacle)
                continue
            bbox = result.bbox
            if self._edge_smoother is not None:
                bbox = self._edge_smoother.update(
                    obstacle.class_name, bbox, now=now
                )
            refined.append(
                self._rebuild_obstacle(obstacle, bbox, frame_w, frame_h)
            )
        return refined

    def _process_latest_result(self) -> None:
        with self._result_lock:
            result = self._latest_result
            self._latest_result = None

        if result is None:
            return

        result_age = time.perf_counter() - result.captured_at
        if result_age > self.max_inference_result_age_seconds:
            self._increment_stat("stale_results")
            now = time.time()
            if now - self._last_stale_result_log_time >= self._camera_warn_interval_s:
                self.get_logger().warn(
                    f"Hasil inferensi frame {result.frame_id} kedaluwarsa "
                    f"({result_age:.3f}s > "
                    f"{self.max_inference_result_age_seconds:.3f}s), dibuang."
                )
                self._last_stale_result_log_time = now
            return

        raw_obstacles = result.obstacles
        parse_stats = result.parse_stats
        detections_count = result.detections_count
        if raw_obstacles is None or parse_stats is None:
            return

        try:
            edge_active = self._edge_refiner is not None
            refined_obstacles = (
                self._refine_obstacles(result.frame, raw_obstacles, time.monotonic())
                if edge_active
                else raw_obstacles
            )

            # Tracker selalu memakai bbox YOLO mentah untuk asosiasi/konfirmasi;
            # bbox refined dipakai untuk keputusan, gambar, area_ratio, dan jarak.
            tracked_coarse = self._obstacle_tracker.update(raw_obstacles)
            if edge_active:
                refined_by_raw_id = {
                    id(raw): refined
                    for raw, refined in zip(raw_obstacles, refined_obstacles)
                }
                tracked_obstacles = [
                    refined_by_raw_id.get(id(obs), obs) for obs in tracked_coarse
                ]
            else:
                tracked_obstacles = tracked_coarse

            if emergency_stop_required(refined_obstacles, self.thresholds):
                candidate_command = "mundur"
                self._portal_state_machine.reset()
            else:
                portal_decision = self._portal_state_machine.update(
                    tracked_obstacles,
                    self.thresholds,
                )
                portal_active = (
                    portal_decision.state.value != "approach"
                    or portal_decision.command != "maju"
                )
                candidate_command = (
                    portal_decision.command
                    if portal_active
                    else decide_command(tracked_obstacles, self.thresholds)
                )

            command = self._command_stabilizer.update(candidate_command)

            if not self._running or not rclpy.ok():
                return

            msg = String()
            msg.data = command
            self.publisher_.publish(msg)
            command_payload_bytes = len(msg.data.encode("utf-8"))
            self._increment_stat("processed")

            if command != self._last_command:
                self.get_logger().info(f"Perintah: {command}")
                self._last_command = command

            self._log_diagnostics(parse_stats, len(raw_obstacles))

            self._fps_counter += 1
            now_perf = time.perf_counter()
            elapsed = now_perf - self._fps_start_time
            if elapsed >= 1.0:
                self._current_fps = self._fps_counter / elapsed
                self._fps_counter = 0
                self._fps_start_time = now_perf

            if self.debug_view:
                vis = self._draw_debug(
                    result.frame,
                    refined_obstacles,
                    command,
                    candidate_command,
                    tracked_count=len(tracked_obstacles),
                    coarse_obstacles=raw_obstacles if edge_active else None,
                )
                with self._preview_lock:
                    self._latest_debug_frame = vis
                    if self._popup_preview_enabled:
                        self._latest_preview_frame = vis
                        self._preview_frame_new = True
                recorder = self._active_recorder_for_submit()
                if recorder is not None:
                    recorder.submit(vis)

            self._record_telemetry(
                result.inference_started_at,
                result.input_bytes,
                command_payload_bytes,
                detections_count,
            )

        except Exception as e:
            self.get_logger().error(f"Error decision logic: {e}")

    def _increment_stat(self, name: str) -> None:
        with self._result_lock:
            self._stats[name] += 1

    def _store_inference_result(self, result: InferenceResult) -> None:
        with self._result_lock:
            if result.frame_id <= self._highest_result_frame_id:
                self._stats["out_of_order_results"] += 1
                return

            self._highest_result_frame_id = result.frame_id
            if self._latest_result is not None:
                self._stats["superseded_results"] += 1
            self._latest_result = result

    # ------------------------------------------------------------------
    # INFERENCE WORKERS (3 threads paralel di ARM, 1 di non-ARM)
    # ------------------------------------------------------------------
    def _inference_worker(self, worker_id: int) -> None:
        """Thread inference: ambil frame dari deque, inferensi NPU, taruh ke latest_result."""
        while self._running:
            with self._frame_buffer_lock:
                frame_item = self._frame_buffer.popleft() if self._frame_buffer else None
            if frame_item is None:
                time.sleep(0.001)
                continue
            frame_id, captured_at, frame = frame_item

            frame_start = time.perf_counter()
            input_bytes = int(frame.nbytes)

            try:
                with self._model_locks[worker_id]:
                    if not self._models_ready or worker_id >= len(self._models):
                        continue
                    model = self._models[worker_id]
                    raw_obstacles, parse_stats, detections_count = self._process_frame(frame, model)
                    result = InferenceResult(
                        frame_id=frame_id,
                        captured_at=captured_at,
                        frame=frame,
                        obstacles=raw_obstacles,
                        parse_stats=parse_stats,
                        inference_started_at=frame_start,
                        input_bytes=input_bytes,
                        detections_count=detections_count,
                    )
                self._store_inference_result(result)
            except Exception as e:
                self.get_logger().error(f"Worker {worker_id} error: {e}")

    # ------------------------------------------------------------------
    def _process_frame(self, frame: np.ndarray, model: CvModel):
        frame_height, frame_width = frame.shape[:2]

        input_tensor, scale, pad_w, pad_h = prepare_yolo_input(frame, self.model_input_size)
        data_format = model.preferred_data_format
        if data_format == "nchw":
            input_tensor = input_tensor.astype(np.float32) / 255.0
            input_tensor = np.transpose(input_tensor, (0, 3, 1, 2))

        outputs = model.infer(inputs=[input_tensor], data_format=data_format)

        detections, parse_stats = parse_yolo_output_with_stats(
            outputs[0], scale, pad_w, pad_h, frame_width, frame_height,
            conf_threshold=self.conf_threshold, class_names=self.class_names,
        )

        boxes_list: list[list[int]] = []
        confidences_list: list[float] = []
        class_names_list: list[str] = []
        for bbox, conf, class_name in detections:
            boxes_list.append(bbox)
            confidences_list.append(float(conf))
            class_names_list.append(class_name)

        indices = cv2.dnn.NMSBoxes(
            boxes_list, confidences_list, self.conf_threshold, self.nms_iou_threshold
        )

        valid_detections: list[dict[str, Any]] = []
        if len(indices) > 0:
            for i in np.array(indices).flatten():
                valid_detections.append({
                    "box": boxes_list[i],
                    "conf": confidences_list[i],
                    "class_name": class_names_list[i],
                })

        valid_detections = filter_by_size(
            valid_detections, (frame_width, frame_height),
            min_area=self.min_box_area, max_area_ratio=self.max_box_area_ratio,
        )
        valid_detections = nms_by_center(valid_detections, max_center_dist=self.nms_center_distance)

        obstacles = []
        for det in valid_detections:
            x, y, w, h = det["box"]
            x = max(0, min(x, frame_width - 1))
            y = max(0, min(y, frame_height - 1))
            w = max(1, min(w, frame_width - x))
            h = max(1, min(h, frame_height - y))

            distance_m = None
            if (
                self.distance_enabled
                and self.geometry is not None
                and self.classifier.has_ground_reference(det["class_name"], w, h)
            ):
                distance_m = estimate_ground_distance(float(y + h), self.geometry)

            obstacles.append(
                self.classifier.build_obstacle(
                    bbox=(x, y, w, h),
                    class_name=det["class_name"],
                    confidence=det["conf"],
                    frame_width=frame_width,
                    frame_height=frame_height,
                    distance_m=distance_m,
                )
            )

        return obstacles, parse_stats, len(detections)

    # ------------------------------------------------------------------
    def _log_diagnostics(self, parse_stats: YoloParseStats, obstacle_count: int) -> None:
        if not self.diagnostics_log_every_n:
            return
        self._diagnostics_frame_counter += 1
        every_n = max(1, int(self.diagnostics_log_every_n))
        if self._diagnostics_frame_counter % every_n != 0:
            return
        edge_suffix = ""
        if self._edge_refiner is not None:
            edge = self._edge_refiner.stats()
            edge_suffix = (
                f" edge(ok={edge['ok']},fallback={edge['fallback']},"
                f"skipped={edge['skipped']},last={edge['last_reason']})"
            )
        self.get_logger().debug(
            f"cv_diag candidates={parse_stats.total_candidates} "
            f"dropped(shape={parse_stats.dropped_bad_shape},"
            f"conf={parse_stats.dropped_low_confidence},"
            f"box={parse_stats.dropped_invalid_box}) "
            f"before_nms={parse_stats.before_nms} obstacles={obstacle_count} "
            f"buffer_stats(processed={self._stats['processed']},dropped={self._stats['dropped']})"
            f"{edge_suffix}"
        )

    def _record_telemetry(
        self, frame_start: float, incoming_bytes: int, output_bytes: int, detected_count: int | None
    ) -> None:
        if self._telemetry_writer is None or self._telemetry_window is None:
            return
        latency_ms = (time.perf_counter() - frame_start) * 1000.0
        sample = self._telemetry_window.add_frame(
            mode="obstacle_avoidance",
            latency_ms=latency_ms,
            incoming_bytes=incoming_bytes,
            output_bytes=output_bytes,
            detected_count=detected_count,
        )
        if sample is not None:
            self._telemetry_writer.write_sample(sample)

    # ------------------------------------------------------------------
    @staticmethod
    def _blend_panel(
        vis: np.ndarray,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        bg_color: tuple[int, int, int] = (20, 24, 30),
        border_color: tuple[int, int, int] = (75, 85, 100),
        alpha: float = 0.72,
    ) -> None:
        h, w = vis.shape[:2]
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(w, x2), min(h, y2)
        if x2 <= x1 or y2 <= y1:
            return
        roi = vis[y1:y2, x1:x2]
        overlay = np.empty_like(roi)
        overlay[:] = bg_color
        cv2.addWeighted(overlay, alpha, roi, 1.0 - alpha, 0.0, dst=roi)
        cv2.rectangle(vis, (x1, y1), (x2 - 1, y2 - 1), border_color, 1)

    def _draw_debug(
        self,
        frame: np.ndarray,
        obstacles,
        command: str,
        candidate_command: str,
        tracked_count: int,
        coarse_obstacles: list[Any] | None = None,
    ) -> np.ndarray:
        vis = frame.copy()
        frame_h, frame_w = vis.shape[:2]
        font = cv2.FONT_HERSHEY_SIMPLEX

        # Bila edge refinement aktif, tampilkan bbox YOLO mentah sebagai kotak
        # tipis abu-abu di belakang bbox utama supaya selisihnya terlihat.
        if coarse_obstacles:
            for coarse in coarse_obstacles:
                cx, cy, cw, ch = coarse.bbox
                cv2.rectangle(vis, (cx, cy), (cx + cw, cy + ch), (225, 225, 225), 1)

        box_colors = {
            ObstacleType.VERTICAL: (60, 76, 231),
            ObstacleType.HORIZONTAL: (235, 140, 40),
            ObstacleType.UNKNOWN: (0, 215, 255),
        }
        for obs in obstacles:
            x, y, w, h = obs.bbox
            color = box_colors[obs.obstacle_type]
            cv2.rectangle(vis, (x, y), (x + w, y + h), color, 2)

            metric = (
                f"{obs.distance_m * 100.0:.1f} cm"
                if obs.distance_m is not None
                else f"{obs.area_ratio * 100:.1f}%"
            )
            label = f"{obs.class_name} {obs.confidence:.2f} | {metric}"
            (tw, th), baseline = cv2.getTextSize(label, font, 0.48, 1)
            pad_x, pad_y = 6, 4
            pill_w = tw + pad_x * 2
            pill_h = th + baseline + pad_y * 2

            px1 = max(0, min(x, frame_w - pill_w))
            py1 = y - pill_h if y >= pill_h else y
            py1 = max(0, min(py1, frame_h - pill_h))
            cv2.rectangle(vis, (px1, py1), (px1 + pill_w, py1 + pill_h), color, -1)
            cv2.putText(
                vis,
                label,
                (px1 + pad_x, py1 + pad_y + th),
                font,
                0.48,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        # ---------------- Top-left status card ----------------
        cmd_colors = {
            "maju": (90, 225, 120),
            "merunduk": (255, 195, 70),
            "berhenti": (0, 200, 255),
            "kiri": (0, 210, 255),
            "kanan": (0, 210, 255),
            "mundur": (75, 75, 255),
        }
        cmd_color = cmd_colors.get(command, (235, 235, 235))
        cmd_text = f"CMD: {command.upper()}"
        cand_text = f" -> {candidate_command}" if candidate_command != command else ""
        line2_text = f"Detected: {len(obstacles)}   Tracked: {tracked_count}"
        line3_text = f"Processed: {self._stats['processed']}   Drop: {self._stats['dropped']}"
        edge_line_text: str | None = None
        if self._edge_refiner is not None:
            edge = self._edge_refiner.stats()
            edge_classes = "+".join(self._edge_config.class_names)
            edge_line_text = (
                f"Edge refine ON: ok={edge['ok']} fb={edge['fallback']} "
                f"skip={edge['skipped']} ({edge_classes})"
            )

        (cw, _), _ = cv2.getTextSize(cmd_text, font, 0.68, 2)
        (cdw, _), _ = cv2.getTextSize(cand_text, font, 0.48, 1) if cand_text else ((0, 0), 0)
        (l2w, _), _ = cv2.getTextSize(line2_text, font, 0.46, 1)
        (l3w, _), _ = cv2.getTextSize(line3_text, font, 0.46, 1)
        l4w = (
            cv2.getTextSize(edge_line_text, font, 0.46, 1)[0][0]
            if edge_line_text is not None
            else 0
        )
        panel_w = max(220, cw + cdw + 24, l2w + 24, l3w + 24, l4w + 24)
        panel_h = 104 if edge_line_text is not None else 84

        self._blend_panel(vis, 10, 10, 10 + panel_w, 10 + panel_h)
        cv2.putText(vis, cmd_text, (22, 36), font, 0.68, cmd_color, 2, cv2.LINE_AA)
        if cand_text:
            cv2.putText(vis, cand_text, (22 + cw, 35), font, 0.48, (0, 215, 255), 1, cv2.LINE_AA)
        cv2.line(vis, (20, 45), (panel_w, 45), (60, 68, 82), 1)
        cv2.putText(vis, line2_text, (22, 64), font, 0.46, (225, 230, 238), 1, cv2.LINE_AA)
        cv2.putText(vis, line3_text, (22, 84), font, 0.46, (185, 195, 210), 1, cv2.LINE_AA)
        if edge_line_text is not None:
            cv2.putText(vis, edge_line_text, (22, 104), font, 0.46, (140, 230, 255), 1, cv2.LINE_AA)

        # ---------------- Top-right FPS badge ----------------
        fps_text = f"FPS {self._current_fps:4.1f}"
        (fw, fh), _ = cv2.getTextSize(fps_text, font, 0.58, 2)
        fps_w = fw + 22
        fps_h = fh + 16
        fx1 = max(10, frame_w - fps_w - 10)
        self._blend_panel(vis, fx1, 10, fx1 + fps_w, 10 + fps_h)
        cv2.putText(vis, fps_text, (fx1 + 11, 10 + 8 + fh), font, 0.58, (0, 235, 255), 2, cv2.LINE_AA)

        return vis

    def _start_preview_thread(self) -> None:
        if self._preview_thread is not None and self._preview_thread.is_alive():
            return
        self._preview_stop_event.clear()
        self._preview_thread = threading.Thread(
            target=self._preview_loop, daemon=True, name="preview-gui"
        )
        self._preview_thread.start()

    def _preview_loop(self) -> None:
        """Thread khusus GUI preview: semua cv2.imshow/waitKey/destroyWindow di sini.

        Kalau X11 forwarding lewat SSH macet, hanya thread ini yang tertahan;
        ROS main thread, capture/decision, dan penulis video tetap jalan.
        """
        period = 1.0 / self._preview_fps
        try:
            while (
                self._running
                and self._popup_preview_enabled
                and not self._preview_stop_event.is_set()
            ):
                with self._preview_lock:
                    if self._preview_frame_new and self._latest_preview_frame is not None:
                        vis = self._latest_preview_frame
                        self._preview_frame_new = False
                    else:
                        vis = None
                if vis is None:
                    self._preview_stop_event.wait(0.005)
                    continue

                started = time.perf_counter()
                display = vis
                if self._preview_scale < 0.999:
                    try:
                        display = cv2.resize(
                            vis,
                            None,
                            fx=self._preview_scale,
                            fy=self._preview_scale,
                            interpolation=cv2.INTER_AREA,
                        )
                    except Exception as exc:
                        self.get_logger().warn(
                            f"Gagal resize preview ({exc}); memakai skala 1.0."
                        )
                        self._preview_scale = 1.0
                        display = vis
                try:
                    cv2.imshow(self._preview_window_name, display)
                    self._preview_window_opened = True
                    key = cv2.waitKey(1) & 0xFF
                except Exception as exc:
                    self.get_logger().warn(
                        f"Gagal render preview window ({exc}); jendela preview "
                        "dinonaktifkan. Node tetap berjalan dan kontrol via topic "
                        f"'{self._debug_command_topic}' tetap aktif."
                    )
                    self._popup_preview_enabled = False
                    break

                if key in (27, ord("q"), ord("Q")):
                    self.get_logger().info(
                        "Preview ditutup oleh user (q/Esc); node tetap berjalan."
                    )
                    self._stop_debug_recording()
                    self._popup_preview_enabled = False
                    break
                if key in (ord("s"), ord("S")):
                    self._request_debug_photo(vis)
                elif key in (ord("r"), ord("R")):
                    self._toggle_debug_recording(vis)

                remaining = period - (time.perf_counter() - started)
                if remaining > 0.0:
                    self._preview_stop_event.wait(remaining)
        except Exception as exc:
            self.get_logger().error(f"Preview thread berhenti karena error: {exc}")
            self._popup_preview_enabled = False
        finally:
            self._close_preview_window()

    def _request_debug_photo(self, image: np.ndarray) -> None:
        if not getattr(self, "_running", False):
            return
        try:
            snapshot = image.copy()
        except Exception as exc:
            self.get_logger().error(f"Gagal menyalin frame untuk foto debug: {exc}")
            return
        threading.Thread(
            target=self._save_debug_photo,
            args=(snapshot,),
            daemon=True,
            name="debug-photo-save",
        ).start()

    def _save_debug_photo(self, image: np.ndarray) -> None:
        try:
            os.makedirs(self._debug_capture_dir, exist_ok=True)
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = os.path.join(self._debug_capture_dir, f"debug_photo_{timestamp}.jpg")
            if cv2.imwrite(path, image):
                self.get_logger().info(f"Foto debug disimpan: {path}")
            else:
                self.get_logger().error(f"Gagal menyimpan foto debug: {path}")
        except Exception as exc:
            self.get_logger().error(f"Gagal menyimpan foto debug: {exc}")

    def _debug_command_callback(self, msg: String) -> None:
        """Kontrol debug lewat ROS topic (tanpa butuh fokus jendela X11)."""
        if not getattr(self, "_running", False):
            return
        command = msg.data.strip().lower()
        start_cmds = {"start", "record_start", "start_record", "start_recording"}
        stop_cmds = {"stop", "record_stop", "stop_record", "stop_recording"}
        toggle_cmds = {"toggle", "record_toggle", "record", "r"}
        photo_cmds = {"photo", "snapshot", "s"}

        if command in stop_cmds:
            self._stop_debug_recording()
            return
        if command not in start_cmds | toggle_cmds | photo_cmds:
            self.get_logger().warn(
                f"Perintah debug tidak dikenal: '{msg.data}' "
                "(pakai start|stop|toggle|photo)."
            )
            return

        if command in toggle_cmds and self._recording_is_active():
            self._stop_debug_recording()
            return

        with self._preview_lock:
            image = self._latest_debug_frame
        if image is None:
            self.get_logger().warn(
                "Perintah debug diabaikan: belum ada frame debug yang siap."
            )
            return

        if command in photo_cmds:
            self._request_debug_photo(image)
        else:
            self._start_debug_recording(image)

    def _toggle_debug_recording(self, image: np.ndarray) -> None:
        if self._recording_is_active():
            self._stop_debug_recording()
        else:
            self._start_debug_recording(image)

    def _start_debug_recording(self, image: np.ndarray) -> bool:
        if not getattr(self, "_running", False):
            return False
        logger = self.get_logger()
        with self._recording_lock:
            self._prune_recorders_locked()
            if (
                self._active_recorder is not None
                and self._active_recorder.is_alive()
                and not self._active_recorder.stop_requested
            ):
                logger.warn("Rekaman debug masih aktif; abaikan permintaan mulai.")
                return False
            self._active_recorder = None
            try:
                os.makedirs(self._debug_capture_dir, exist_ok=True)
            except OSError as exc:
                logger.error(
                    f"Gagal membuat folder capture '{self._debug_capture_dir}': {exc}"
                )
                return False
            height, width = image.shape[:2]
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            path = os.path.join(self._debug_capture_dir, f"debug_video_{timestamp}.avi")
            writer = cv2.VideoWriter(
                path,
                cv2.VideoWriter_fourcc(*"MJPG"),
                self._recording_fps,
                (width, height),
            )
            if not writer.isOpened():
                writer.release()
                logger.error(f"Tidak bisa membuat video debug: {path}")
                return False
            recorder = _VideoRecorder(writer, path, self._recording_fps, logger)
            self._active_recorder = recorder
            self._recorders.append(recorder)
        logger.info(
            f"Mulai merekam video debug: {path} "
            f"(target {self._recording_fps:.1f} FPS)."
        )
        return True

    def _stop_debug_recording(self) -> None:
        """Minta writer berhenti; release/penutupan file terjadi di thread writer."""
        with self._recording_lock:
            recorder = self._active_recorder
            self._active_recorder = None
        if recorder is None:
            return
        if recorder.is_alive() and not recorder.stop_requested:
            self.get_logger().info(f"Menghentikan rekaman debug: {recorder.path}")
        recorder.stop()

    def _active_recorder_for_submit(self) -> _VideoRecorder | None:
        with self._recording_lock:
            recorder = self._active_recorder
            if recorder is None:
                return None
            if not recorder.is_alive() or recorder.stop_requested:
                self._active_recorder = None
                return None
            return recorder

    def _recording_is_active(self) -> bool:
        return self._active_recorder_for_submit() is not None

    def _prune_recorders_locked(self) -> None:
        self._recorders = [rec for rec in self._recorders if rec.is_alive()]

    def _join_recorders(self, timeout: float) -> None:
        with self._recording_lock:
            recorders = list(self._recorders)
        deadline = time.perf_counter() + max(0.0, timeout)
        for recorder in recorders:
            if not recorder.is_alive():
                continue
            recorder.stop()
            remaining = max(0.0, deadline - time.perf_counter())
            if not recorder.join(remaining):
                try:
                    self.get_logger().warn(
                        f"Writer video debug '{recorder.path}' belum selesai saat shutdown."
                    )
                except Exception:
                    pass

    def _close_preview_window(self) -> None:
        if not self._preview_window_opened:
            return
        try:
            cv2.destroyWindow(self._preview_window_name)
        except Exception:
            pass
        finally:
            self._preview_window_opened = False

    # ------------------------------------------------------------------
    def destroy_node(self) -> None:
        if getattr(self, "_destroying", False):
            return
        self._destroying = True
        try:
            logger = self.get_logger()
        except Exception:
            logger = None
        if logger is not None:
            logger.info("Shutting down vision_avoidance_node...")
        self._running = False
        self._popup_preview_enabled = False
        if hasattr(self, "_preview_stop_event"):
            self._preview_stop_event.set()
        if hasattr(self, "_recording_lock"):
            self._stop_debug_recording()

        if hasattr(self, "_model_retry_running"):
            self._model_retry_running = False
        retry_stopped = True
        if hasattr(self, "_model_retry_stop"):
            self._model_retry_stop.set()
        if hasattr(self, "_model_retry_thread"):
            self._model_retry_thread.join(timeout=2.0)
            retry_stopped = not self._model_retry_thread.is_alive()
            if not retry_stopped and logger is not None:
                logger.error("Model retry thread masih aktif; model tidak akan dilepas saat shutdown.")

        capture_stopped = True
        if hasattr(self, "_capture_thread"):
            self._capture_thread.join(timeout=2.0)
            capture_stopped = not self._capture_thread.is_alive()
            if not capture_stopped and logger is not None:
                logger.warn("Capture thread tidak berhenti dengan bersih.")

        workers_stopped = True
        for i, t in enumerate(getattr(self, "_worker_threads", [])):
            t.join(timeout=2.0)
            if t.is_alive():
                workers_stopped = False
                if logger is not None:
                    logger.warn(f"Worker thread {i} tidak berhenti dengan bersih.")

        cap = getattr(self, "cap", None)
        if capture_stopped and cap is not None:
            cap.release()
        elif cap is not None and logger is not None:
            logger.error("Kamera tidak dilepas karena capture thread masih aktif.")

        models = getattr(self, "_models", [])
        if retry_stopped and workers_stopped:
            for m in models:
                m.release()
            models.clear()
            self._models_ready = False
        elif models and logger is not None:
            logger.error("Model tidak dilepas karena masih mungkin sedang digunakan.")

        preview_thread = getattr(self, "_preview_thread", None)
        if preview_thread is not None and preview_thread.is_alive():
            preview_thread.join(timeout=1.5)
            if preview_thread.is_alive() and logger is not None:
                logger.warn(
                    "Preview thread masih tertahan (kemungkinan X11/SSH macet); "
                    "thread daemon dilewati saat shutdown."
                )

        if hasattr(self, "_recording_lock"):
            self._stop_debug_recording()
            self._join_recorders(timeout=8.0)
        telemetry_writer = getattr(self, "_telemetry_writer", None)
        if telemetry_writer is not None:
            telemetry_writer.close()
        # Jendela preview ditutup oleh preview thread sendiri (finally) karena
        # OpenCV/GTK window harus dioperasikan dari thread yang membuatnya.

        stats = getattr(self, "_stats", None)
        if logger is not None and stats is not None:
            logger.info(
                f"Statistik akhir - processed={stats['processed']}, "
                f"dropped_frames={stats['dropped']}, "
                f"stale_results={stats['stale_results']}, "
                f"superseded_results={stats['superseded_results']}, "
                f"out_of_order_results={stats['out_of_order_results']}"
            )
        try:
            super().destroy_node()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = VisionAvoidanceNode.__new__(VisionAvoidanceNode)
    try:
        VisionAvoidanceNode.__init__(node)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Saat Ctrl-C, ros2 launch bisa meneruskan SIGINT kedua ke node. Abaikan
        # SIGINT selama cleanup supaya join thread & flush video tidak terpotong.
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
        except (ValueError, OSError):
            pass
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    main()
