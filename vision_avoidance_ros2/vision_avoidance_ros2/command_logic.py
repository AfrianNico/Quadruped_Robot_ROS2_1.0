"""
command_logic.py

Logika pengambilan keputusan gerak.

Prioritas (dari atas ke bawah, berhenti begitu 1 kondisi terpenuhi):
  1. Rintangan VERTICAL sangat dekat di jalur tengah -> "mundur".
  2. Rintangan VERTICAL dekat di jalur tengah -> "kiri" / "kanan".
  3. Rintangan HORIZONTAL dekat di jalur tengah, jika lintasan bebas dari
     rintangan vertical -> "merunduk".
  4. Tidak ada rintangan berarti di jalur tengah
     -> "maju"

CommandTemporalFilter menjaga command tetap stabil: perubahan normal baru
diterapkan setelah beberapa frame kandidat yang sama. "mundur" tetap
diterapkan segera sebagai tindakan keselamatan.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from vision_avoidance_ros2.obstacle_classifier import Obstacle, ObstacleType


@dataclass(frozen=True)
class CommandThresholds:
    near_threshold_duck: float = 0.06
    near_threshold_turn: float = 0.05
    near_threshold_stop: float = 0.15
    center_zone_min: float = 0.30
    center_zone_max: float = 0.70
    top_zone_max: float = 0.55

    # opsional -- jarak metrik (meter), lihat docstring modul
    near_distance_stop_m: float | None = None
    near_distance_turn_m: float | None = None
    near_distance_duck_m: float | None = None


class CommandStabilizer:
    """Mengurangi command yang berkedip karena hasil deteksi per-frame.

    Perubahan command normal harus muncul konsisten selama
    ``confirmation_frames`` frame. Command ``mundur`` tidak ditunda agar
    tindakan keselamatan tetap responsif.
    """

    def __init__(self, confirmation_frames: int = 3) -> None:
        self._confirmation_frames = max(1, int(confirmation_frames))
        self._stable_command: str | None = None
        self._pending_command: str | None = None
        self._pending_count = 0

    def update(self, candidate: str) -> str:
        if self._stable_command is None or candidate in ("mundur", "berhenti", "merunduk"):
            self._stable_command = candidate
            self._pending_command = None
            self._pending_count = 0
            return candidate

        if candidate == self._stable_command:
            self._pending_command = None
            self._pending_count = 0
            return self._stable_command

        if candidate != self._pending_command:
            self._pending_command = candidate
            self._pending_count = 1
        else:
            self._pending_count += 1

        if self._pending_count >= self._confirmation_frames:
            self._stable_command = candidate
            self._pending_command = None
            self._pending_count = 0

        return self._stable_command


def _is_near_stop(o: Obstacle, thresholds: CommandThresholds) -> bool:
    if (
        o.obstacle_type == ObstacleType.VERTICAL
        and o.distance_m is not None
        and thresholds.near_distance_stop_m is not None
    ):
        return o.distance_m <= thresholds.near_distance_stop_m
    return o.area_ratio >= thresholds.near_threshold_stop


def _is_near_turn(o: Obstacle, thresholds: CommandThresholds) -> bool:
    if (
        o.obstacle_type == ObstacleType.VERTICAL
        and o.distance_m is not None
        and thresholds.near_distance_turn_m is not None
    ):
        return o.distance_m <= thresholds.near_distance_turn_m
    return o.area_ratio >= thresholds.near_threshold_turn


def _is_near_duck(o: Obstacle, thresholds: CommandThresholds) -> bool:
    if o.distance_m is not None and thresholds.near_distance_duck_m is not None:
        return o.distance_m <= thresholds.near_distance_duck_m
    return o.area_ratio >= thresholds.near_threshold_duck


def _center_obstacles(obstacles: list[Obstacle], thresholds: CommandThresholds) -> list[Obstacle]:
    return [
        o for o in obstacles
        if thresholds.center_zone_min <= o.center_x_ratio <= thresholds.center_zone_max
    ]


def emergency_stop_required(obstacles: list[Obstacle], thresholds: CommandThresholds) -> bool:
    """True bila rintangan vertical sangat dekat perlu mundur segera.

    Fungsi ini sengaja dapat dipanggil pada deteksi mentah, sebelum tracker,
    supaya keselamatan tidak menunggu konfirmasi beberapa frame.
    """
    return any(
        o.obstacle_type == ObstacleType.VERTICAL and _is_near_stop(o, thresholds)
        for o in _center_obstacles(obstacles, thresholds)
    )


def decide_command(obstacles: list[Obstacle], thresholds: CommandThresholds) -> str:
    center_obstacles = _center_obstacles(obstacles, thresholds)

    # 1) Rintangan vertical sangat dekat selalu menang atas portal.
    if emergency_stop_required(obstacles, thresholds):
        return "mundur"

    # 2) Rintangan VERTICAL cukup dekat di jalur tengah -> belok ke sisi
    # yang paling lapang. Hanya vertical yang dihitung: portal horizontal
    # tidak boleh membelokkan pilihan kiri/kanan.
    vertical_center = [
        o for o in center_obstacles
        if o.obstacle_type == ObstacleType.VERTICAL and _is_near_turn(o, thresholds)
    ]
    if vertical_center:
        vertical_obstacles = [o for o in obstacles if o.obstacle_type == ObstacleType.VERTICAL]
        left_load = sum(o.area_ratio for o in vertical_obstacles if o.center_x_ratio < 0.5)
        right_load = sum(o.area_ratio for o in vertical_obstacles if o.center_x_ratio >= 0.5)
        return "kanan" if left_load >= right_load else "kiri"

    # 3) HORIZONTAL -> merunduk hanya setelah lintasan aman dari vertical.
    for o in center_obstacles:
        if (
            o.obstacle_type == ObstacleType.HORIZONTAL
            and o.center_y_ratio <= thresholds.top_zone_max
            and _is_near_duck(o, thresholds)
        ):
            return "merunduk"

    # 4) Default -> maju
    return "maju"


class PortalState(Enum):
    APPROACH = "approach"
    VERIFY = "verify"
    DUCKING = "ducking"


@dataclass(frozen=True)
class PortalDecision:
    state: PortalState
    command: str
    verified_frames: int = 0
    confidence: float = 0.0


class PortalStateMachine:
    """State machine khusus obstacle portal/horizontal.

    APPROACH  : maju sampai portal berada dalam jarak stop.
    VERIFY    : berhenti dan menunggu deteksi portal konsisten + confidence cukup.
    DUCKING   : kirim "merunduk" selama beberapa frame, lalu kembali APPROACH.
    """

    def __init__(
        self,
        *,
        portal_class_name: str = "Portal",
        stop_area_ratio: float = 0.12,
        verification_frames: int = 5,
        duck_frames: int = 20,
        verification_confidence: float = 0.75,
    ) -> None:
        self.portal_class_name = portal_class_name.strip().lower()
        self.stop_area_ratio = max(0.0, min(1.0, float(stop_area_ratio)))
        self.verification_frames = max(1, int(verification_frames))
        self.duck_frames = max(1, int(duck_frames))
        self.verification_confidence = max(0.0, min(1.0, float(verification_confidence)))
        self.state = PortalState.APPROACH
        self.verified_frames = 0
        self.duck_remaining = 0

    def reset(self) -> None:
        self.state = PortalState.APPROACH
        self.verified_frames = 0
        self.duck_remaining = 0

    def _portal_near(
        self,
        portal: Obstacle,
        thresholds: CommandThresholds,
    ) -> bool:
        if portal.distance_m is not None and thresholds.near_distance_duck_m is not None:
            return portal.distance_m <= thresholds.near_distance_duck_m
        return portal.area_ratio >= self.stop_area_ratio

    def _find_portal(
        self,
        obstacles: list[Obstacle],
        thresholds: CommandThresholds,
    ) -> Obstacle | None:
        candidates = [
            obstacle
            for obstacle in obstacles
            if obstacle.obstacle_type == ObstacleType.HORIZONTAL
            and obstacle.class_name.strip().lower() == self.portal_class_name
            and thresholds.center_zone_min <= obstacle.center_x_ratio <= thresholds.center_zone_max
        ]
        if not candidates:
            return None
        return max(candidates, key=lambda obstacle: obstacle.confidence)

    def update(
        self,
        obstacles: list[Obstacle],
        thresholds: CommandThresholds,
    ) -> PortalDecision:
        portal = self._find_portal(obstacles, thresholds)

        if self.state == PortalState.DUCKING:
            if self.duck_remaining > 0:
                self.duck_remaining -= 1
                return PortalDecision(PortalState.DUCKING, "merunduk", self.verified_frames, portal.confidence if portal else 0.0)
            self.reset()
            return PortalDecision(PortalState.APPROACH, "maju")

        if portal is None:
            if self.state == PortalState.VERIFY:
                self.reset()
                return PortalDecision(PortalState.APPROACH, "maju")
            return PortalDecision(PortalState.APPROACH, "maju")

        if not self._portal_near(portal, thresholds):
            if self.state == PortalState.VERIFY:
                self.verified_frames = 0
                self.state = PortalState.APPROACH
            return PortalDecision(PortalState.APPROACH, "maju", confidence=portal.confidence)

        if self.state == PortalState.APPROACH:
            self.state = PortalState.VERIFY
            self.verified_frames = 0

        if portal.confidence >= self.verification_confidence:
            self.verified_frames += 1
        else:
            self.verified_frames = 0

        if self.verified_frames >= self.verification_frames:
            self.state = PortalState.DUCKING
            self.duck_remaining = max(0, self.duck_frames - 1)
            return PortalDecision(
                PortalState.DUCKING,
                "merunduk",
                self.verified_frames,
                portal.confidence,
            )

        return PortalDecision(
            PortalState.VERIFY,
            "berhenti",
            self.verified_frames,
            portal.confidence,
        )
