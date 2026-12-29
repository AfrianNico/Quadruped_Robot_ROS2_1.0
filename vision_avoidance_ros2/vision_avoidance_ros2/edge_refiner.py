"""
edge_refiner.py

Refinement bounding box berbasis tepi (YOLO + edge-based bounding box refinement).

Modul ini TIDAK menjalankan model YOLO lagi. Input-nya adalah frame asli (BGR)
yang sama dengan yang dipakai YOLO, bbox kasar hasil YOLO (x, y, w, h) dalam
koordinat frame asli, dan nama kelas. Langkahnya:

  1. Crop ROI di sekitar bbox kasar (dengan margin ke luar).
  2. Deteksi segmen garis (Line Segment Detector / LSD) pada ROI.
  3. Ambil garis vertikal (kaki) dan horizontal (palang atas).
  4. Tentukan tepi luar kaki kiri/kanan, tepi atas palang, dan batas bawah kaki.
  5. Validasi hasil terhadap bbox kasar; kalau gagal -> fallback ke bbox YOLO.

Versi ini mendukung dua topologi:
  - `portal`: dua kaki vertikal + satu palang atas (kelas `Portal`).
  - `pole`: satu batang vertikal tunggal (kelas `Tiang`).
Kelas lain tidak di-refine dan otomatis memakai bbox YOLO.

Smoothing antar-frame disediakan terpisah lewat `EdgeRefinementSmoother` supaya
bisa dipakai di thread decision yang berurutan (bukan di worker inference yang
paralel).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np


@dataclass(frozen=True)
class EdgeRefinementConfig:
    """Parameter refinement edge-based (nilai default aman untuk Portal)."""

    enabled: bool = False
    class_names: tuple[str, ...] = ("Portal", "Tiang")
    # Pemetaan kelas -> topologi ("portal" = 2 kaki + palang atas,
    # "pole" = tiang tunggal vertikal).
    topology: tuple[tuple[str, str], ...] = (
        ("Portal", "portal"),
        ("Tiang", "pole"),
    )
    roi_margin_ratio: float = 0.15
    max_line_tilt_deg: float = 12.0
    min_vertical_line_ratio: float = 0.12
    min_vertical_coverage_ratio: float = 0.22
    min_horizontal_line_ratio: float = 0.18
    min_top_bar_span_ratio: float = 0.45
    max_side_shift_ratio: float = 0.15
    min_size_ratio: float = 0.75
    max_size_ratio: float = 1.05
    # Validasi khusus topologi pole (tiang): bbox YOLO objek tipis biasanya
    # lebih longgar di kiri/kanan daripada portal, jadi batasnya lebih permisif.
    pole_max_side_shift_ratio: float = 0.30
    pole_min_width_ratio: float = 0.45
    smoothing_enabled: bool = True
    smoothing_alpha: float = 0.4
    smoothing_min_iou: float = 0.3
    smoothing_max_side_jump_ratio: float = 0.2
    smoothing_max_age_s: float = 1.0


@dataclass(frozen=True)
class EdgeRefineResult:
    """Hasil satu kali refinement untuk satu bbox."""

    bbox: tuple[int, int, int, int]
    applied: bool
    reason: str


@dataclass
class _Line:
    length: float
    mid: float  # x tengah untuk garis vertikal, y tengah untuk horizontal
    a: float    # koordinat awal sumbu utama (y untuk vertikal, x untuk horizontal)
    b: float    # koordinat akhir sumbu utama
    lo: float   # batas bawah sumbu minor (x untuk vertikal, y untuk horizontal)
    hi: float   # batas atas sumbu minor (x untuk vertikal, y untuk horizontal)


@dataclass
class _Leg:
    outer: float  # x tepi luar (min untuk kaki kiri, max untuk kaki kanan)
    inner: float  # x tepi dalam (sisi yang menghadap ke tengah portal)
    y_max: float  # ujung bawah garis vertikal kaki


@dataclass
class _SmoothState:
    class_name: str
    left: float
    top: float
    right: float
    bottom: float
    last_seen: float


def _box_iou_edges(
    a: tuple[float, float, float, float], b: tuple[float, float, float, float]
) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


def _interval_coverage(lines: list[_Line]) -> float:
    """Total panjang union interval [a, b] dari sekumpulan garis."""
    if not lines:
        return 0.0
    intervals = sorted((line.a, line.b) for line in lines)
    total = 0.0
    start, end = intervals[0]
    for nxt_start, nxt_end in intervals[1:]:
        if nxt_start <= end:
            end = max(end, nxt_end)
        else:
            total += end - start
            start, end = nxt_start, nxt_end
    return total + (end - start)


class EdgeBBoxRefiner:
    """Refinement bbox Portal/Tiang memakai garis tepi di dalam ROI.

    Instance ini memakai satu objek LSD OpenCV dan penghitung statistik.
    Panggil dari satu thread saja (di vision_node: thread decision/capture),
    jangan dari beberapa inference worker paralel.
    """

    _LEFT_OUTWARD = 0.01
    _LEFT_INWARD = 0.10
    _RIGHT_OUTWARD = 0.01
    _RIGHT_INWARD = 0.10
    _TOP_OUTWARD = 0.03
    _TOP_INWARD = 0.25
    _TOP_SPAN_TOLERANCE = 0.03
    _MAX_LEG_WIDTH = 0.08
    _FOOT_YMAX_TILT_DEG = 8.0

    def __init__(self, config: EdgeRefinementConfig) -> None:
        self._config = config
        self._enabled_classes = {str(name) for name in config.class_names}
        self._topology_by_class = {
            str(name): str(topology) for name, topology in config.topology
        }
        self._lsd: Any | None = None
        if hasattr(cv2, "createLineSegmentDetector"):
            try:
                self._lsd = cv2.createLineSegmentDetector(0)
            except cv2.error:
                self._lsd = None
        self._ok_count = 0
        self._fallback_count = 0
        self._skipped_count = 0
        self._last_reason = "none"

    @property
    def config(self) -> EdgeRefinementConfig:
        return self._config

    def stats(self) -> dict[str, Any]:
        return {
            "ok": self._ok_count,
            "fallback": self._fallback_count,
            "skipped": self._skipped_count,
            "last_reason": self._last_reason,
        }

    def refine(
        self,
        frame: np.ndarray,
        bbox: tuple[int, int, int, int],
        class_name: str,
    ) -> EdgeRefineResult:
        """Coba perketat bbox kasar; selalu kembalikan bbox yang aman dipakai."""
        if not self._config.enabled:
            self._skipped_count += 1
            return EdgeRefineResult(bbox=bbox, applied=False, reason="disabled")
        if class_name not in self._enabled_classes:
            self._skipped_count += 1
            return EdgeRefineResult(bbox=bbox, applied=False, reason="class_not_enabled")

        topology = self._topology_by_class.get(class_name)
        if topology not in ("portal", "pole"):
            topology = None

        def fallback(reason: str) -> EdgeRefineResult:
            self._fallback_count += 1
            self._last_reason = reason
            return EdgeRefineResult(bbox=bbox, applied=False, reason=reason)

        if frame is None or getattr(frame, "ndim", 0) < 2:
            return fallback("invalid_frame")
        if self._lsd is None:
            return fallback("lsd_unavailable")

        frame_h, frame_w = frame.shape[:2]
        bx, by, bw, bh = (int(v) for v in bbox)
        if bw <= 0 or bh <= 0:
            return fallback("invalid_bbox")
        if bw < 24 or bh < 24:
            return fallback("roi_too_small")

        left, top, right, bottom = bx, by, bx + bw, by + bh
        cfg = self._config
        margin_x = int(round(bw * cfg.roi_margin_ratio))
        margin_y = int(round(bh * cfg.roi_margin_ratio))
        x0 = max(0, left - margin_x)
        y0 = max(0, top - margin_y)
        x1 = min(frame_w, right + margin_x)
        y1 = min(frame_h, bottom + margin_y)
        if x1 - x0 < 16 or y1 - y0 < 16:
            return fallback("roi_too_small")

        roi = frame[y0:y1, x0:x1]
        try:
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            raw = self._lsd.detect(gray)
        except cv2.error:
            return fallback("lsd_failed")
        segs = None if raw is None else (raw[0] if isinstance(raw, (tuple, list)) else raw)
        if segs is None:
            return fallback("no_lines")

        vertical: list[_Line] = []
        horizontal: list[_Line] = []
        min_v_len = cfg.min_vertical_line_ratio * bh
        min_h_len = cfg.min_horizontal_line_ratio * bw
        tilt = cfg.max_line_tilt_deg
        for seg in np.asarray(segs, dtype=np.float32).reshape(-1, 4):
            xa, ya, xb, yb = (float(v) for v in seg)
            xa, xb = xa + x0, xb + x0
            ya, yb = ya + y0, yb + y0
            dx, dy = xb - xa, yb - ya
            length = math.hypot(dx, dy)
            if length <= 0.0:
                continue
            angle = abs(math.degrees(math.atan2(dy, dx)))
            if abs(angle - 90.0) <= tilt and length >= min_v_len:
                vertical.append(
                    _Line(
                        length=length,
                        mid=(xa + xb) / 2.0,
                        a=min(ya, yb),
                        b=max(ya, yb),
                        lo=min(xa, xb),
                        hi=max(xa, xb),
                    )
                )
            elif (angle <= tilt or angle >= 180.0 - tilt) and length >= min_h_len:
                horizontal.append(
                    _Line(
                        length=length,
                        mid=(ya + yb) / 2.0,
                        a=min(xa, xb),
                        b=max(xa, xb),
                        lo=min(ya, yb),
                        hi=max(ya, yb),
                    )
                )

        if topology is None:
            return fallback("unsupported_topology")
        if not vertical:
            return fallback("legs_not_found")

        if topology == "pole":
            measured = self._measure_pole(
                vertical,
                horizontal,
                gray,
                x0,
                y0,
                x1,
                y1,
                left,
                top,
                right,
                bottom,
                bw,
                bh,
            )
        else:
            measured = self._measure_portal(
                vertical,
                horizontal,
                gray,
                x0,
                y0,
                x1,
                y1,
                left,
                top,
                right,
                bottom,
                bw,
                bh,
            )
        if isinstance(measured, str):
            return fallback(measured)
        new_left, new_top, new_right, new_bottom = measured

        # ---------------- Validasi terhadap bbox kasar ----------------
        if topology == "pole":
            max_dx = cfg.pole_max_side_shift_ratio * bw
            min_width_ratio = cfg.pole_min_width_ratio
        else:
            max_dx = cfg.max_side_shift_ratio * bw
            min_width_ratio = cfg.min_size_ratio
        max_dy = cfg.max_side_shift_ratio * bh
        if (
            abs(new_left - left) > max_dx
            or abs(new_right - right) > max_dx
            or abs(new_top - top) > max_dy
            or abs(new_bottom - bottom) > max_dy
        ):
            return fallback("validation_shift")
        if new_right <= new_left or new_bottom <= new_top:
            return fallback("validation_order")
        new_w = new_right - new_left
        new_h = new_bottom - new_top
        width_ratio = new_w / bw
        height_ratio = new_h / bh
        if not (
            min_width_ratio <= width_ratio <= cfg.max_size_ratio
            and cfg.min_size_ratio <= height_ratio <= cfg.max_size_ratio
        ):
            return fallback("validation_size")

        nx = int(round(new_left))
        ny = int(round(new_top))
        nx2 = int(round(new_right))
        ny2 = int(round(new_bottom))
        nx = max(0, min(nx, frame_w - 1))
        ny = max(0, min(ny, frame_h - 1))
        nx2 = max(nx + 1, min(nx2, frame_w))
        ny2 = max(ny + 1, min(ny2, frame_h))
        refined = (nx, ny, nx2 - nx, ny2 - ny)

        self._ok_count += 1
        self._last_reason = "ok"
        return EdgeRefineResult(bbox=refined, applied=True, reason="ok")

    @staticmethod
    def _pick_leg(
        vertical: list[_Line],
        band_lo: float,
        band_hi: float,
        cluster_tol: float,
        max_leg_width: float,
        min_coverage: float,
        *,
        is_left: bool,
    ) -> _Leg | None:
        """Pilih tepi luar kaki dari klaster garis yang cukup panjang.

        Kaki logam biasanya menghasilkan beberapa garis sejajar (tepi luar,
        highlight, tepi dalam). Klaster dibentuk dengan toleransi sempit agar
        tepi luar dan tepi dalam tidak tercampur; klaster terluar yang punya
        dukungan vertikal cukup dipilih, lalu lebar kaki diperkirakan dari
        garis-garis di sisi dalamnya untuk menentukan strip pencarian kaki.
        """
        candidates = sorted(
            (line for line in vertical if band_lo <= line.mid <= band_hi),
            key=lambda line: line.mid,
        )
        if not candidates:
            return None

        clusters: list[list[_Line]] = []
        for line in candidates:
            if clusters and line.mid - clusters[-1][-1].mid <= cluster_tol:
                clusters[-1].append(line)
            else:
                clusters.append([line])

        valid = [group for group in clusters if _interval_coverage(group) >= min_coverage]
        if not valid:
            return None

        if is_left:
            chosen = min(valid, key=lambda group: min(line.lo for line in group))
            outer = min(line.lo for line in chosen)
            inward = [
                line
                for line in candidates
                if outer - 0.5 <= line.lo and line.hi <= outer + max_leg_width
            ]
            inner = max((line.hi for line in inward), default=outer)
            if inner - outer < 1.0:
                inner = outer + 0.6 * max_leg_width
        else:
            chosen = max(valid, key=lambda group: max(line.hi for line in group))
            outer = max(line.hi for line in chosen)
            inward = [
                line
                for line in candidates
                if outer + 0.5 >= line.hi and line.lo >= outer - max_leg_width
            ]
            inner = min((line.lo for line in inward), default=outer)
            if outer - inner < 1.0:
                inner = outer - 0.6 * max_leg_width

        # y_max hanya dari garis yang benar-benar vertikal; garis kaki yang
        # miring (mis. bayangan/alas) jangan sampai menarik batas bawah.
        leg_lines = [
            line
            for line in chosen + inward
            if EdgeBBoxRefiner._tilt_from_vertical(line) <= EdgeBBoxRefiner._FOOT_YMAX_TILT_DEG
        ]
        if not leg_lines:
            leg_lines = chosen
        y_max = max(line.b for line in leg_lines)
        return _Leg(outer=outer, inner=inner, y_max=y_max)

    @staticmethod
    def _tilt_from_vertical(line: _Line) -> float:
        if line.b <= line.a:
            return 90.0
        return abs(math.degrees(math.atan2(line.hi - line.lo, line.b - line.a)))

    def _measure_portal(
        self,
        vertical: list[_Line],
        horizontal: list[_Line],
        gray: np.ndarray,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        left: int,
        top: int,
        right: int,
        bottom: int,
        bw: int,
        bh: int,
    ) -> tuple[float, float, float, float] | str:
        cfg = self._config
        edge_cluster_tol = max(4.0, 0.02 * bw)
        max_leg_width = self._MAX_LEG_WIDTH * bw
        min_coverage = cfg.min_vertical_coverage_ratio * bh
        coarse_bottom = float(bottom)
        left_leg = self._pick_leg(
            vertical,
            left - self._LEFT_OUTWARD * bw,
            left + self._LEFT_INWARD * bw,
            edge_cluster_tol,
            max_leg_width,
            min_coverage,
            is_left=True,
        )
        right_leg = self._pick_leg(
            vertical,
            right - self._RIGHT_INWARD * bw,
            right + self._RIGHT_OUTWARD * bw,
            edge_cluster_tol,
            max_leg_width,
            min_coverage,
            is_left=False,
        )
        if left_leg is None or right_leg is None:
            return "legs_not_found"

        new_left = left_leg.outer
        new_right = right_leg.outer
        if new_right - new_left <= 0.0:
            return "legs_not_found"

        top_bar = self._find_top_bar(
            horizontal,
            new_left,
            new_right,
            top,
            bh,
            cfg.min_top_bar_span_ratio,
        )
        if top_bar is None:
            return "top_bar_not_found"
        new_top = top_bar
        new_bottom = self._find_bottom(
            gray,
            x0,
            y0,
            x1,
            y1,
            left_leg,
            right_leg,
            coarse_bottom,
            bh,
        )
        return new_left, new_top, new_right, new_bottom

    def _measure_pole(
        self,
        vertical: list[_Line],
        horizontal: list[_Line],
        gray: np.ndarray,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        left: int,
        top: int,
        right: int,
        bottom: int,
        bw: int,
        bh: int,
    ) -> tuple[float, float, float, float] | str:
        cfg = self._config
        edge_cluster_tol = max(4.0, 0.02 * bw)
        min_coverage = cfg.min_vertical_coverage_ratio * bh
        max_shift = cfg.pole_max_side_shift_ratio * bw
        left_group = self._pole_edge(
            vertical,
            left - self._LEFT_OUTWARD * bw,
            left + max_shift,
            edge_cluster_tol,
            min_coverage,
            is_left=True,
        )
        right_group = self._pole_edge(
            vertical,
            right - max_shift,
            right + self._RIGHT_OUTWARD * bw,
            edge_cluster_tol,
            min_coverage,
            is_left=False,
        )
        if left_group is None or right_group is None:
            return "legs_not_found"

        new_left = min(line.lo for line in left_group)
        new_right = max(line.hi for line in right_group)
        if new_right - new_left <= 0.0:
            return "legs_not_found"

        # Topi tiang: palang horizontal pendek selebar tiang yang posisinya
        # konsisten dengan ujung atas garis vertikal. Kalau tidak ketemu,
        # sisi atas dibiarkan memakai bbox YOLO (aman untuk jarak, karena
        # jarak hanya bergantung pada sisi bawah).
        group = left_group + right_group
        near_vertical = [
            line
            for line in group
            if EdgeBBoxRefiner._tilt_from_vertical(line)
            <= EdgeBBoxRefiner._FOOT_YMAX_TILT_DEG
        ]
        edge_lines = near_vertical or group
        vertical_top = min(line.a for line in edge_lines)
        top_cap = self._find_pole_top(
            horizontal,
            new_left,
            new_right,
            top,
            bh,
            vertical_top=vertical_top,
        )
        new_top = float(top) if top_cap is None else top_cap

        y_max = max(line.b for line in edge_lines)
        new_bottom = self._find_pole_bottom(
            gray,
            x0,
            y0,
            x1,
            y1,
            new_left,
            new_right,
            y_max,
            float(bottom),
            bh,
        )
        return new_left, new_top, new_right, new_bottom

    @staticmethod
    def _pole_edge(
        vertical: list[_Line],
        band_lo: float,
        band_hi: float,
        cluster_tol: float,
        min_coverage: float,
        *,
        is_left: bool,
    ) -> list[_Line] | None:
        """Pilih klaster garis vertikal terluar yang cukup panjang."""
        candidates = sorted(
            (line for line in vertical if band_lo <= line.mid <= band_hi),
            key=lambda line: line.mid,
        )
        if not candidates:
            return None
        clusters: list[list[_Line]] = []
        for line in candidates:
            if clusters and line.mid - clusters[-1][-1].mid <= cluster_tol:
                clusters[-1].append(line)
            else:
                clusters.append([line])
        valid = [group for group in clusters if _interval_coverage(group) >= min_coverage]
        if not valid:
            return None
        if is_left:
            return min(valid, key=lambda group: min(line.lo for line in group))
        return max(valid, key=lambda group: max(line.hi for line in group))

    def _find_pole_top(
        self,
        horizontal: list[_Line],
        new_left: float,
        new_right: float,
        coarse_top: float,
        bh: float,
        *,
        vertical_top: float | None = None,
    ) -> float | None:
        if not horizontal:
            return None
        cfg = self._config
        width = new_right - new_left
        if width <= 0.0:
            return None
        tol = max(2.0, 0.10 * width)
        y_lo = coarse_top - self._TOP_OUTWARD * bh
        y_hi = coarse_top + cfg.max_side_shift_ratio * bh
        candidates = [
            line
            for line in horizontal
            if line.hi >= y_lo
            and line.lo <= y_hi
            and line.a >= new_left - tol
            and line.b <= new_right + tol
        ]
        if vertical_top is not None:
            tol_y = max(3.0, 0.02 * bh)
            candidates = [
                line
                for line in candidates
                if abs(line.mid - vertical_top) <= tol_y
            ]
        if not candidates:
            return None
        candidates.sort(key=lambda line: line.mid)
        cluster_gap = max(3.0, 0.03 * bh)
        clusters: list[list[_Line]] = []
        for line in candidates:
            if clusters and line.mid - clusters[-1][-1].mid <= cluster_gap:
                clusters[-1].append(line)
            else:
                clusters.append([line])
        min_total = cfg.min_top_bar_span_ratio * width
        for cluster in clusters:
            if _interval_coverage(cluster) >= min_total:
                return min(line.lo for line in cluster)
        return None

    def _find_pole_bottom(
        self,
        gray: np.ndarray,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        new_left: float,
        new_right: float,
        y_max: float,
        coarse_bottom: float,
        bh: float,
    ) -> float:
        """Cari kontak tiang-lantai dari gradien horizontal terkuat.

        Sisi bawah hanya dipakai bila lebih ketat dari bbox YOLO (tidak pernah
        memanjang melewati bbox YOLO), karena nilai ini langsung memengaruhi
        `distance_m`.
        """
        xs = max(x0, int(round(new_left)))
        xe = min(x1, int(round(new_right)) + 1)
        search_top = max(y0, int(round(y_max - 5.0)))
        search_bottom = min(y1, int(round(coarse_bottom + 0.03 * bh)))
        if xe <= xs or search_bottom <= search_top:
            return coarse_bottom
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        sobel = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
        strip = np.abs(
            sobel[
                search_top - y0 : search_bottom - y0,
                xs - x0 : xe - x0,
            ]
        ).mean(axis=1)
        if strip.size == 0:
            return coarse_bottom
        peak = int(np.argmax(strip))
        if float(strip[peak]) < 8.0:
            return coarse_bottom
        return min(float(search_top + peak), coarse_bottom)

    def _find_top_bar(
        self,
        horizontal: list[_Line],
        new_left: float,
        new_right: float,
        coarse_top: float,
        bh: float,
        min_span_ratio: float,
    ) -> float | None:
        if not horizontal:
            return None
        span = new_right - new_left
        tol = self._TOP_SPAN_TOLERANCE * span
        y_lo = coarse_top - self._TOP_OUTWARD * bh
        y_hi = coarse_top + self._TOP_INWARD * bh
        candidates = [
            line
            for line in horizontal
            if line.hi >= y_lo
            and line.lo <= y_hi
            and line.a >= new_left - tol
            and line.b <= new_right + tol
        ]
        if not candidates:
            return None
        candidates.sort(key=lambda line: line.mid)
        cluster_gap = max(4.0, 0.03 * bh)
        clusters: list[list[_Line]] = []
        for line in candidates:
            if clusters and line.mid - clusters[-1][-1].mid <= cluster_gap:
                clusters[-1].append(line)
            else:
                clusters.append([line])
        min_total = min_span_ratio * span
        for cluster in clusters:
            coverage = _interval_coverage(cluster)
            if coverage >= min_total:
                return min(line.lo for line in cluster)
        return None

    def _find_bottom(
        self,
        gray: np.ndarray,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        left_leg: _Leg,
        right_leg: _Leg,
        coarse_bottom: float,
        bh: float,
    ) -> float:
        """Perkiraan batas bawah kaki: ujung garis vertikal + gradien horizontal
        terkuat di strip sempit sekitar masing-masing kaki (hindari refleksi jauh).
        """
        candidates = [left_leg.y_max, right_leg.y_max]
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        sobel = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
        for leg in (left_leg, right_leg):
            foot = self._foot_bottom(
                sobel,
                x0,
                y0,
                x1,
                y1,
                leg,
                coarse_bottom,
                bh,
            )
            if foot is not None:
                candidates.append(foot)
        # Tujuan refinement adalah memperketat bbox; sisi bawah juga dipakai
        # untuk estimasi jarak, jadi jangan sampai memanjang melewati bbox YOLO.
        return min(max(candidates), coarse_bottom)

    @staticmethod
    def _foot_bottom(
        sobel: np.ndarray,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        leg: _Leg,
        coarse_bottom: float,
        bh: float,
    ) -> float | None:
        center = (leg.outer + leg.inner) / 2.0
        half = max(4.0, abs(leg.inner - leg.outer) / 2.0)
        xs = max(x0, int(round(center - half)))
        xe = min(x1, int(round(center + half)) + 1)
        if xe <= xs:
            return None
        cx0 = xs - x0
        cx1 = xe - x0
        search_top = max(y0, int(round(leg.y_max - 5.0)))
        search_bottom = min(y1, int(round(coarse_bottom + 0.03 * bh)))
        if search_bottom <= search_top:
            return None
        ry0 = search_top - y0
        ry1 = search_bottom - y0
        strip = np.abs(sobel[ry0:ry1, cx0:cx1]).mean(axis=1)
        if strip.size == 0:
            return None
        max_strength = float(strip.max())
        if max_strength <= 0.0:
            return None
        threshold = max(8.0, 0.35 * max_strength)
        idx = np.flatnonzero(strip >= threshold)
        if idx.size == 0:
            return None
        return float(y0 + ry0 + int(idx[-1]))


class EdgeRefinementSmoother:
    """EMA per sisi bbox refined antar-frame, dengan reset otomatis.

    Hanya dipanggil untuk bbox yang berhasil di-refine. Kalau IoU dengan state
    sebelumnya di bawah `min_iou` (objek lompat / track baru) atau state sudah
    kedaluwarsa, smoothing dimulai ulang dari bbox baru.
    """

    def __init__(
        self,
        alpha: float = 0.4,
        min_iou: float = 0.3,
        max_age_s: float = 1.0,
        max_side_jump_ratio: float = 0.2,
    ) -> None:
        self._alpha = min(1.0, max(0.0, float(alpha)))
        self._min_iou = min(1.0, max(0.0, float(min_iou)))
        self._max_age_s = max(0.0, float(max_age_s))
        self._max_side_jump_ratio = max(0.0, float(max_side_jump_ratio))
        self._states: list[_SmoothState] = []

    def reset(self) -> None:
        self._states.clear()

    def update(
        self,
        class_name: str,
        bbox: tuple[int, int, int, int],
        now: float | None = None,
    ) -> tuple[int, int, int, int]:
        now = time.monotonic() if now is None else float(now)
        if self._max_age_s > 0.0:
            self._states = [
                state
                for state in self._states
                if now - state.last_seen <= self._max_age_s
            ]
        x, y, w, h = (int(v) for v in bbox)
        edges = (float(x), float(y), float(x + w), float(y + h))

        best: _SmoothState | None = None
        best_iou = 0.0
        for state in self._states:
            if state.class_name != class_name:
                continue
            iou = _box_iou_edges(
                (state.left, state.top, state.right, state.bottom), edges
            )
            if iou < self._min_iou or iou <= best_iou:
                continue
            state_edges = (state.left, state.top, state.right, state.bottom)
            state_w = max(1.0, state.right - state.left)
            state_h = max(1.0, state.bottom - state.top)
            limits = (
                self._max_side_jump_ratio * state_w,
                self._max_side_jump_ratio * state_h,
                self._max_side_jump_ratio * state_w,
                self._max_side_jump_ratio * state_h,
            )
            if any(
                abs(new_edge - old_edge) > limit
                for new_edge, old_edge, limit in zip(edges, state_edges, limits)
            ):
                continue
            best_iou = iou
            best = state

        a = self._alpha
        if best is None or best_iou < self._min_iou:
            new_edges = edges
            self._states.append(
                _SmoothState(
                    class_name=class_name,
                    left=edges[0],
                    top=edges[1],
                    right=edges[2],
                    bottom=edges[3],
                    last_seen=now,
                )
            )
        elif a >= 0.999:
            best.left, best.top, best.right, best.bottom = edges
            best.last_seen = now
            new_edges = edges
        else:
            best.left = a * edges[0] + (1.0 - a) * best.left
            best.top = a * edges[1] + (1.0 - a) * best.top
            best.right = a * edges[2] + (1.0 - a) * best.right
            best.bottom = a * edges[3] + (1.0 - a) * best.bottom
            best.last_seen = now
            new_edges = (best.left, best.top, best.right, best.bottom)

        nx = int(round(new_edges[0]))
        ny = int(round(new_edges[1]))
        nx2 = int(round(new_edges[2]))
        ny2 = int(round(new_edges[3]))
        return (nx, ny, max(1, nx2 - nx), max(1, ny2 - ny))
