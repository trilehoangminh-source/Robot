# -*- coding: utf-8 -*-
"""
Module vẽ 3 bộ đồ thị phân tích chuyển động & xuất CSV quỹ đạo (thuần PyQt5 + numpy, KHÔNG cần matplotlib!):
  1. JointPlotsWidget: 3 đồ thị xếp dọc Position (deg), Velocity (deg/s), Acceleration (deg/s²) cho J1, J2, J3
     + hỗ trợ vẽ chồng đường nét đứt telemetry JOINT_STATE (0x90) thực tế từ STM32 (góc q & vận tốc dq)!
  2. TcpPlotsWidget:   3 đồ thị xếp dọc Position X,Y,Z (mm), TCP Speed (mm/s), TCP Acceleration (mm/s²).
  3. TcpPath3DWidget:  Đồ thị quỹ đạo 3D tương tác (xoay chuột) so sánh đường đi thực của TCP vs đường thẳng A->B!
  4. export_analysis_csv() & export_uart_v1_csv() (chuẩn UART Protocol V1.0 kèm manifest.json).
"""

import csv
import json
import math
import os
from typing import List, Optional, Tuple
import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QBrush
from PyQt5.QtWidgets import QWidget

from robot_model.kinematics import TrajectoryData


def _nice_ticks(vmin: float, vmax: float, count: int = 5) -> Tuple[float, float, List[float]]:
    """Tạo các vạch chia trục đẹp, tròn số."""
    if not (math.isfinite(vmin) and math.isfinite(vmax)):
        return -1.0, 1.0, [-1.0, 0.0, 1.0]
    span = vmax - vmin
    if span < 1e-6:
        pad = max(1.0, abs(vmin) * 0.15 + 1.0)
        vmin -= pad
        vmax += pad
        span = vmax - vmin
    else:
        pad = span * 0.08
        vmin -= pad
        vmax += pad
        span = vmax - vmin

    raw_step = span / max(2, count - 1)
    mag = 10.0 ** math.floor(math.log10(raw_step))
    norm = raw_step / mag
    if norm <= 1.5:
        step = 1.0 * mag
    elif norm <= 3.0:
        step = 2.0 * mag
    elif norm <= 7.0:
        step = 5.0 * mag
    else:
        step = 10.0 * mag

    lo = math.floor(vmin / step) * step
    hi = math.ceil(vmax / step) * step
    ticks = []
    cur = lo
    while cur <= hi + step * 0.01 and len(ticks) < 12:
        ticks.append(0.0 if abs(cur) < 1e-9 else cur)
        cur += step
    return lo, hi, ticks


class _MultiPanelChartWidget(QWidget):
    """Widget nền vẽ 3 đồ thị xếp dọc theo trục thời gian t (s) với con trỏ thời gian thực & legend gọn đẹp."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 320)
        self.time_s: Optional[np.ndarray] = None
        # Mỗi panel: dict(ylabel, series=[(name, y_arr, QColor, dashed_bool), ...], overlay_pts=[(t_arr, y_arr, QColor), ...])
        self.panels: List[dict] = []
        self.cursor_t: Optional[float] = None
        self.empty_text: str = "Chưa có quỹ đạo — hãy chạy IK (Cartesian hoặc Joint-space) ở Tab 1 để xem đồ thị!"

    def set_cursor_time(self, t_s: Optional[float]):
        self.cursor_t = t_s
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor(255, 255, 255))

        if self.time_s is None or len(self.time_s) < 2 or not self.panels:
            painter.setPen(QColor(71, 85, 105))
            painter.setFont(QFont("Segoe UI", 10))
            painter.drawText(self.rect().adjusted(20, 20, -20, -20), Qt.AlignCenter | Qt.TextWordWrap, self.empty_text)
            return

        W, H = self.width(), self.height()
        n_p = len(self.panels)
        left_m = 62
        right_m = 16
        top_m = 10
        bot_m = 34
        gap_y = 12
        avail_h = max(90, H - top_m - bot_m - gap_y * (n_p - 1))
        ph = avail_h / n_p

        t_arr = self.time_s
        t_min, t_max = float(t_arr[0]), max(float(t_arr[-1]), float(t_arr[0]) + 1e-3)
        _, _, t_ticks = _nice_ticks(t_min, t_max, count=6)
        t_ticks = [tv for tv in t_ticks if t_min - 1e-6 <= tv <= t_max + 1e-6]
        if not t_ticks:
            t_ticks = [t_min, 0.5 * (t_min + t_max), t_max]

        f_tick = QFont("Consolas", 8)
        f_lbl = QFont("Segoe UI", 8, QFont.Bold)
        f_leg = QFont("Segoe UI", 8, QFont.Bold)

        for pi, panel in enumerate(self.panels):
            y0 = top_m + pi * (ph + gap_y)
            y1 = y0 + ph
            x0, x1 = float(left_m), float(W - right_m)
            pw = max(20.0, x1 - x0)

            # Khung nền đồ thị trắng sạch
            painter.setPen(QPen(QColor(148, 163, 184), 1.0))
            painter.setBrush(QBrush(QColor(255, 255, 255)))
            painter.drawRect(QRectF(x0, y0, pw, ph))

            # Tìm min/max Y toàn bộ đường trong panel
            vals = []
            for _, arr, _, _ in panel["series"]:
                if arr is not None and len(arr) > 0:
                    vals.append(float(np.min(arr)))
                    vals.append(float(np.max(arr)))
            for t_ov, y_ov, _ in panel.get("overlays", []):
                if y_ov is not None and len(y_ov) > 0:
                    vals.append(float(np.min(y_ov)))
                    vals.append(float(np.max(y_ov)))
            ymin, ymax, yticks = _nice_ticks(min(vals) if vals else -1.0, max(vals) if vals else 1.0, count=5)

            def map_pt(tv: float, yv: float) -> QPointF:
                sx = x0 + ((tv - t_min) / (t_max - t_min)) * pw
                sy = y1 - ((yv - ymin) / max(ymax - ymin, 1e-9)) * ph
                return QPointF(sx, sy)

            # Lưới ngang & nhãn Y
            painter.setFont(f_tick)
            for yv in yticks:
                if yv < ymin - 1e-6 or yv > ymax + 1e-6:
                    continue
                gy = map_pt(t_min, yv).y()
                is_zero = abs(yv) < 1e-7
                painter.setPen(QPen(QColor(148, 163, 184) if is_zero else QColor(226, 232, 240), 1.2 if is_zero else 1.0))
                painter.drawLine(QPointF(x0, gy), QPointF(x1, gy))
                painter.setPen(QColor(51, 65, 85))
                txt = f"{yv:.0f}" if abs(yv) >= 10 or abs(yv) < 1e-6 else f"{yv:.1f}"
                painter.drawText(QRectF(2, gy - 8, left_m - 6, 16), Qt.AlignRight | Qt.AlignVCenter, txt)

            # Lưới dọc & nhãn thời gian X (chỉ ghi số ở panel cuối)
            for tv in t_ticks:
                gx = map_pt(tv, ymin).x()
                painter.setPen(QPen(QColor(226, 232, 240), 1.0))
                painter.drawLine(QPointF(gx, y0), QPointF(gx, y1))
                if pi == n_p - 1:
                    painter.setPen(QColor(51, 65, 85))
                    painter.drawText(QRectF(gx - 22, y1 + 3, 44, 16), Qt.AlignCenter, f"{tv:.2f}")

            # Tiêu đề trục Y (nằm gọn góc trên trái trong khung)
            painter.setFont(f_lbl)
            painter.setPen(QColor(15, 23, 42))
            painter.drawText(QPointF(x0 + 6, y0 + 13), panel["ylabel"])

            # Vẽ các đường dữ liệu chính
            for _, y_arr, col, dashed in panel["series"]:
                if y_arr is None or len(y_arr) < 2:
                    continue
                pen = QPen(col, 2.2, Qt.DashLine if dashed else Qt.SolidLine)
                painter.setPen(pen)
                prev = map_pt(float(t_arr[0]), float(y_arr[0]))
                for k in range(1, len(t_arr)):
                    cur = map_pt(float(t_arr[k]), float(y_arr[k]))
                    painter.drawLine(prev, cur)
                    prev = cur

            # Vẽ chồng mẫu Encoder thực tế từ STM32 (đường nét đứt + chấm tròn)
            for t_ov, y_ov, col in panel.get("overlays", []):
                if t_ov is None or len(t_ov) == 0:
                    continue
                painter.setPen(QPen(col, 1.8, Qt.DotLine))
                prev = None
                for tk, yk in zip(t_ov, y_ov):
                    if t_min - 1e-6 <= tk <= t_max + 1e-6:
                        cur = map_pt(float(tk), float(yk))
                        if prev is not None:
                            painter.drawLine(prev, cur)
                        painter.setBrush(QBrush(col))
                        painter.drawEllipse(cur, 2.6, 2.6)
                        prev = cur

            # Con trỏ thời gian đang chạy thực tế
            if self.cursor_t is not None and t_min <= self.cursor_t <= t_max:
                cx = map_pt(self.cursor_t, ymin).x()
                painter.setPen(QPen(QColor(234, 88, 12, 220), 1.8))
                painter.drawLine(QPointF(cx, y0), QPointF(cx, y1))

            # Chú thích Legend góc trên phải của từng panel
            leg_items = [(nm, col, dashed) for nm, _, col, dashed in panel["series"]]
            if panel.get("overlay_legend"):
                leg_items.append((panel["overlay_legend"], QColor(180, 83, 9), True))
            painter.setFont(f_leg)
            lx = x1 - 8
            for nm, col, dashed in reversed(leg_items):
                tw = painter.fontMetrics().horizontalAdvance(nm)
                lx -= (tw + 24)
                if lx < x0 + 130:
                    break
                painter.setPen(QPen(col, 2.2, Qt.DashLine if dashed else Qt.SolidLine))
                painter.drawLine(QPointF(lx, y0 + 10), QPointF(lx + 14, y0 + 10))
                painter.setPen(col)
                painter.drawText(QPointF(lx + 18, y0 + 14), nm)

        # Nhãn trục thời gian chung ở đáy
        painter.setFont(f_lbl)
        painter.setPen(QColor(51, 65, 85))
        painter.drawText(QRectF(left_m, H - 15, W - left_m - right_m, 15), Qt.AlignCenter, "Thời gian t (giây)")


class JointPlotsWidget(_MultiPanelChartWidget):
    """Tab đồ thị Joints: Vị trí (°) & Vận tốc (°/s) + chồng telemetry JOINT_STATE (0x90) thực tế từ STM32, Gia tốc (°/s²)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._traj: Optional[TrajectoryData] = None
        self._enc_t: List[float] = []
        self._enc_q: List[Tuple[float, float, float]] = []
        self._enc_dq: List[Tuple[float, float, float]] = []

    def set_trajectory(self, traj: Optional[TrajectoryData], clear_encoder: bool = True):
        self._traj = traj
        if clear_encoder:
            self._enc_t.clear()
            self._enc_q.clear()
            self._enc_dq.clear()
        self._rebuild_panels()

    def add_encoder_sample(
        self,
        t_s: float,
        q1: float,
        q2: float,
        q3: float,
        dq1: Optional[float] = None,
        dq2: Optional[float] = None,
        dq3: Optional[float] = None,
    ):
        self._enc_t.append(float(t_s))
        self._enc_q.append((float(q1), float(q2), float(q3)))
        if dq1 is not None and dq2 is not None and dq3 is not None:
            self._enc_dq.append((float(dq1), float(dq2), float(dq3)))
        else:
            self._enc_dq.append((0.0, 0.0, 0.0))
        if len(self._enc_t) > 600:
            self._enc_t.pop(0)
            self._enc_q.pop(0)
            self._enc_dq.pop(0)
        self._rebuild_panels()

    def clear_encoder(self):
        self._enc_t.clear()
        self._enc_q.clear()
        self._enc_dq.clear()
        self._rebuild_panels()

    def _rebuild_panels(self):
        if self._traj is None:
            self.time_s = None
            self.panels = []
            self.update()
            return

        t = self._traj
        self.time_s = t.time_s
        c1, c2, c3 = QColor(2, 132, 199), QColor(234, 88, 12), QColor(22, 163, 74)

        overlays_q = []
        overlays_dq = []
        ov_leg = None
        if self._enc_t:
            et = np.array(self._enc_t, dtype=float)
            eq = np.array(self._enc_q, dtype=float)
            edq = np.array(self._enc_dq, dtype=float)
            overlays_q = [
                (et, eq[:, 0], QColor(3, 105, 161)),
                (et, eq[:, 1], QColor(194, 65, 12)),
                (et, eq[:, 2], QColor(21, 128, 61)),
            ]
            if np.any(np.abs(edq) > 1e-4):
                overlays_dq = [
                    (et, edq[:, 0], QColor(3, 105, 161)),
                    (et, edq[:, 1], QColor(194, 65, 12)),
                    (et, edq[:, 2], QColor(21, 128, 61)),
                ]
            ov_leg = f"JOINT_STATE ({len(self._enc_t)})"

        self.panels = [
            {
                "ylabel": "Góc khớp — Position (deg)",
                "series": [
                    ("J1", t.q_deg[:, 0], c1, False),
                    ("J2", t.q_deg[:, 1], c2, False),
                    ("J3", t.q_deg[:, 2], c3, False),
                ],
                "overlays": overlays_q,
                "overlay_legend": ov_leg,
            },
            {
                "ylabel": "Tốc độ khớp — Velocity (deg/s)",
                "series": [
                    ("J1̇", t.qd_deg_s[:, 0], c1, False),
                    ("J2̇", t.qd_deg_s[:, 1], c2, False),
                    ("J3̇", t.qd_deg_s[:, 2], c3, False),
                ],
                "overlays": overlays_dq,
            },
            {
                "ylabel": "Gia tốc khớp — Acceleration (deg/s²)",
                "series": [
                    ("J1̈", t.qdd_deg_s2[:, 0], c1, False),
                    ("J2̈", t.qdd_deg_s2[:, 1], c2, False),
                    ("J3̈", t.qdd_deg_s2[:, 2], c3, False),
                ],
            },
        ]
        self.update()


class TcpPlotsWidget(_MultiPanelChartWidget):
    """Tab đồ thị TCP: Tọa độ X, Y, Z (mm), Vận tốc TCP (mm/s), Gia tốc TCP (mm/s²)."""

    def set_trajectory(self, traj: Optional[TrajectoryData]):
        if traj is None:
            self.time_s = None
            self.panels = []
            self.update()
            return

        self.time_s = traj.time_s
        self.panels = [
            {
                "ylabel": "Tọa độ Đầu công tác — TCP Position (mm)",
                "series": [
                    ("X", traj.tcp_mm[:, 0], QColor(220, 38, 38), False),
                    ("Y", traj.tcp_mm[:, 1], QColor(217, 119, 6), False),
                    ("Z", traj.tcp_mm[:, 2], QColor(22, 163, 74), False),
                ],
            },
            {
                "ylabel": "Tốc độ Đầu công tác — TCP Speed (mm/s)",
                "series": [
                    ("v_TCP", traj.tcp_speed_mm_s, QColor(2, 132, 199), False),
                ],
            },
            {
                "ylabel": "Gia tốc Đầu công tác — TCP Accel (mm/s²)",
                "series": [
                    ("a_TCP", traj.tcp_accel_mm_s2, QColor(124, 58, 237), False),
                ],
            },
        ]
        self.update()


class TcpPath3DWidget(QWidget):
    """Tab đồ thị 3D quỹ đạo đầu công tác TCP (xoay chuột trực tiếp, đối chiếu thực tế vs đường thẳng AB)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(360, 300)
        self._traj: Optional[TrajectoryData] = None
        self._cursor_idx: int = 0
        self.az_deg: float = -52.0
        self.el_deg: float = 24.0
        self._last_pos = None

    def set_trajectory(self, traj: Optional[TrajectoryData]):
        self._traj = traj
        self._cursor_idx = 0
        self.update()

    def set_cursor_index(self, idx: int):
        self._cursor_idx = max(0, int(idx))
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._last_pos = event.pos()

    def mouseMoveEvent(self, event):
        if self._last_pos is not None and (event.buttons() & Qt.LeftButton):
            dx = event.x() - self._last_pos.x()
            dy = event.y() - self._last_pos.y()
            self.az_deg = (self.az_deg - dx * 0.6) % 360.0
            self.el_deg = max(-80.0, min(85.0, self.el_deg + dy * 0.5))
            self._last_pos = event.pos()
            self.update()

    def mouseReleaseEvent(self, event):
        self._last_pos = None

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor(255, 255, 255))

        if self._traj is None or len(self._traj.tcp_mm) < 2:
            painter.setPen(QColor(71, 85, 105))
            painter.setFont(QFont("Segoe UI", 10))
            painter.drawText(
                self.rect().adjusted(20, 20, -20, -20),
                Qt.AlignCenter | Qt.TextWordWrap,
                "Chưa có quỹ đạo 3D — hãy chạy IK (Cartesian hoặc Joint-space) ở Tab 1 để xem đường bay TCP!",
            )
            return

        tr = self._traj
        pts = tr.tcp_mm
        ref = tr.tcp_ref_mm
        all_p = np.vstack([pts, ref])
        mn = all_p.min(axis=0)
        mx = all_p.max(axis=0)
        pad = np.maximum((mx - mn) * 0.18, 15.0)
        bmin = mn - pad
        bmax = mx + pad
        ctr = 0.5 * (bmin + bmax)
        span = max(float(np.max(bmax - bmin)), 40.0)

        az = math.radians(self.az_deg)
        el = math.radians(self.el_deg)
        cam_dir = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=float)
        right = np.cross(-cam_dir, np.array([0.0, 0.0, 1.0]))
        rn = np.linalg.norm(right)
        right = np.array([1.0, 0.0, 0.0]) if rn < 1e-6 else right / rn
        up = np.cross(right, -cam_dir)
        up /= np.linalg.norm(up)

        W, H = self.width(), self.height()
        scale = min(W - 65, H - 85) / (span * 1.12)
        cx, cy = W * 0.5, H * 0.56

        def P(v: np.ndarray) -> QPointF:
            rel = v - ctr
            return QPointF(cx + float(np.dot(rel, right)) * scale, cy - float(np.dot(rel, up)) * scale)

        # Vẽ khung hộp tọa độ 3D + nhãn trục X, Y, Z (mm)
        x0, y0, z0 = bmin
        x1, y1, z1 = bmax
        corners = [
            P(np.array([x0, y0, z0])), P(np.array([x1, y0, z0])),
            P(np.array([x1, y1, z0])), P(np.array([x0, y1, z0])),
            P(np.array([x0, y0, z1])), P(np.array([x1, y0, z1])),
            P(np.array([x1, y1, z1])), P(np.array([x0, y1, z1])),
        ]
        painter.setPen(QPen(QColor(148, 163, 184), 1.0, Qt.DotLine))
        for a, b in [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]:
            painter.drawLine(corners[a], corners[b])

        # 3 cạnh gốc có màu trục X, Y, Z + số đo min..max
        painter.setFont(QFont("Consolas", 8, QFont.Bold))
        for idx_end, col, lbl in [
            (1, QColor(220, 38, 38), f"X: {x0:.0f}..{x1:.0f} mm"),
            (3, QColor(217, 119, 6), f"Y: {y0:.0f}..{y1:.0f} mm"),
            (4, QColor(22, 163, 74), f"Z: {z0:.0f}..{z1:.0f} mm"),
        ]:
            painter.setPen(QPen(col, 2.0))
            painter.drawLine(corners[0], corners[idx_end])
            mid = QPointF(0.5 * (corners[0].x() + corners[idx_end].x()), 0.5 * (corners[0].y() + corners[idx_end].y()))
            painter.drawText(QPointF(mid.x() + 4, mid.y() - 3), lbl)

        # Đường thẳng tham chiếu A -> B (nét đứt xám đậm)
        painter.setPen(QPen(QColor(100, 116, 139, 195), 1.8, Qt.DashLine))
        painter.drawLine(P(ref[0]), P(ref[-1]))

        # Đường bay thực tế của đầu kẹp TCP (xanh dương đậm)
        painter.setPen(QPen(QColor(2, 132, 199), 3.0))
        prev = P(pts[0])
        for k in range(1, len(pts)):
            cur = P(pts[k])
            painter.drawLine(prev, cur)
            prev = cur

        # Chấm điểm A (Start - xanh lá), B (Goal - đỏ), và vị trí hiện tại (cam)
        pA = P(pts[0])
        pB = P(pts[-1])
        painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
        painter.setPen(QPen(QColor(255, 255, 255), 1.6))
        painter.setBrush(QBrush(QColor(22, 163, 74)))
        painter.drawEllipse(pA, 6.0, 6.0)
        painter.setPen(QColor(21, 128, 61))
        painter.drawText(QPointF(pA.x() + 8, pA.y() + 4), f"A Start ({pts[0,0]:.0f},{pts[0,1]:.0f},{pts[0,2]:.0f})")

        painter.setPen(QPen(QColor(255, 255, 255), 1.6))
        painter.setBrush(QBrush(QColor(220, 38, 38)))
        painter.drawEllipse(pB, 6.0, 6.0)
        painter.setPen(QColor(185, 28, 28))
        painter.drawText(QPointF(pB.x() + 8, pB.y() + 4), f"B Goal ({pts[-1,0]:.0f},{pts[-1,1]:.0f},{pts[-1,2]:.0f})")

        ci = min(self._cursor_idx, len(pts) - 1)
        pC = P(pts[ci])
        painter.setPen(QPen(QColor(15, 23, 42), 1.5))
        painter.setBrush(QBrush(QColor(245, 158, 11)))
        painter.drawEllipse(pC, 5.0, 5.0)

        # Tiêu đề & số liệu độ lệch góc trên
        mode_lbl = "CARTESIAN (Đường thẳng TCP — IK từng lúc)" if tr.mode == "cartesian" else "JOINT-SPACE (Nội suy khớp — Đường cong)"
        painter.setFont(QFont("Segoe UI", 9, QFont.Bold))
        painter.setPen(QColor(15, 23, 42))
        painter.drawText(12, 20, f"TCP Path 3D — {mode_lbl}")
        dev_col = QColor(21, 128, 61) if tr.max_line_dev_mm < 0.5 else QColor(180, 83, 9)
        painter.setFont(QFont("Consolas", 8, QFont.Bold))
        painter.setPen(dev_col)
        painter.drawText(12, 37, f"Độ lệch khỏi đường thẳng AB: {tr.max_line_dev_mm:.2f} mm  |  Kéo chuột trái để xoay 3D")


# =====================================================================
# XUẤT FILE CSV BÁO CÁO & FILE CSV STM32 (CHUẨN UART PROTOCOL V1.0)
# =====================================================================
def export_analysis_csv(traj: TrajectoryData, filepath: str) -> str:
    """Xuất toàn bộ bảng thời gian, góc/tốc độ/gia tốc 3 khớp và tọa độ/tốc độ/gia tốc TCP ra CSV."""
    os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
    with open(filepath, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow([
            "seq", "time_s",
            "J1_deg", "J2_deg", "J3_deg",
            "J1_vel_deg_s", "J2_vel_deg_s", "J3_vel_deg_s",
            "J1_acc_deg_s2", "J2_acc_deg_s2", "J3_acc_deg_s2",
            "TCP_X_mm", "TCP_Y_mm", "TCP_Z_mm",
            "TCP_speed_mm_s", "TCP_accel_mm_s2",
        ])
        for i in range(len(traj.time_s)):
            w.writerow([
                i,
                f"{traj.time_s[i]:.4f}",
                f"{traj.q_deg[i, 0]:.4f}", f"{traj.q_deg[i, 1]:.4f}", f"{traj.q_deg[i, 2]:.4f}",
                f"{traj.qd_deg_s[i, 0]:.4f}", f"{traj.qd_deg_s[i, 1]:.4f}", f"{traj.qd_deg_s[i, 2]:.4f}",
                f"{traj.qdd_deg_s2[i, 0]:.4f}", f"{traj.qdd_deg_s2[i, 1]:.4f}", f"{traj.qdd_deg_s2[i, 2]:.4f}",
                f"{traj.tcp_mm[i, 0]:.3f}", f"{traj.tcp_mm[i, 1]:.3f}", f"{traj.tcp_mm[i, 2]:.3f}",
                f"{traj.tcp_speed_mm_s[i]:.3f}", f"{traj.tcp_accel_mm_s2[i]:.3f}",
            ])
    return filepath


def export_uart_v1_csv(traj: TrajectoryData, filepath: str, traj_id: int = 1) -> Tuple[str, str]:
    """Xuất CSV quỹ đạo đúng chuẩn UART Protocol V1.0 (traj_id, index, time_ms, q1_rad, q2_rad, q3_rad) + manifest JSON."""
    os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
    # Giới hạn tối đa 128 waypoint theo đặc tả UART Protocol V1.0
    n_total = len(traj.time_s)
    idxs = np.linspace(0, n_total - 1, min(n_total, 128), dtype=int) if n_total > 128 else np.arange(n_total)
    t0 = float(traj.time_s[idxs[0]])

    with open(filepath, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["traj_id", "index", "time_ms", "q1_rad", "q2_rad", "q3_rad", "q1_deg", "q2_deg", "q3_deg"])
        prev_ms = -1
        for k, i in enumerate(idxs):
            t_ms = 0 if k == 0 else max(prev_ms + 1, int(round((float(traj.time_s[i]) - t0) * 1000.0)))
            prev_ms = t_ms
            q1d, q2d, q3d = float(traj.q_deg[i, 0]), float(traj.q_deg[i, 1]), float(traj.q_deg[i, 2])
            w.writerow([
                traj_id, k, t_ms,
                f"{math.radians(q1d):.6f}", f"{math.radians(q2d):.6f}", f"{math.radians(q3d):.6f}",
                f"{q1d:.3f}", f"{q2d:.3f}", f"{q3d:.3f}",
            ])

    manifest_path = os.path.splitext(filepath)[0] + ".manifest.json"
    manifest = {
        "protocol": "UART_V1.0",
        "uart_config": "115200 bps, 8N1, full duplex, no flow control",
        "frame_format": "AA 55 | VER(0x01) | ID | SEQ | LEN | PAYLOAD(LE) | CRC16-CCITT-FALSE(LE)",
        "trajectory_point_struct": "<HHI3f (traj_id, index, time_ms, q1_rad, q2_rad, q3_rad)",
        "mode": traj.mode,
        "profile": traj.profile,
        "traj_id": traj_id,
        "point_count": int(len(idxs)),
        "max_waypoints_limit": 128,
        "duration_s": round(float(traj.duration_s), 4),
        "max_joint_vel_deg_s": [round(x, 2) for x in traj.max_qd_deg_s],
        "max_joint_acc_deg_s2": [round(x, 2) for x in traj.max_qdd_deg_s2],
        "max_tcp_speed_mm_s": round(float(traj.max_tcp_speed_mm_s), 2),
        "max_line_deviation_mm": round(float(traj.max_line_dev_mm), 3),
        "min_clearance_mm": round(float(traj.min_clearance_mm), 2),
    }
    with open(manifest_path, "w", encoding="utf-8") as mf:
        json.dump(manifest, mf, indent=2, ensure_ascii=False)
    return filepath, manifest_path


# Alias giữ tương thích
export_usb_cdc_csv = export_uart_v1_csv
