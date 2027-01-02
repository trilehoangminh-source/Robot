# -*- coding: utf-8 -*-
"""
Widget mô phỏng 3D tương tác dành riêng cho robot 3-DOF SPG30E (hologram94).
Hiển thị đầy đủ:
  - Mô hình CAD 3D solid từ 9 file STL chính chủ — tự động căn khớp theo CẢ 2 chuẩn DH:
      + Chuẩn STL Thực / ABC1 (mặc định): gốc O0 mặt bàn (z=0), d1=160, a2=100, a3=156.5 mm
      + Chuẩn Vở DH / PDF:                gốc O0 mặt trên đế (z_bàn=-80), d1=80, a2=127.5, a3=147.5 mm
  - Mặt bàn thực (z_table), mâm xoay q1 trên đỉnh hộp đế, 4 hệ trục DH (X0Y0Z0 -> X3Y3Z3)
  - Đám mây điểm Safe Workspace XYZ, đường quỹ đạo dự kiến & vệt đầu kẹp thực tế
  - Cảnh báo trực quan: tự động TÔ ĐỎ cánh tay 3D ngay khi CollisionCheck(q) báo va chạm!
"""

import math
from typing import List, Optional, Tuple
import numpy as np
from PyQt5.QtCore import Qt, QPointF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QBrush, QLinearGradient, QPolygonF
from PyQt5.QtWidgets import QWidget

from robot_model.collision_model import BoxObstacle
from robot_model.kinematics import SPG30EConfig
from robot_model.stl_loader import MeshPart, load_spg30e_meshes


class SPG30E3DViewport(QWidget):
    def __init__(self, config: Optional[SPG30EConfig] = None, parent=None):
        super().__init__(parent)
        self.setMinimumSize(440, 380)

        self.cfg = config or SPG30EConfig()

        # Góc nhìn mặc định chuẩn: X0 sang phải, Z0 lên trên, Y0 vào trong, Z1 ra ngoài
        self.azimuth_deg: float = -74.0
        self.elevation_deg: float = 16.0
        self.zoom: float = 1.18
        self.center = np.array([30.0, 0.0, self.cfg.z_base_top + 75.0], dtype=float)
        self._last_mouse = None

        self.joints: List[np.ndarray] = [
            np.array([0.0, 0.0, self.cfg.z_base_top]),
            np.array([0.0, 0.0, self.cfg.L1]),
            np.array([self.cfg.L2, 0.0, self.cfg.L1]),
            np.array([self.cfg.L2 + self.cfg.L3, 0.0, self.cfg.L1]),
        ]
        self.T01: np.ndarray = np.eye(4)
        self.T02: np.ndarray = np.eye(4)
        self.T03: np.ndarray = np.eye(4)
        self.q_deg: Tuple[float, float, float] = (0.0, 65.0, -55.0)

        self.base_box = (self.cfg.base_box_x, self.cfg.base_box_y, self.cfg.base_box_h)
        self.max_reach: float = self.cfg.max_reach
        self.gripper_open_ratio: float = 1.0
        self.show_dh_frames: bool = True
        self.show_workspace_cloud: bool = True

        self.is_safe: bool = True
        self.collision_msg: str = "AN TOÀN"
        self.clearance_mm: float = 50.0
        self.is_singular: bool = False

        self.obstacles: List[BoxObstacle] = []
        self.workspace_cloud: Optional[np.ndarray] = None
        self.trail: List[np.ndarray] = []
        self.planned_trail: List[np.ndarray] = []
        self.saved_waypoints: List[Tuple[float, float, float]] = []

        self.mesh_parts: List[MeshPart] = []
        self.reload_meshes(self.cfg)

    def reload_meshes(self, cfg: SPG30EConfig):
        """Nạp lại bộ mô hình STL khi người dùng đổi Preset (Chuẩn STL Thực ↔ Chuẩn Vở DH) hoặc sửa L1/L2/L3."""
        self.cfg = cfg
        self.base_box = (cfg.base_box_x, cfg.base_box_y, cfg.base_box_h)
        self.max_reach = cfg.max_reach
        self.center = np.array([30.0, 0.0, cfg.z_base_top + 75.0], dtype=float)
        self.mesh_parts = load_spg30e_meshes(
            L1=cfg.L1,
            L2=cfg.L2,
            L3=cfg.L3,
            base_box_h=cfg.base_box_h,
            base_origin_at_table=cfg.base_origin_at_table,
        )
        self.update()

    def set_view(self, az: float, el: float, zoom: Optional[float] = None):
        self.azimuth_deg = float(az)
        self.elevation_deg = float(el)
        if zoom is not None:
            self.zoom = float(zoom)
        self.update()

    def set_show_dh_frames(self, show: bool):
        self.show_dh_frames = bool(show)
        self.update()

    def set_show_workspace_cloud(self, show: bool):
        self.show_workspace_cloud = bool(show)
        self.update()

    def set_obstacles(self, obstacles: List[BoxObstacle]):
        self.obstacles = list(obstacles)
        self.update()

    def set_workspace_cloud(self, pts: Optional[np.ndarray]):
        if pts is not None and len(pts) > 1200:
            idx = np.linspace(0, len(pts) - 1, 1200, dtype=int)
            self.workspace_cloud = pts[idx]
        else:
            self.workspace_cloud = pts
        self.update()

    def set_planned_trail(self, pts: List[np.ndarray]):
        self.planned_trail = list(pts)
        self.update()

    def set_waypoints(self, wps: List[Tuple[float, float, float]]):
        self.saved_waypoints = list(wps)
        self.update()

    def clear_trail(self):
        self.trail.clear()
        self.planned_trail.clear()
        self.update()

    def update_robot(
        self,
        joints: List[np.ndarray],
        T01: np.ndarray,
        T02: np.ndarray,
        T03: np.ndarray,
        gripper_open_ratio: float,
        base_box: Tuple[float, float, float],
        max_reach: float,
        is_safe: bool,
        collision_msg: str,
        clearance_mm: float,
        is_singular: bool,
        record_trail: bool = True,
        q_deg: Optional[Tuple[float, float, float]] = None,
    ):
        self.joints = [np.array(p, dtype=float) for p in joints]
        self.T01 = np.array(T01, dtype=float)
        self.T02 = np.array(T02, dtype=float)
        self.T03 = np.array(T03, dtype=float)
        if q_deg is not None:
            self.q_deg = (float(q_deg[0]), float(q_deg[1]), float(q_deg[2]))
        self.gripper_open_ratio = max(0.0, min(1.0, float(gripper_open_ratio)))
        self.base_box = base_box
        self.max_reach = float(max_reach)
        self.is_safe = bool(is_safe)
        self.collision_msg = collision_msg
        self.clearance_mm = float(clearance_mm)
        self.is_singular = bool(is_singular)

        if record_trail and len(self.joints) >= 4:
            ee = self.joints[-1]
            if not self.trail or np.linalg.norm(ee - self.trail[-1]) > 2.5:
                self.trail.append(ee.copy())
                if len(self.trail) > 350:
                    self.trail.pop(0)
        self.update()

    # -------------------- Mouse --------------------
    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._last_mouse = event.pos()

    def mouseMoveEvent(self, event):
        if self._last_mouse is not None and (event.buttons() & Qt.LeftButton):
            dx = event.x() - self._last_mouse.x()
            dy = event.y() - self._last_mouse.y()
            self.azimuth_deg = (self.azimuth_deg - dx * 0.55) % 360.0
            self.elevation_deg = max(-85.0, min(89.0, self.elevation_deg + dy * 0.45))
            self._last_mouse = event.pos()
            self.update()

    def mouseReleaseEvent(self, event):
        self._last_mouse = None

    def wheelEvent(self, event):
        factor = 1.12 if event.angleDelta().y() > 0 else (1.0 / 1.12)
        self.zoom = max(0.45, min(3.5, self.zoom * factor))
        self.update()

    # -------------------- Projection --------------------
    def _camera_basis(self):
        az = math.radians(self.azimuth_deg)
        el = math.radians(self.elevation_deg)
        cam_dir = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=float)
        cam_fwd = -cam_dir
        right = np.cross(cam_fwd, np.array([0.0, 0.0, 1.0]))
        n = np.linalg.norm(right)
        right = np.array([1.0, 0.0, 0.0]) if n < 1e-6 else (right / n)
        up = np.cross(right, cam_fwd)
        up /= np.linalg.norm(up)
        return right, up, cam_dir

    def _draw_box_wire(self, painter: QPainter, P, bmin, bmax, edge_col: QColor, fill_col: QColor):
        x0, y0, z0 = bmin
        x1, y1, z1 = bmax
        corners = [
            P(x0, y0, z0), P(x1, y0, z0), P(x1, y1, z0), P(x0, y1, z0),
            P(x0, y0, z1), P(x1, y0, z1), P(x1, y1, z1), P(x0, y1, z1),
        ]
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(fill_col))
        painter.drawPolygon(QPolygonF([corners[4], corners[5], corners[6], corners[7]]))
        painter.drawPolygon(QPolygonF([corners[0], corners[1], corners[5], corners[4]]))
        painter.drawPolygon(QPolygonF([corners[1], corners[2], corners[6], corners[5]]))

        painter.setPen(QPen(edge_col, 1.6))
        edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ]
        for a, b in edges:
            painter.drawLine(corners[a], corners[b])

    # -------------------- Solid STL Mesh Renderer --------------------
    def _draw_stl_robot(
        self,
        painter: QPainter,
        right: np.ndarray,
        up: np.ndarray,
        cam_dir: np.ndarray,
        scale: float,
        cx_px: float,
        cy_px: float,
    ):
        eye4 = np.eye(4, dtype=np.float32)
        frames = {
            "world": eye4,
            "T01": self.T01.astype(np.float32),
            "T02": self.T02.astype(np.float32),
            "T03": self.T03.astype(np.float32),
            "T03_jaw": self.T03.astype(np.float32),
        }

        r32 = right.astype(np.float32)
        u32 = up.astype(np.float32)
        d32 = cam_dir.astype(np.float32)
        ctr32 = self.center.astype(np.float32)
        sc = np.float32(scale)
        cx32 = np.float32(cx_px)
        cy32 = np.float32(cy_px)

        key_light = 0.34 * r32 + 0.62 * u32 + 0.71 * d32
        key_light /= np.linalg.norm(key_light)
        fill_light = -0.45 * r32 - 0.15 * u32 + 0.55 * d32
        fill_light /= np.linalg.norm(fill_light)
        half_vec = key_light + d32
        half_vec /= np.linalg.norm(half_vec)

        all_sx = []
        all_sy = []
        all_depth = []
        all_rgb = []

        jaw_shift_mm = float(self.gripper_open_ratio) * 8.5

        for part in self.mesh_parts:
            T = frames[part.frame]
            R = T[:3, :3]
            t = T[:3, 3]

            n_world = part.normals @ R.T
            ndotv = n_world @ d32
            vis_mask = ndotv > -0.02
            if not np.any(vis_mask):
                continue

            vis_faces = part.faces[vis_mask]
            vis_n = n_world[vis_mask]

            if part.jaw_slide_axis is not None:
                slide_local = np.array(part.jaw_slide_axis, dtype=np.float32) * np.float32(jaw_shift_mm)
                v_world = (part.verts + slide_local) @ R.T + t
                c_world = (part.centroids[vis_mask] + slide_local) @ R.T + t
            else:
                v_world = part.verts @ R.T + t
                c_world = part.centroids[vis_mask] @ R.T + t

            rel_v = v_world - ctr32
            vx_px = cx32 + (rel_v @ r32) * sc
            vy_px = cy32 - (rel_v @ u32) * sc
            depth = (c_world - ctr32) @ d32

            ndotl1 = np.maximum(0.0, vis_n @ key_light)
            ndotl2 = np.maximum(0.0, vis_n @ fill_light)
            ndoth = np.maximum(0.0, vis_n @ half_vec)
            spec = np.power(ndoth, 10.0) * 0.14
            shade = np.clip(0.30 + 0.58 * ndotl1 + 0.16 * ndotl2 + spec, 0.22, 1.08)

            base_col = (232, 62, 62) if (not self.is_safe and part.alert_on_collision) else part.color
            rgb = np.empty((len(vis_faces), 3), dtype=np.uint8)
            rgb[:, 0] = np.clip(base_col[0] * shade + spec * 55.0, 0, 255).astype(np.uint8)
            rgb[:, 1] = np.clip(base_col[1] * shade + spec * 55.0, 0, 255).astype(np.uint8)
            rgb[:, 2] = np.clip(base_col[2] * shade + spec * 55.0, 0, 255).astype(np.uint8)

            all_sx.append(vx_px[vis_faces])
            all_sy.append(vy_px[vis_faces])
            all_depth.append(depth)
            all_rgb.append(rgb)

        if not all_depth:
            return

        sx = np.concatenate(all_sx, axis=0)
        sy = np.concatenate(all_sy, axis=0)
        depths = np.concatenate(all_depth, axis=0)
        rgbs = np.concatenate(all_rgb, axis=0)

        order = np.argsort(depths)
        sx_o = sx[order].tolist()
        sy_o = sy[order].tolist()
        rgb_o = rgbs[order].tolist()

        draw_poly = painter.drawPolygon
        set_brush = painter.setBrush
        set_pen = painter.setPen
        pen_cache = {}
        brush_cache = {}
        qpt = QPointF
        qpoly = QPolygonF

        for xs, ys, col_t in zip(sx_o, sy_o, rgb_o):
            key = (col_t[0] & 254, col_t[1] & 254, col_t[2] & 254)
            br = brush_cache.get(key)
            if br is None:
                qc = QColor(key[0], key[1], key[2])
                br = QBrush(qc)
                pn = QPen(qc, 0.75)
                brush_cache[key] = br
                pen_cache[key] = pn
            else:
                pn = pen_cache[key]
            set_pen(pn)
            set_brush(br)
            draw_poly(qpoly([qpt(xs[0], ys[0]), qpt(xs[1], ys[1]), qpt(xs[2], ys[2])]))

    # -------------------- Paint --------------------
    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)

        grad = QLinearGradient(0, 0, 0, self.height())
        grad.setColorAt(0.0, QColor(255, 255, 255))
        grad.setColorAt(1.0, QColor(241, 245, 249))
        painter.fillRect(self.rect(), grad)

        right, up, cam_dir = self._camera_basis()
        scale = (min(self.width(), self.height()) / 560.0) * self.zoom
        cx_px = self.width() * 0.5
        cy_px = self.height() * 0.56

        def Pn(v: np.ndarray) -> QPointF:
            rel = v - self.center
            return QPointF(
                cx_px + float(np.dot(rel, right)) * scale,
                cy_px - float(np.dot(rel, up)) * scale,
            )

        def P(x, y, z) -> QPointF:
            return Pn(np.array([x, y, z], dtype=float))

        bx, by, bh = self.base_box
        z_table = self.cfg.z_table
        z_base_top = self.cfg.z_base_top

        # 1. Lưới mặt bàn thực (z = z_table)
        painter.setPen(QPen(QColor(203, 213, 225), 1))
        for v in range(-280, 281, 40):
            painter.drawLine(P(v, -280, z_table), P(v, 280, z_table))
            painter.drawLine(P(-280, v, z_table), P(280, v, z_table))

        # Vòng biên tầm với trên mặt bàn
        painter.setPen(QPen(QColor(2, 132, 199, 130), 1.5, Qt.DashLine))
        prev = None
        for deg in range(0, 361, 8):
            rad = math.radians(deg)
            cur = P(self.max_reach * math.cos(rad), self.max_reach * math.sin(rad), z_table)
            if prev is not None:
                painter.drawLine(prev, cur)
            prev = cur

        # 2. Đám mây điểm Safe Workspace XYZ
        if self.show_workspace_cloud and self.workspace_cloud is not None and len(self.workspace_cloud) > 0:
            painter.setPen(QPen(QColor(22, 163, 74, 110), 3.0))
            for pt in self.workspace_cloud:
                painter.drawPoint(Pn(pt))

        # 3. Vật cản 3D trên bàn (BoxObstacles)
        painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
        for obs in self.obstacles:
            self._draw_box_wire(
                painter, P,
                (obs.xmin, obs.ymin, obs.zmin),
                (obs.xmax, obs.ymax, obs.zmax),
                QColor(220, 38, 38),
                QColor(239, 68, 68, 70),
            )
            top_c = P(0.5 * (obs.xmin + obs.xmax), 0.5 * (obs.ymin + obs.ymax), obs.zmax + 8)
            painter.setPen(QColor(185, 28, 28))
            painter.drawText(top_c, obs.name)

        # 4. Đường gióng chiếu từ đầu kẹp TCP xuống mặt bàn thực
        p0, p1, p2, p3 = self.joints
        q0, q1, q2, q3 = Pn(p0), Pn(p1), Pn(p2), Pn(p3)
        proj_tbl = P(p3[0], p3[1], z_table)
        painter.setPen(QPen(QColor(100, 116, 139, 150), 1.2, Qt.DotLine))
        painter.drawLine(q3, proj_tbl)
        painter.setBrush(QBrush(QColor(217, 119, 6, 200)))
        painter.drawEllipse(proj_tbl, 3.5, 3.5)

        # 5. Cánh tay Robot 3D SOLID từ 9 file STL chính chủ
        if self.mesh_parts:
            self._draw_stl_robot(painter, right, up, cam_dir, scale, cx_px, cy_px)
        else:
            self._draw_box_wire(
                painter, P,
                (-bx * 0.5, -by * 0.5, z_table),
                (bx * 0.5, by * 0.5, z_base_top),
                QColor(71, 85, 105),
                QColor(148, 163, 184, 110),
            )
            c_l1 = QColor(2, 132, 199) if self.is_safe else QColor(220, 38, 38)
            c_l2 = QColor(22, 163, 74) if self.is_safe else QColor(239, 68, 68)
            painter.setPen(QPen(QColor(100, 116, 139), 10, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(q0, q1)
            painter.setPen(QPen(c_l1, 9, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(q1, q2)
            painter.setPen(QPen(c_l2, 7.5, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(q2, q3)

        # 6. Mâm xoay khớp q1 trên mặt hộp đế (z = z_base_top + 0.8) + Hệ trục gốc O0-X0Y0Z0
        z_disc = z_base_top + 0.8
        o_disc = P(0, 0, z_disc)
        q1_val, q2_val, q3_val = self.q_deg
        r_disc = 38.0
        disc_pts = [P(r_disc * math.cos(math.radians(a)), r_disc * math.sin(math.radians(a)), z_disc) for a in range(0, 360, 12)]
        painter.setPen(QPen(QColor(217, 119, 6, 200), 1.6))
        painter.setBrush(QBrush(QColor(245, 158, 11, 36)))
        painter.drawPolygon(QPolygonF(disc_pts))

        if abs(q1_val) > 1.0:
            n_arc = max(6, int(abs(q1_val) / 5.0))
            arc_pts = [o_disc] + [
                P(52.0 * math.cos(math.radians(q1_val * i / n_arc)),
                  52.0 * math.sin(math.radians(q1_val * i / n_arc)), z_disc)
                for i in range(n_arc + 1)
            ]
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(QColor(245, 158, 11, 55)))
            painter.drawPolygon(QPolygonF(arc_pts))
            painter.setPen(QPen(QColor(217, 119, 6, 235), 2.0))
            for i in range(1, len(arc_pts) - 1):
                painter.drawLine(arc_pts[i], arc_pts[i + 1])

        rad1 = math.radians(q1_val)
        p_q1_tip = P(56.0 * math.cos(rad1), 56.0 * math.sin(rad1), z_disc)
        painter.setPen(QPen(QColor(217, 119, 6), 2.5))
        painter.drawLine(o_disc, p_q1_tip)
        painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
        painter.setPen(QColor(180, 83, 9))
        painter.drawText(QPointF(p_q1_tip.x() + 4, p_q1_tip.y() + 4), f"q1={q1_val:.0f}°")

        # Hệ trục World O0=(0,0,0) thực tế (tại mặt bàn nếu STL_REAL, tại mặt trên đế nếu BOOK_DH)
        o0_world = P(0.0, 0.0, 0.0)
        painter.setFont(QFont("Segoe UI", 9, QFont.Bold))
        for vec, col, lbl in [
            ((115, 0, 0), QColor(220, 38, 38), "X0"),
            ((0, 115, 0), QColor(22, 163, 74), "Y0"),
            ((0, 0, 115), QColor(37, 99, 235), "Z0"),
        ]:
            qt = P(*vec)
            painter.setPen(QPen(col, 2.2))
            painter.drawLine(o0_world, qt)
            painter.drawText(QPointF(qt.x() + 4, qt.y() - 2), lbl)

        # 7. Quỹ đạo dự kiến (màu tím nét đứt) & Vệt thực tế (màu cam)
        if len(self.planned_trail) >= 2:
            painter.setPen(QPen(QColor(124, 58, 237, 225), 2.4, Qt.DashLine))
            for i in range(1, len(self.planned_trail)):
                painter.drawLine(Pn(self.planned_trail[i - 1]), Pn(self.planned_trail[i]))

        if len(self.trail) >= 2:
            for i in range(1, len(self.trail)):
                alpha = int(55 + 195 * (i / len(self.trail)))
                painter.setPen(QPen(QColor(217, 119, 6, alpha), 2.2))
                painter.drawLine(Pn(self.trail[i - 1]), Pn(self.trail[i]))

        # 8. Điểm đã lưu (Waypoints)
        if self.saved_waypoints:
            painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
            for idx, wp in enumerate(self.saved_waypoints, start=1):
                q = P(*wp)
                painter.setPen(QPen(QColor(109, 40, 217), 1.6))
                painter.setBrush(QBrush(QColor(168, 85, 247, 220)))
                painter.drawEllipse(q, 4.5, 4.5)
                painter.setPen(QColor(91, 33, 182))
                painter.drawText(QPointF(q.x() + 6, q.y() - 3), f"P{idx}")

        # 9. Hệ trục tọa độ DH (Xi, Yi, Zi) tại Khớp 1, 2, 3
        if self.show_dh_frames:
            alen = 42.0
            painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
            for idx, Tmat in [(1, self.T01), (2, self.T02), (3, self.T03)]:
                orig = Tmat[:3, 3]
                qo = Pn(orig)
                for ci, col, nm in [
                    (0, QColor(220, 38, 38), "X"),
                    (1, QColor(22, 163, 74), "Y"),
                    (2, QColor(37, 99, 235), "Z"),
                ]:
                    qt = Pn(orig + alen * Tmat[:3, ci])
                    painter.setPen(QPen(col, 2.0))
                    painter.drawLine(qo, qt)
                    painter.drawText(QPointF(qt.x() + 3, qt.y() - 2), f"{nm}{idx}")

        # 10. Các nút tâm khớp O0..O3 (kèm nền nhãn trắng mờ để luôn cực rõ ngay cả khi đè lên thân robot)
        painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
        fm = painter.fontMetrics()
        o0_lbl = "O0 (Mặt bàn)" if self.cfg.base_origin_at_table else "O0 (Đế - q1)"
        for qj, r_px, col, nm in [
            (o0_world, 5.0, QColor(245, 158, 11), o0_lbl),
            (q1, 5.5, QColor(219, 39, 119), f"O1 (Vai - q2={q2_val:.0f}°)"),
            (q2, 5.5, QColor(2, 132, 199), f"O2 (Khuỷu - q3={q3_val:.0f}°)"),
            (q3, 6.0, QColor(220, 38, 38), "O3 (TCP)"),
        ]:
            painter.setPen(QPen(QColor(255, 255, 255), 2.0))
            painter.setBrush(QBrush(col))
            painter.drawEllipse(qj, r_px, r_px)
            tx = qj.x() + r_px + 5
            ty = qj.y() + 4
            tw = fm.horizontalAdvance(nm)
            th = fm.height()
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(QColor(255, 255, 255, 215)))
            painter.drawRoundedRect(int(tx - 3), int(ty - th + 2), tw + 6, th + 1, 3, 3)
            painter.setPen(QColor(15, 23, 42))
            painter.drawText(QPointF(tx, ty), nm)

        # 11. HUD trạng thái (nền trắng bán trong suốt để luôn cực kỳ sắc nét)
        painter.setPen(QPen(QColor(203, 213, 225), 1.0))
        painter.setBrush(QBrush(QColor(255, 255, 255, 225)))
        painter.drawRoundedRect(6, 5, self.width() - 12, 42, 6, 6)

        preset_tag = "STL Thực (160/100/156.5)" if self.cfg.base_origin_at_table else "Vở DH (80/127.5/147.5)"
        painter.setFont(QFont("Consolas", 9, QFont.Bold))
        painter.setPen(QColor(15, 23, 42))
        painter.drawText(14, 21, f"TCP: X={p3[0]:6.1f}  Y={p3[1]:6.1f}  Z={p3[2]:6.1f} mm  |  Bàn: Z={z_table:.0f} mm  [{preset_tag}]")

        status_col = QColor(21, 128, 61) if self.is_safe else QColor(220, 38, 38)
        painter.setPen(status_col)
        st_txt = f"VA CHẠM: {self.collision_msg}" if not self.is_safe else f"AN TOÀN (Độ hở nhỏ nhất: {self.clearance_mm:.1f} mm)"
        if self.is_singular:
            st_txt += "  |  ⚠ GẦN ĐIỂM KỲ DỊ (SINGULARITY)"
        painter.drawText(14, 39, st_txt)

        # Viền mảnh quanh khung 3D
        painter.setPen(QPen(QColor(203, 213, 225), 1.0))
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(self.rect().adjusted(0, 0, -1, -1))
