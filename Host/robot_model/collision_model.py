# -*- coding: utf-8 -*-
"""
MÔ HÌNH HÌNH HỌC VA CHẠM (COLLISION MODEL), GIỚI HẠN KHỚP (JOINT LIMITS)
VÀ THUẬT TOÁN KIỂM TRA VA CHẠM 3 TẦNG CollisionCheck(q) CHO ROBOT 3-DOF SPG30E.

Tự động thích ứng với CẢ 2 hệ tọa độ cấu hình trong SPG30EConfig:
  - Chuẩn STL Thực / ABC1 (mặc định): Mặt bàn z = 0 mm, Hộp đế z ∈ [0, 80] mm, Trụ Base_Arm z ∈ [80, 160] mm.
  - Chuẩn Vở DH / PDF:                Mặt bàn z = -80 mm, Hộp đế z ∈ [-80, 0] mm, Trụ Base_Arm z ∈ [0, 80] mm.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple
import numpy as np

from robot_model.kinematics import SPG30EKinematics


@dataclass
class BoxObstacle:
    """Vật cản dạng hình hộp chữ nhật trục song song (AABB) đặt trên bàn làm việc."""
    name: str
    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float


def dist_point_to_aabb(p: np.ndarray, bmin: np.ndarray, bmax: np.ndarray) -> float:
    """Khoảng cách Euclid ngắn nhất từ 1 điểm 3D tới hình hộp AABB (bằng 0 nếu nằm bên trong)."""
    clamped = np.maximum(bmin, np.minimum(p, bmax))
    return float(np.linalg.norm(p - clamped))


def dist_segment_to_segment(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> float:
    """Khoảng cách 3D ngắn nhất giữa 2 đoạn thẳng A=[a0,a1] và B=[b0,b1] (giải tích đóng)."""
    u = a1 - a0
    v = b1 - b0
    w = a0 - b0
    a = float(np.dot(u, u))
    b = float(np.dot(u, v))
    c = float(np.dot(v, v))
    d = float(np.dot(u, w))
    e = float(np.dot(v, w))
    D = a * c - b * b

    sc, sN, sD = 0.0, 0.0, D
    tc, tN, tD = 0.0, 0.0, D

    if D < 1e-9:
        sN = 0.0
        sD = 1.0
        tN = e
        tD = c
    else:
        sN = b * e - c * d
        tN = a * e - b * d
        if sN < 0.0:
            sN = 0.0
            tN = e
            tD = c
        elif sN > sD:
            sN = sD
            tN = e + b
            tD = c

    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN = -d
            sD = a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN = -d + b
            sD = a

    sc = 0.0 if abs(sN) < 1e-9 else (sN / sD)
    tc = 0.0 if abs(tN) < 1e-9 else (tN / tD)
    dP = w + sc * u - tc * v
    return float(np.linalg.norm(dP))


def dist_segment_to_aabb(a0: np.ndarray, a1: np.ndarray, bmin: np.ndarray, bmax: np.ndarray, samples: int = 9) -> float:
    """Khoảng cách từ đoạn thẳng [a0, a1] tới hình hộp AABB bằng lấy mẫu đều dọc đoạn thẳng."""
    best = float("inf")
    for i in range(samples):
        u = i / (samples - 1)
        p = a0 + u * (a1 - a0)
        d = dist_point_to_aabb(p, bmin, bmax)
        if d < best:
            best = d
            if best <= 1e-6:
                return 0.0
    return best


class SPG30ECollisionChecker:
    """
    Bộ kiểm tra va chạm 3 tầng cho robot 3-DOF SPG30E:
      - Tầng 1: Kiểm tra giới hạn khớp (Joint Limits)
      - Tầng 2: Va chạm môi trường (Mặt bàn z_table, Hộp đế 180×150×80, Vật cản ngoài)
      - Tầng 3: Va chạm tự thân giữa các khâu KHÔNG liền kề (Khâu 2 / Tay kẹp vs Trụ đế)
    """

    def __init__(self, kin: SPG30EKinematics, obstacles: Optional[List[BoxObstacle]] = None):
        self.kin = kin
        self.obstacles: List[BoxObstacle] = list(obstacles) if obstacles else []

        # Bán kính bọc hình học (mm) đo từ 5 bản vẽ Drawing PDF của hologram94
        self.r_base_pillar: float = 25.0   # Base_Arm: Ø50 mm
        self.r_link1: float = 27.5         # Arm: bầu Ø55 mm
        self.r_link2: float = 27.5         # End Effector + tay kẹp SG90

    def base_box_bounds(self) -> Tuple[np.ndarray, np.ndarray]:
        hx = self.kin.cfg.base_box_x * 0.5
        hy = self.kin.cfg.base_box_y * 0.5
        z0 = self.kin.cfg.z_table
        z1 = self.kin.cfg.z_base_top
        return np.array([-hx, -hy, z0], dtype=float), np.array([hx, hy, z1], dtype=float)

    def check(self, q1: float, q2: float, q3: float) -> Tuple[bool, str, float]:
        """
        Hàm CollisionCheck(q) -> (is_safe, reason, min_clearance_mm).
        min_clearance_mm > 0 là khoảng hở an toàn nhỏ nhất còn lại (mm); <= 0 là va chạm.
        """
        margin = self.kin.cfg.safety_margin

        # --- TẦNG 1: GIỚI HẠN KHỚP (Joint Limits) ---
        ok_lim, msg_lim = self.kin.check_joint_limits(q1, q2, q3)
        if not ok_lim:
            return False, msg_lim, -1.0

        # Tính tọa độ 3D các tâm khớp từ FK(q)
        fk = self.kin.forward_kinematics(q1, q2, q3)
        p0, p1, p2, p3 = fk["joints"]

        dir12 = p2 - p1
        n12 = np.linalg.norm(dir12)
        p1_eff = p1 + (30.0 / n12) * dir12 if n12 > 35.0 else p1

        dir23 = p3 - p2
        n23 = np.linalg.norm(dir23)
        p2_eff = p2 + (30.0 / n23) * dir23 if n23 > 35.0 else p2

        min_clear = float("inf")
        z_table = self.kin.cfg.z_table
        z_base_top = self.kin.cfg.z_base_top

        # --- TẦNG 2A: VA CHẠM MẶT BÀN ---
        c_l1_tbl = min(float(p1[2]), float(p2[2])) - z_table - (self.r_link1 + margin)
        if c_l1_tbl < 0.0:
            return False, "Va chạm: Khâu 1 (Arm) chạm mặt bàn", c_l1_tbl
        min_clear = min(min_clear, c_l1_tbl)

        c_l2_tbl = min(float(p2[2]), float(p3[2])) - z_table - (self.r_link2 + margin)
        if c_l2_tbl < 0.0:
            return False, "Va chạm: Khâu 2 / Tay kẹp chạm mặt bàn", c_l2_tbl
        min_clear = min(min_clear, c_l2_tbl)

        # --- TẦNG 2B: VA CHẠM HỘP ĐẾ BASE 180×150×80 mm ---
        bmin, bmax = self.base_box_bounds()
        c_l1_box = dist_segment_to_aabb(p1_eff, p2, bmin, bmax) - (self.r_link1 + margin)
        if c_l1_box < 0.0:
            return False, "Va chạm tự thân: Khâu 1 đập vào hộp đế (180×150 mm)", c_l1_box
        min_clear = min(min_clear, c_l1_box)

        c_l2_box = dist_segment_to_aabb(p2_eff, p3, bmin, bmax) - (self.r_link2 + margin)
        if c_l2_box < 0.0:
            return False, "Va chạm tự thân: Khâu 2 / Tay kẹp đập vào hộp đế", c_l2_box
        min_clear = min(min_clear, c_l2_box)

        # --- TẦNG 3: VA CHẠM TỰ THÂN KHÂU 2 / KẸP vs TRỤ ĐẾ (Base_Arm Ø50) ---
        p1_pillar_top = np.array([0.0, 0.0, max(z_base_top, self.kin.cfg.L1 - 30.0)], dtype=float)
        c_l2_pil = dist_segment_to_segment(p2_eff, p3, p0, p1_pillar_top) - (self.r_link2 + self.r_base_pillar + margin)
        if c_l2_pil < 0.0:
            return False, "Va chạm tự thân: Khâu 2 / Tay kẹp đụng trụ đế Base_Arm", c_l2_pil
        min_clear = min(min_clear, c_l2_pil)

        # --- TẦNG 2C: VA CHẠM VẬT CẢN NGOÀI TRÊN BÀN ---
        for obs in self.obstacles:
            omin = np.array([obs.xmin, obs.ymin, obs.zmin], dtype=float)
            omax = np.array([obs.xmax, obs.ymax, obs.zmax], dtype=float)

            c1 = dist_segment_to_aabb(p1, p2, omin, omax) - (self.r_link1 + margin)
            if c1 < 0.0:
                return False, f"Va chạm vật cản '{obs.name}' bởi Khâu 1", c1
            min_clear = min(min_clear, c1)

            c2 = dist_segment_to_aabb(p2, p3, omin, omax) - (self.r_link2 + margin)
            if c2 < 0.0:
                return False, f"Va chạm vật cản '{obs.name}' bởi Khâu 2 / Kẹp", c2
            min_clear = min(min_clear, c2)

        return True, "AN TOÀN", float(min_clear)
