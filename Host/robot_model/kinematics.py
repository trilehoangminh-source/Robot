# -*- coding: utf-8 -*-
"""
Module Động học Thuận (FK), Động học Nghịch (IK), Ma trận Jacobian & Điểm kỳ dị (Singularity),
Quy đổi xung Encoder SPG30E và Hoạch định Quỹ đạo theo thời gian thực (Joint-space & Cartesian)
cho cánh tay robot 3-DOF SPG30E (bản hợp nhất chuẩn STL thực / ABC1 + hỗ trợ đổi nhanh sang chuẩn Vở DH).

Hai chuẩn hình học tích hợp sẵn (cùng Standard DH: α1=+90°, α2=0°, α3=0°, HOME duỗi ngang 0°,0°,0°):
  1. Chuẩn STL Thực / ABC1 (MẶC ĐỊNH — khớp 100% file STL in 3D thật):
     - Gốc O0 = (0, 0, 0) đặt tại MẶT BÀN (z_table = 0, mặt trên hộp đế z = 80 mm).
     - d1 = L1 = 160.0 mm (80 đế + 80 trụ vai), a2 = L2 = 100.0 mm (tâm-tâm Arm.stl thật),
       a3 = L3 = 156.5 mm (120.0 End_Effector.stl + 36.5 mm mũi kẹp TCP).
     - Tại HOME (0°, 0°, 0°): P_home = (256.5, 0.0, 160.0) mm; tầm với [56.5, 256.5] mm.
  2. Chuẩn Vở DH / PDF (threedofsim.m):
     - Gốc O0 = (0, 0, 0) đặt tại MẶT TRÊN HỘP ĐẾ (z_table = -80 mm).
     - d1 = L1 = 80.0 mm, a2 = L2 = 127.5 mm, a3 = L3 = 147.5 mm.
     - Tại HOME (0°, 0°, 0°): P_home = (275.0, 0.0, 80.0) mm; tầm với [20.0, 275.0] mm.
"""

from dataclasses import dataclass, asdict
import math
from typing import Dict, List, Optional, Tuple
import numpy as np


@dataclass
class SPG30EConfig:
    """Thông số hình học, giới hạn khớp, giới hạn động học và Encoder của robot 3-DOF SPG30E."""
    preset_name: str = "STL_REAL"
    # True: gốc O0 đặt tại mặt bàn (z_table=0, đỉnh đế z=80, d1=160); False: gốc tại mặt trên đế (z_table=-80, d1=80)
    base_origin_at_table: bool = True

    # Kích thước các khâu mặc định theo đúng STL in 3D thật & ABC1 (mm)
    L1: float = 160.0      # d1: mặt bàn -> tâm trục motor Vai (80 đế + 80 trụ)
    L2: float = 100.0      # a2: tâm trục motor Vai -> tâm trục motor Khuỷu (đo trực tiếp Arm.stl)
    L3: float = 156.5      # a3: tâm trục motor Khuỷu -> đầu kẹp TCP (120.0 End_Effector + 36.5 Gripper)

    # Hộp đế Base 180×150×80 mm
    base_box_x: float = 180.0
    base_box_y: float = 150.0
    base_box_h: float = 80.0

    # Tư thế HOME = Tư thế gốc 0° duỗi ngang sang phải (3 công tắc hành trình KW11-3Z-2)
    home_q1: float = 0.0
    home_q2: float = 0.0
    home_q3: float = 0.0

    # Tư thế READY sẵn sàng làm việc (thoát điểm kỳ dị q3 = 0°)
    ready_q1: float = 0.0
    ready_q2: float = 65.0
    ready_q3: float = -55.0

    # Giới hạn khớp mềm an toàn theo cơ khí & dây điện (độ)
    q1_min: float = -150.0
    q1_max: float = 150.0
    q2_min: float = -10.0
    q2_max: float = 190.0
    q3_min: float = -135.0
    q3_max: float = 135.0

    # Giới hạn vận tốc & gia tốc tham khảo từ ABC1/robot_config.json (để cảnh báo trên đồ thị)
    vmax_j1: float = 276.0
    vmax_j2: float = 276.0
    vmax_j3: float = 276.0
    amax_j1: float = 845.9
    amax_j2: float = 237.6
    amax_j3: float = 866.2

    # Thông số Encoder của động cơ DC SPG30E (PPR = 2400)
    ppr1: int = 2400
    ppr2: int = 2400
    ppr3: int = 2400
    dir1: int = 1
    dir2: int = 1
    dir3: int = 1

    # Tay kẹp 1 Servo SG90 (góc đóng / mở)
    gripper_open_deg: int = 90
    gripper_closed_deg: int = 10

    # Biên độ an toàn cho kiểm tra va chạm (mm)
    safety_margin: float = 5.0

    @property
    def z_table(self) -> float:
        return 0.0 if self.base_origin_at_table else -self.base_box_h

    @property
    def z_base_top(self) -> float:
        return self.base_box_h if self.base_origin_at_table else 0.0

    @property
    def max_reach(self) -> float:
        return self.L2 + self.L3

    @property
    def min_reach(self) -> float:
        return abs(self.L2 - self.L3)

    def vmax_tuple(self) -> Tuple[float, float, float]:
        return (self.vmax_j1, self.vmax_j2, self.vmax_j3)

    def amax_tuple(self) -> Tuple[float, float, float]:
        return (self.amax_j1, self.amax_j2, self.amax_j3)

    def joint_limits(self) -> Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]:
        return (
            (self.q1_min, self.q1_max),
            (self.q2_min, self.q2_max),
            (self.q3_min, self.q3_max),
        )

    @classmethod
    def preset_stl_real(cls) -> "SPG30EConfig":
        """Chuẩn STL in 3D thật / ABC1: gốc O0 ở mặt bàn (z=0), d1=160, a2=100, a3=156.5 mm."""
        return cls(
            preset_name="STL_REAL",
            base_origin_at_table=True,
            L1=160.0,
            L2=100.0,
            L3=156.5,
        )

    @classmethod
    def preset_book_dh(cls) -> "SPG30EConfig":
        """Chuẩn Vở DH / PDF cũ (threedofsim.m): gốc O0 mặt trên đế (z_bàn=-80), d1=80, a2=127.5, a3=147.5 mm."""
        return cls(
            preset_name="BOOK_DH",
            base_origin_at_table=False,
            L1=80.0,
            L2=127.5,
            L3=147.5,
        )

    def to_dict(self) -> Dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Dict) -> "SPG30EConfig":
        valid = {k: v for k, v in data.items() if k in cls.__dataclass_fields__}
        return cls(**valid)


@dataclass
class TrajectoryData:
    """Dữ liệu quỹ đạo đầy đủ theo thời gian thực để mô phỏng 3D, vẽ 3 đồ thị (Joints/TCP/Path) & xuất CSV."""
    mode: str                         # "cartesian" hoặc "joint"
    profile: str                      # "quintic" hoặc "cubic"
    duration_s: float                 # Tổng thời gian chạy T (giây)
    dt_s: float                       # Chu kỳ lấy mẫu (giây)
    time_s: np.ndarray                # (N,) mốc thời gian t_k
    q_deg: np.ndarray                 # (N, 3) góc khớp (q1, q2, q3) độ
    qd_deg_s: np.ndarray              # (N, 3) vận tốc khớp (độ/s)
    qdd_deg_s2: np.ndarray            # (N, 3) gia tốc khớp (độ/s²)
    tcp_mm: np.ndarray                # (N, 3) tọa độ TCP thực tế (X, Y, Z) mm
    tcp_ref_mm: np.ndarray            # (N, 3) đường thẳng tham chiếu A -> B (mm)
    tcp_speed_mm_s: np.ndarray        # (N,) tốc độ dài đầu công tác (mm/s)
    tcp_accel_mm_s2: np.ndarray       # (N,) gia tốc dài đầu công tác (mm/s²)
    max_line_dev_mm: float            # Độ lệch lớn nhất của TCP khỏi đường thẳng AB (mm)
    min_clearance_mm: float           # Khoảng hở va chạm nhỏ nhất dọc quỹ đạo (mm)
    max_qd_deg_s: Tuple[float, float, float]
    max_qdd_deg_s2: Tuple[float, float, float]
    max_tcp_speed_mm_s: float
    warning_msg: str = ""             # Cảnh báo nếu vượt tốc độ/gia tốc tạm tính hoặc sát kỳ dị


def dh_matrix(theta_deg: float, d: float, a: float, alpha_deg: float) -> np.ndarray:
    """Ma trận biến đổi thuần nhất Denavit-Hartenberg chuẩn {}^{i-1}_i T (4x4)."""
    th = math.radians(theta_deg)
    al = math.radians(alpha_deg)
    ct, st = math.cos(th), math.sin(th)
    ca, sa = math.cos(al), math.sin(al)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ], dtype=float)


class SPG30EKinematics:
    """Bộ giải Động học, Jacobian/Singularity, Encoder và Nội suy Quỹ đạo cho 3-DOF SPG30E."""

    def __init__(self, config: Optional[SPG30EConfig] = None):
        self.cfg = config or SPG30EConfig()

    def dh_table(self, q1: float, q2: float, q3: float) -> List[Dict]:
        return [
            {"joint": 1, "name": "Base (SPG30E #1)",     "theta": q1, "d": self.cfg.L1, "a": 0.0,         "alpha": 90.0},
            {"joint": 2, "name": "Shoulder (SPG30E #2)", "theta": q2, "d": 0.0,         "a": self.cfg.L2, "alpha": 0.0},
            {"joint": 3, "name": "Elbow (SPG30E #3)",    "theta": q3, "d": 0.0,         "a": self.cfg.L3, "alpha": 0.0},
        ]

    def forward_kinematics(self, q1: float, q2: float, q3: float) -> Dict:
        """
        Động học thuận (FK): T03 = T01 @ T12 @ T23.
        p0 đặt tại tâm khớp xoay đế trên mặt hộp đế (z = z_base_top), p1 = O1(0,0,L1), p2 = O2, p3 = O3(TCP).
        """
        T01 = dh_matrix(q1, self.cfg.L1, 0.0, 90.0)
        T12 = dh_matrix(q2, 0.0, self.cfg.L2, 0.0)
        T23 = dh_matrix(q3, 0.0, self.cfg.L3, 0.0)

        T02 = T01 @ T12
        T03 = T02 @ T23

        p0 = np.array([0.0, 0.0, self.cfg.z_base_top], dtype=float)
        p1 = T01[:3, 3]
        p2 = T02[:3, 3]
        p3 = T03[:3, 3]

        return {
            "T01": T01,
            "T12": T12,
            "T23": T23,
            "T02": T02,
            "T03": T03,
            "joints": [p0, p1, p2, p3],
            "position": (float(p3[0]), float(p3[1]), float(p3[2])),
        }

    def jacobian_linear(self, q1: float, q2: float, q3: float) -> Tuple[np.ndarray, float, bool, str]:
        """
        Ma trận Jacobian vận tốc tuyến tính J_v(q) (3x3) & kiểm tra Điểm kỳ dị (Singularity)
        theo xlec04.pdf (Slides 35–37).
        det(J_v) = -L2 * L3 * (L2*cos(q2) + L3*cos(q2+q3)) * sin(q3).
        """
        r1, r2, r3 = math.radians(q1), math.radians(q2), math.radians(q3)
        c1, s1 = math.cos(r1), math.sin(r1)
        c2, s2 = math.cos(r2), math.sin(r2)
        c23, s23 = math.cos(r2 + r3), math.sin(r2 + r3)
        L2, L3 = self.cfg.L2, self.cfg.L3

        R = L2 * c2 + L3 * c23
        Jv = np.array([
            [-s1 * R, -c1 * (L2 * s2 + L3 * s23), -c1 * L3 * s23],
            [ c1 * R, -s1 * (L2 * s2 + L3 * s23), -s1 * L3 * s23],
            [    0.0,              R,                  L3 * c23 ],
        ], dtype=float)

        det_val = float(np.linalg.det(Jv))
        elbow_sing = abs(math.sin(r3)) < 0.07
        overhead_sing = abs(R) < 8.0
        if elbow_sing and overhead_sing:
            return Jv, det_val, True, "Kỳ dị kép: Khuỷu duỗi thẳng (q3≈0°) & Trên trục đứng Z0"
        if elbow_sing:
            return Jv, det_val, True, f"Kỳ dị khuỷu (Elbow Singularity: q3 = {q3:.1f}° ≈ 0°)"
        if overhead_sing:
            return Jv, det_val, True, f"Kỳ dị trục đứng (Overhead Singularity: R = {R:.1f} mm ≈ 0)"
        return Jv, det_val, False, "Bình thường (Không kỳ dị)"

    def check_joint_limits(self, q1: float, q2: float, q3: float) -> Tuple[bool, str]:
        lims = self.cfg.joint_limits()
        for idx, (val, (lo, hi)) in enumerate(zip((q1, q2, q3), lims), start=1):
            if val < lo - 1e-6 or val > hi + 1e-6:
                return False, f"Khớp q{idx} = {val:.1f}° vượt giới hạn [{lo:.0f}°, {hi:.0f}°]"
        return True, "OK"

    def inverse_kinematics_all(
        self,
        px: float,
        py: float,
        pz: float,
        default_q1: float = 0.0,
        enforce_limits: bool = True,
    ) -> Tuple[List[Tuple[float, float, float, str]], str]:
        """
        Trả về TẤT CẢ các nghiệm giải tích hợp lệ (tối đa 4 nhánh: trước/sau × Elbow-Up/Down)
        để bộ hoạch định Cartesian chọn nhánh liên tục gần tư thế hiện tại nhất (giống ABC1/10_inverse_kinematics.py).
        """
        L1, L2, L3 = self.cfg.L1, self.cfg.L2, self.cfg.L3
        r_pos = math.hypot(px, py)
        zp = pz - L1
        dist = math.hypot(r_pos, zp)
        max_reach = L2 + L3
        min_reach = abs(L2 - L3)
        if dist > max_reach + 1e-6:
            return [], f"Ngoài tầm với tối đa (D = {dist:.1f} > {max_reach:.1f} mm)"
        if dist < min_reach - 1e-6:
            return [], f"Quá gần tâm vai (D = {dist:.1f} < {min_reach:.1f} mm)"

        cos_q3 = (r_pos * r_pos + zp * zp - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
        cos_q3 = max(-1.0, min(1.0, cos_q3))
        sin_q3_mag = math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3))

        q1_front = default_q1 if r_pos < 1e-6 else math.degrees(math.atan2(py, px))
        q1_back = q1_front - 180.0 if q1_front > 0.0 else q1_front + 180.0

        raw_branches = [
            (q1_front, +r_pos, -sin_q3_mag, "front_up"),
            (q1_front, +r_pos, +sin_q3_mag, "front_down"),
            (q1_back,  -r_pos, +sin_q3_mag, "back_up"),
            (q1_back,  -r_pos, -sin_q3_mag, "back_down"),
        ]

        sols: List[Tuple[float, float, float, str]] = []
        last_err = "Vượt giới hạn khớp"
        for q1_c, r_signed, s3, tag in raw_branches:
            q3_c = math.degrees(math.atan2(s3, cos_q3))
            phi = math.atan2(zp, r_signed)
            psi = math.atan2(L3 * s3, L2 + L3 * cos_q3)
            q2_c = math.degrees(phi - psi)
            if q2_c < -90.0:
                q2_c += 360.0
            elif q2_c > 270.0:
                q2_c -= 360.0

            if enforce_limits:
                ok_lim, msg_lim = self.check_joint_limits(q1_c, q2_c, q3_c)
                if not ok_lim:
                    last_err = msg_lim
                    continue
            # Tránh trùng lặp nghiệm (khi sin(q3)=0)
            if not any(abs(q1_c - a) < 1e-4 and abs(q2_c - b) < 1e-4 and abs(q3_c - c) < 1e-4 for a, b, c, _ in sols):
                sols.append((q1_c, q2_c, q3_c, tag))

        return sols, ("OK" if sols else last_err)

    def inverse_kinematics(
        self,
        px: float,
        py: float,
        pz: float,
        elbow_up: bool = True,
        default_q1: float = 0.0,
        enforce_limits: bool = True,
    ) -> Tuple[bool, Optional[Tuple[float, float, float]], str]:
        """Giải tích Động học nghịch (IK) ưu tiên nhánh Elbow-Up (q3 <= 0) hoặc Elbow-Down (q3 >= 0)."""
        L1, L2, L3 = self.cfg.L1, self.cfg.L2, self.cfg.L3
        r_pos = math.hypot(px, py)
        zp = pz - L1

        dist = math.hypot(r_pos, zp)
        max_reach = L2 + L3
        min_reach = abs(L2 - L3)
        if dist > max_reach + 1e-6:
            return False, None, f"Ngoài tầm với tối đa (D = {dist:.1f} > {max_reach:.1f} mm)"
        if dist < min_reach - 1e-6:
            return False, None, f"Quá gần tâm vai (D = {dist:.1f} < {min_reach:.1f} mm)"

        cos_q3 = (r_pos * r_pos + zp * zp - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)
        cos_q3 = max(-1.0, min(1.0, cos_q3))
        sin_q3_mag = math.sqrt(max(0.0, 1.0 - cos_q3 * cos_q3))

        q1_front = default_q1 if r_pos < 1e-6 else math.degrees(math.atan2(py, px))
        q1_back = q1_front - 180.0 if q1_front > 0.0 else q1_front + 180.0

        candidates = [
            (q1_front, +r_pos, -sin_q3_mag if elbow_up else +sin_q3_mag),
            (q1_back,  -r_pos, +sin_q3_mag if elbow_up else -sin_q3_mag),
        ]
        last_err = "Vượt giới hạn khớp"
        first_sol = None
        for q1_c, r_signed, s3 in candidates:
            q3_c = math.degrees(math.atan2(s3, cos_q3))
            phi = math.atan2(zp, r_signed)
            psi = math.atan2(L3 * s3, L2 + L3 * cos_q3)
            q2_c = math.degrees(phi - psi)
            if q2_c < -90.0:
                q2_c += 360.0
            elif q2_c > 270.0:
                q2_c -= 360.0
            if first_sol is None:
                first_sol = (q1_c, q2_c, q3_c)
            if not enforce_limits:
                return True, (q1_c, q2_c, q3_c), "OK"
            ok_lim, msg_lim = self.check_joint_limits(q1_c, q2_c, q3_c)
            if ok_lim:
                return True, (q1_c, q2_c, q3_c), "OK"
            last_err = msg_lim

        return False, first_sol, last_err

    def deg_to_pulses(self, q1: float, q2: float, q3: float) -> Tuple[int, int, int]:
        """Quy đổi góc DH (độ) sang xung Encoder mục tiêu cho PID trên STM32 (tính từ mốc HOME)."""
        p1 = int(round(self.cfg.dir1 * (q1 - self.cfg.home_q1) * self.cfg.ppr1 / 360.0))
        p2 = int(round(self.cfg.dir2 * (q2 - self.cfg.home_q2) * self.cfg.ppr2 / 360.0))
        p3 = int(round(self.cfg.dir3 * (q3 - self.cfg.home_q3) * self.cfg.ppr3 / 360.0))
        return p1, p2, p3

    def gripper_deg(self, open_ratio: float) -> int:
        r = max(0.0, min(1.0, float(open_ratio)))
        return int(round(self.cfg.gripper_closed_deg + r * (self.cfg.gripper_open_deg - self.cfg.gripper_closed_deg)))

    # =========================================================================
    # QUỸ ĐẠO ĐA THỨC CUBIC (BẬC 3) & QUINTIC (BẬC 5) THEO xlec05.pdf
    # =========================================================================
    @staticmethod
    def time_scaling(u: float, profile: str = "quintic") -> float:
        u = max(0.0, min(1.0, float(u)))
        if profile == "quintic":
            return 10.0 * (u ** 3) - 15.0 * (u ** 4) + 6.0 * (u ** 5)
        if profile == "cubic":
            return 3.0 * (u ** 2) - 2.0 * (u ** 3)
        return u

    @staticmethod
    def time_scaling_arrays(u: np.ndarray, duration_s: float, profile: str = "quintic") -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Trả về đồng thời (s, s_dot, s_ddot) theo mảng u = t/T ∈ [0, 1]."""
        T = max(1e-4, float(duration_s))
        uc = np.clip(u, 0.0, 1.0)
        if profile == "quintic":
            s = 10.0 * uc**3 - 15.0 * uc**4 + 6.0 * uc**5
            sd = (30.0 * uc**2 - 60.0 * uc**3 + 30.0 * uc**4) / T
            sdd = (60.0 * uc - 180.0 * uc**2 + 120.0 * uc**3) / (T * T)
            return s, sd, sdd
        if profile == "cubic":
            s = 3.0 * uc**2 - 2.0 * uc**3
            sd = (6.0 * uc - 6.0 * uc**2) / T
            sdd = (6.0 - 12.0 * uc) / (T * T)
            return s, sd, sdd
        return uc, np.full_like(uc, 1.0 / T), np.zeros_like(uc)

    @classmethod
    def interpolate_joint_segment(
        cls,
        q_start: Tuple[float, float, float],
        q_end: Tuple[float, float, float],
        steps: int = 30,
        profile: str = "quintic",
    ) -> List[Tuple[float, float, float]]:
        steps = max(1, int(steps))
        out = []
        for i in range(1, steps + 1):
            s = cls.time_scaling(i / steps, profile=profile)
            out.append((
                q_start[0] + (q_end[0] - q_start[0]) * s,
                q_start[1] + (q_end[1] - q_start[1]) * s,
                q_start[2] + (q_end[2] - q_start[2]) * s,
            ))
        return out

    def interpolate_cartesian_segment(
        self,
        p_start: Tuple[float, float, float],
        p_end: Tuple[float, float, float],
        steps: int = 40,
        elbow_up: bool = True,
        profile: str = "quintic",
        q_start_hint: Optional[Tuple[float, float, float]] = None,
        max_jump_deg: float = 28.0,
    ) -> Tuple[bool, List[Tuple[float, float, float]], str]:
        """
        Sinh quỹ đạo đường thẳng Descartes (End-effector Path, xlec05.pdf Slide 28) rồi giải IK liên tục
        ở TỪNG thời điểm t_k, chọn nhánh nghiệm gần nhất với bước trước để tránh nhảy góc đột ngột!
        """
        steps = max(1, int(steps))
        pts: List[Tuple[float, float, float]] = []
        prev_q = q_start_hint
        last_q1 = q_start_hint[0] if q_start_hint is not None else 0.0

        for i in range(1, steps + 1):
            s = self.time_scaling(i / steps, profile=profile)
            x = p_start[0] + (p_end[0] - p_start[0]) * s
            y = p_start[1] + (p_end[1] - p_start[1]) * s
            z = p_start[2] + (p_end[2] - p_start[2]) * s

            sols, msg = self.inverse_kinematics_all(x, y, z, default_q1=last_q1, enforce_limits=True)
            if not sols:
                return False, [], f"Đường thẳng bị chặn tại bước {i}/{steps} ({x:.1f}, {y:.1f}, {z:.1f}): {msg}"

            if prev_q is not None:
                # Chọn nhánh liên tục gần tư thế ngay trước đó nhất!
                best = min(sols, key=lambda c: max(abs(c[0] - prev_q[0]), abs(c[1] - prev_q[1]), abs(c[2] - prev_q[2])))
                jump = max(abs(best[0] - prev_q[0]), abs(best[1] - prev_q[1]), abs(best[2] - prev_q[2]))
                if jump > max_jump_deg:
                    return False, [], (
                        f"Đường thẳng đi quá sát điểm kỳ dị / đảo nhánh đột ngột ({jump:.1f}°/bước) "
                        f"tại ({x:.1f}, {y:.1f}, {z:.1f}) — hãy chuyển sang Joint-space hoặc nâng Z!"
                    )
                chosen = (best[0], best[1], best[2])
            else:
                ok_p, ang_p, msg_p = self.inverse_kinematics(x, y, z, elbow_up=elbow_up, default_q1=last_q1)
                if not ok_p or ang_p is None:
                    return False, [], msg_p
                chosen = ang_p

            prev_q = chosen
            last_q1 = chosen[0]
            pts.append(chosen)

        return True, pts, "OK"
