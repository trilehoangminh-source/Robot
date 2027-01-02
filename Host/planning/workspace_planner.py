# -*- coding: utf-8 -*-
"""
Module Quét Bản đồ An toàn (Safe C-Space & Mây điểm Safe Workspace 3D)
và Hoạch định Quỹ đạo mượt theo thời gian thực cho CẢ 2 CHẾ ĐỘ:
  1. Cartesian / Task-space (Đường thẳng đầu công tác TCP — giải IK liên tục tại MỖI thời điểm t_k!)
  2. Joint-space (Nội suy mượt góc khớp q_A -> q_B bằng Quintic / Cubic)

Tự động tính đầy đủ vận tốc/gia tốc khớp (q̇, q̈), tọa độ/tốc độ/gia tốc đầu kẹp (TCP),
độ lệch khỏi đường thẳng và kiểm tra va chạm 100% trước khi gửi STM32.
"""

import math
import os
from typing import Dict, List, Optional, Tuple
import numpy as np

from robot_model.kinematics import SPG30EKinematics, TrajectoryData
from robot_model.collision_model import SPG30ECollisionChecker


class SPG30EWorkspacePlanner:
    """Quét Safe C-Space + Safe Workspace 3D và Hoạch định Quỹ đạo Cartesian / Joint-space."""

    def __init__(self, kin: SPG30EKinematics, checker: SPG30ECollisionChecker):
        self.kin = kin
        self.checker = checker

        self.q1_grid: Optional[np.ndarray] = None
        self.q2_grid: Optional[np.ndarray] = None
        self.q3_grid: Optional[np.ndarray] = None
        self.safe_mask: Optional[np.ndarray] = None
        self.clearance_map: Optional[np.ndarray] = None
        self.safe_xyz_cloud: Optional[np.ndarray] = None

    def scan_cspace(self, step_deg: float = 10.0, save_path: Optional[str] = None) -> Dict:
        """Quét lưới 3D (q1, q2, q3) bằng CollisionCheck(q) -> lưu safe_cspace.npz & đám mây điểm xanh 3D."""
        (q1_lo, q1_hi), (q2_lo, q2_hi), (q3_lo, q3_hi) = self.kin.cfg.joint_limits()
        q1_arr = np.arange(q1_lo, q1_hi + 1e-6, step_deg, dtype=float)
        q2_arr = np.arange(q2_lo, q2_hi + 1e-6, step_deg, dtype=float)
        q3_arr = np.arange(q3_lo, q3_hi + 1e-6, step_deg, dtype=float)

        n1, n2, n3 = len(q1_arr), len(q2_arr), len(q3_arr)
        safe = np.zeros((n1, n2, n3), dtype=bool)
        clear = np.full((n1, n2, n3), -1.0, dtype=np.float32)
        xyz_list = []

        for i, q1 in enumerate(q1_arr):
            for j, q2 in enumerate(q2_arr):
                for k, q3 in enumerate(q3_arr):
                    ok, _, cl = self.checker.check(float(q1), float(q2), float(q3))
                    safe[i, j, k] = ok
                    clear[i, j, k] = cl
                    if ok:
                        fk = self.kin.forward_kinematics(float(q1), float(q2), float(q3))
                        xyz_list.append(fk["position"])

        self.q1_grid, self.q2_grid, self.q3_grid = q1_arr, q2_arr, q3_arr
        self.safe_mask = safe
        self.clearance_map = clear
        self.safe_xyz_cloud = np.array(xyz_list, dtype=float) if xyz_list else np.zeros((0, 3), dtype=float)

        if save_path:
            os.makedirs(os.path.dirname(save_path), exist_ok=True)
            np.savez_compressed(
                save_path,
                q1_grid=q1_arr,
                q2_grid=q2_arr,
                q3_grid=q3_arr,
                safe_mask=safe,
                clearance_map=clear,
                safe_xyz_cloud=self.safe_xyz_cloud,
            )

        total = int(safe.size)
        safe_cnt = int(np.sum(safe))
        return {
            "shape": (n1, n2, n3),
            "step_deg": step_deg,
            "total_configs": total,
            "safe_configs": safe_cnt,
            "collision_configs": total - safe_cnt,
            "safe_ratio_pct": (100.0 * safe_cnt / total) if total else 0.0,
            "xyz_points": len(self.safe_xyz_cloud),
        }

    def verify_trajectory(
        self,
        q_path: List[Tuple[float, float, float]],
        substep_deg: float = 2.0,
    ) -> Tuple[bool, int, str, float]:
        """Kiểm duyệt va chạm liên tục trên toàn bộ chuỗi điểm quỹ đạo (trả về cả min_clearance_mm)."""
        if not q_path:
            return False, -1, "Quỹ đạo rỗng", -1.0

        min_clear = float("inf")
        for idx, q in enumerate(q_path):
            ok, reason, cl = self.checker.check(*q)
            if not ok:
                return False, idx, f"Va chạm tại bước {idx + 1}: {reason}", cl
            min_clear = min(min_clear, cl)

            if idx > 0:
                prev = q_path[idx - 1]
                max_delta = max(abs(q[0] - prev[0]), abs(q[1] - prev[1]), abs(q[2] - prev[2]))
                if max_delta > substep_deg:
                    n_sub = int(math.ceil(max_delta / substep_deg))
                    for s_i in range(1, n_sub):
                        u = s_i / n_sub
                        qm = (
                            prev[0] + (q[0] - prev[0]) * u,
                            prev[1] + (q[1] - prev[1]) * u,
                            prev[2] + (q[2] - prev[2]) * u,
                        )
                        ok_m, reason_m, cl_m = self.checker.check(*qm)
                        if not ok_m:
                            return False, idx, f"Va chạm giữa bước {idx}→{idx + 1}: {reason_m}", cl_m
                        min_clear = min(min_clear, cl_m)

        return True, -1, "Quỹ đạo an toàn 100%", float(min_clear)

    def _package_trajectory(
        self,
        mode: str,
        profile: str,
        duration_s: float,
        time_s: np.ndarray,
        q_arr: np.ndarray,
        p_start: np.ndarray,
        p_goal: np.ndarray,
        min_clear: float,
        analytic_q_derivs: Optional[Tuple[np.ndarray, np.ndarray]] = None,
    ) -> TrajectoryData:
        """Tính vận tốc/gia tốc khớp, tọa độ/tốc độ/gia tốc TCP, độ lệch đường thẳng và cảnh báo động học."""
        dt = float(time_s[1] - time_s[0]) if len(time_s) > 1 else 0.03
        u = time_s / max(duration_s, 1e-4)
        s, _, _ = self.kin.time_scaling_arrays(u, duration_s, profile=profile)

        if analytic_q_derivs is not None:
            qd, qdd = analytic_q_derivs
        else:
            qd = np.gradient(q_arr, dt, axis=0)
            qdd = np.gradient(qd, dt, axis=0)
            # Đảm bảo vận tốc đầu/cuối mượt khi dùng Quintic/Cubic trên biên
            if profile in ("quintic", "cubic") and len(qd) >= 3:
                qd[0] = 0.0
                qd[-1] = 0.0

        tcp_mm = np.array([self.kin.forward_kinematics(*q)["position"] for q in q_arr], dtype=float)
        tcp_ref = p_start[None, :] + s[:, None] * (p_goal - p_start)[None, :]

        v_tcp = np.gradient(tcp_mm, dt, axis=0)
        a_tcp = np.gradient(v_tcp, dt, axis=0)
        if profile in ("quintic", "cubic") and len(v_tcp) >= 3:
            v_tcp[0] = 0.0
            v_tcp[-1] = 0.0
        tcp_speed = np.linalg.norm(v_tcp, axis=1)
        tcp_accel = np.linalg.norm(a_tcp, axis=1)

        # Độ lệch vuông góc lớn nhất so với đoạn thẳng AB
        ab = p_goal - p_start
        ab_len = float(np.linalg.norm(ab))
        if ab_len > 1e-6:
            ab_u = ab / ab_len
            vecs = tcp_mm - p_start[None, :]
            proj = np.outer(vecs @ ab_u, ab_u)
            max_dev = float(np.max(np.linalg.norm(vecs - proj, axis=1)))
        else:
            max_dev = 0.0

        max_qd = tuple(float(np.max(np.abs(qd[:, j]))) for j in range(3))
        max_qdd = tuple(float(np.max(np.abs(qdd[:, j]))) for j in range(3))
        vmax_lim = self.kin.cfg.vmax_tuple()
        amax_lim = self.kin.cfg.amax_tuple()

        warns = []
        for j in range(3):
            if max_qd[j] > vmax_lim[j]:
                warns.append(f"J{j+1} vượt vmax ({max_qd[j]:.1f}>{vmax_lim[j]:.0f}°/s)")
            if max_qdd[j] > amax_lim[j]:
                warns.append(f"J{j+1} vượt amax ({max_qdd[j]:.1f}>{amax_lim[j]:.0f}°/s²)")

        # Kiểm tra kỳ dị dọc quỹ đạo
        if any(self.kin.jacobian_linear(*q)[2] for q in q_arr[::max(1, len(q_arr)//20)]):
            warns.append("Đi gần điểm kỳ dị")

        return TrajectoryData(
            mode=mode,
            profile=profile,
            duration_s=float(duration_s),
            dt_s=dt,
            time_s=time_s,
            q_deg=q_arr,
            qd_deg_s=qd,
            qdd_deg_s2=qdd,
            tcp_mm=tcp_mm,
            tcp_ref_mm=tcp_ref,
            tcp_speed_mm_s=tcp_speed,
            tcp_accel_mm_s2=tcp_accel,
            max_line_dev_mm=max_dev,
            min_clearance_mm=min_clear,
            max_qd_deg_s=(max_qd[0], max_qd[1], max_qd[2]),
            max_qdd_deg_s2=(max_qdd[0], max_qdd[1], max_qdd[2]),
            max_tcp_speed_mm_s=float(np.max(tcp_speed)) if len(tcp_speed) else 0.0,
            warning_msg="; ".join(warns),
        )

    def plan_timed_trajectory(
        self,
        q_start: Tuple[float, float, float],
        target_xyz: Tuple[float, float, float],
        mode: str = "cartesian",
        duration_s: float = 2.0,
        dt_s: float = 0.03,
        elbow_up: bool = True,
        profile: str = "quintic",
    ) -> Tuple[bool, Optional[TrajectoryData], str]:
        """
        Hoạch định quỹ đạo đầy đủ theo thời gian thực cho CẢ 2 CHẾ ĐỘ:
          - mode='cartesian': Nối đường thẳng TCP A -> B, giải IK liên tục tại MỖI thời điểm t_k!
          - mode='joint':     Giải IK cho điểm B (tự đổi nhánh nếu va chạm), nội suy góc khớp mượt A -> B!
        """
        duration_s = max(0.2, float(duration_s))
        dt_s = max(0.01, float(dt_s))
        steps = max(12, int(round(duration_s / dt_s)))
        time_s = np.linspace(0.0, duration_s, steps + 1, dtype=float)

        ok_s, msg_s, _ = self.checker.check(*q_start)
        if not ok_s:
            return False, None, f"Tư thế xuất phát đang va chạm: {msg_s}"

        p_start = np.array(self.kin.forward_kinematics(*q_start)["position"], dtype=float)
        p_goal = np.array(target_xyz, dtype=float)

        if mode == "cartesian":
            ok_c, q_steps, msg_c = self.kin.interpolate_cartesian_segment(
                tuple(p_start.tolist()),
                tuple(p_goal.tolist()),
                steps=steps,
                elbow_up=elbow_up,
                profile=profile,
                q_start_hint=q_start,
            )
            if not ok_c:
                return False, None, msg_c
            full_q = [q_start] + q_steps
            ok_v, _, msg_v, min_cl = self.verify_trajectory(full_q)
            if not ok_v:
                return False, None, f"Quỹ đạo đường thẳng (Cartesian) bị chặn: {msg_v}"

            traj = self._package_trajectory(
                mode="cartesian",
                profile=profile,
                duration_s=duration_s,
                time_s=time_s,
                q_arr=np.array(full_q, dtype=float),
                p_start=p_start,
                p_goal=p_goal,
                min_clear=min_cl,
            )
            msg_ok = (
                f"Cartesian đường thẳng ({profile.upper()}, T={duration_s:.1f}s, {len(full_q)} mẫu) "
                f"— Lệch thẳng {traj.max_line_dev_mm:.2f} mm, AN TOÀN 100%"
            )
            return True, traj, msg_ok

        # --- JOINT-SPACE MODE ---
        ok_ik, q_goal, msg_ik = self.kin.inverse_kinematics(*target_xyz, elbow_up=elbow_up, default_q1=q_start[0])
        if ok_ik and q_goal is not None and not self.checker.check(*q_goal)[0]:
            ok2, q_goal2, _ = self.kin.inverse_kinematics(*target_xyz, elbow_up=(not elbow_up), default_q1=q_start[0])
            if ok2 and q_goal2 is not None and self.checker.check(*q_goal2)[0]:
                ok_ik, q_goal = ok2, q_goal2

        if not ok_ik or q_goal is None:
            return False, None, f"Lỗi IK: {msg_ik}"

        ok_g, msg_g, _ = self.checker.check(*q_goal)
        if not ok_g:
            return False, None, f"Điểm đích bị va chạm: {msg_g}"

        u = time_s / duration_s
        s, sd, sdd = self.kin.time_scaling_arrays(u, duration_s, profile=profile)
        qa = np.array(q_start, dtype=float)
        qb = np.array(q_goal, dtype=float)
        dq = qb - qa
        q_arr = qa[None, :] + s[:, None] * dq[None, :]
        qd_arr = sd[:, None] * dq[None, :]
        qdd_arr = sdd[:, None] * dq[None, :]

        full_q = [tuple(row.tolist()) for row in q_arr]
        ok_v, _, msg_v, min_cl = self.verify_trajectory(full_q)
        if not ok_v:
            return False, None, f"Quỹ đạo Joint-space bị chặn: {msg_v}"

        traj = self._package_trajectory(
            mode="joint",
            profile=profile,
            duration_s=duration_s,
            time_s=time_s,
            q_arr=q_arr,
            p_start=p_start,
            p_goal=p_goal,
            min_clear=min_cl,
            analytic_q_derivs=(qd_arr, qdd_arr),
        )
        msg_ok = (
            f"Joint-space ({profile.upper()}, T={duration_s:.1f}s, {len(full_q)} mẫu) "
            f"— Độ cong TCP {traj.max_line_dev_mm:.1f} mm, AN TOÀN 100%"
        )
        return True, traj, msg_ok

    def plan_collision_free_path(
        self,
        q_start: Tuple[float, float, float],
        q_goal: Tuple[float, float, float],
        steps_per_seg: int = 28,
        profile: str = "quintic",
    ) -> Tuple[bool, List[Tuple[float, float, float]], str]:
        """Hàm tương thích ngược cho các chuyển động góc-tới-góc nhanh (HOME, READY, chuỗi điểm)."""
        ok_s, msg_s, _ = self.checker.check(*q_start)
        if not ok_s:
            return False, [], f"Điểm xuất phát bị va chạm: {msg_s}"
        ok_g, msg_g, _ = self.checker.check(*q_goal)
        if not ok_g:
            return False, [], f"Điểm đích bị va chạm: {msg_g}"

        traj = self.kin.interpolate_joint_segment(q_start, q_goal, steps=steps_per_seg, profile=profile)
        ok_t, _, msg_t, _ = self.verify_trajectory([q_start] + traj)
        if not ok_t:
            return False, [], f"Quỹ đạo bị chặn do va chạm: {msg_t}"

        return True, traj, f"Quỹ đạo mượt ({profile.upper()}) — An toàn 100%"
