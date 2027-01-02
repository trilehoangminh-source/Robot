# -*- coding: utf-8 -*-
"""
Bộ nạp & chuẩn hóa mô hình CAD 3D (.STL) chính chủ của robot 3-DOF SPG30E
(hologram94/3DOF-RoboticArm-SPG30E) — TỰ ĐỘNG THÍCH ỨNG theo cả 2 chuẩn DH:
  1. Chuẩn STL Thực / ABC1 (mặc định): O0 tại mặt bàn (z=0), d1=160, a2=100 (KHÔNG giãn Arm.stl!), a3=156.5 mm.
  2. Chuẩn Vở DH / PDF:                O0 tại mặt trên đế (z_bàn=-80), d1=80, a2=127.5, a3=147.5 mm.

Mỗi cấu hình tự sinh bộ đệm nhị phân riêng trong Host/output/mesh_cache/ để chuyển đổi Preset tức thì (< 50 ms).
"""

import os
import struct
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import numpy as np

CACHE_VERSION = 6

HOST_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STL_DIR = os.path.join(os.path.dirname(HOST_DIR), "Hardware", "CAD", "stl")
CACHE_DIR = os.path.join(HOST_DIR, "output", "mesh_cache")


@dataclass
class MeshPart:
    """Một chi tiết 3D đã căn chuẩn vào khung tọa độ cục bộ của khâu gắn nó."""
    name: str
    frame: str                         # 'world', 'T01', 'T02', 'T03', 'T03_jaw'
    verts: np.ndarray                  # (N, 3) float32 tọa độ đỉnh trong khung cục bộ
    faces: np.ndarray                  # (M, 3) int32 chỉ số 3 đỉnh của từng tam giác
    normals: np.ndarray                # (M, 3) float32 pháp tuyến đơn vị hướng ra ngoài
    centroids: np.ndarray              # (M, 3) float32 trọng tâm tam giác trong khung cục bộ
    color: Tuple[int, int, int]        # Màu mặc định (R, G, B) giống bản render CAD 3D
    alert_on_collision: bool = False   # True -> tự động tô ĐỎ khi robot báo va chạm
    jaw_slide_axis: Optional[Tuple[float, float, float]] = None


def _load_stl_triangles(path: str) -> np.ndarray:
    """Đọc file STL (nhị phân hoặc ASCII) thành mảng (M, 3, 3) float64."""
    with open(path, "rb") as f:
        data = f.read()

    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        expected = 84 + tri_count * 50
        if expected == len(data) and tri_count > 0:
            dtype = np.dtype([
                ("normal", "<f4", (3,)),
                ("v0", "<f4", (3,)),
                ("v1", "<f4", (3,)),
                ("v2", "<f4", (3,)),
                ("attr", "<u2"),
            ])
            arr = np.frombuffer(data, dtype=dtype, count=tri_count, offset=84)
            return np.stack([arr["v0"], arr["v1"], arr["v2"]], axis=1).astype(np.float64)

    verts = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            if len(parts) == 4:
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
    arr = np.array(verts, dtype=np.float64)
    return arr.reshape(-1, 3, 3)


def _weld_and_decimate(tris: np.ndarray, cell_mm: float, min_area: float = 0.25) -> Tuple[np.ndarray, np.ndarray]:
    """Rút gọn lưới bằng Vertex-Grid Centroid Clustering: giữ nguyên bề mặt kín, 0 lỗ thủng, trụ tròn mịn."""
    pts = tris.reshape(-1, 3)
    if cell_mm > 0.0:
        q = np.floor(pts / cell_mm + 0.5).astype(np.int64)
        q_min = q.min(axis=0)
        qs = q - q_min
        span = qs.max(axis=0) + 1
        keys = (qs[:, 0] * int(span[1]) + qs[:, 1]) * int(span[2]) + qs[:, 2]
        uniq_keys, inv = np.unique(keys, return_inverse=True)
        n_v = len(uniq_keys)
        counts = np.bincount(inv, minlength=n_v).astype(np.float64)
        verts = np.column_stack([
            np.bincount(inv, weights=pts[:, 0], minlength=n_v) / counts,
            np.bincount(inv, weights=pts[:, 1], minlength=n_v) / counts,
            np.bincount(inv, weights=pts[:, 2], minlength=n_v) / counts,
        ])
        faces = inv.reshape(-1, 3).astype(np.int32)
    else:
        q = np.round(pts, 4)
        _, idx_u, inv = np.unique(q, axis=0, return_index=True, return_inverse=True)
        verts = pts[idx_u]
        faces = inv.reshape(-1, 3).astype(np.int32)

    valid = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    faces = faces[valid]
    if len(faces) == 0:
        return verts.astype(np.float32), faces

    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    areas = 0.5 * np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
    faces = faces[areas >= min_area]

    if len(faces) > 0:
        sorted_f = np.sort(faces, axis=1)
        _, keep_idx = np.unique(sorted_f, axis=0, return_index=True)
        faces = faces[np.sort(keep_idx)]

    used, inv_u = np.unique(faces.reshape(-1), return_inverse=True)
    verts = verts[used]
    faces = inv_u.reshape(-1, 3).astype(np.int32)
    return verts, faces


def _subdivide_large_triangles(verts: np.ndarray, faces: np.ndarray, max_edge_mm: float = 55.0) -> Tuple[np.ndarray, np.ndarray]:
    """Chia nhỏ 1 lần các tam giác mặt phẳng quá lớn để Painter's Depth Sort sắp xếp chiều sâu chuẩn xác."""
    verts_list = verts.tolist()
    cur_faces = faces.tolist()

    for _ in range(1):
        edge_mid: Dict[Tuple[int, int], int] = {}
        next_faces = []
        did_split = False

        def get_mid(a: int, b: int) -> int:
            key = (a, b) if a < b else (b, a)
            if key not in edge_mid:
                pa, pb = verts_list[a], verts_list[b]
                edge_mid[key] = len(verts_list)
                verts_list.append([0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]), 0.5 * (pa[2] + pb[2])])
            return edge_mid[key]

        for f in cur_faces:
            a, b, c = f
            pa, pb, pc = verts_list[a], verts_list[b], verts_list[c]
            dab = ((pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2) ** 0.5
            dbc = ((pb[0] - pc[0]) ** 2 + (pb[1] - pc[1]) ** 2 + (pb[2] - pc[2]) ** 2) ** 0.5
            dca = ((pc[0] - pa[0]) ** 2 + (pc[1] - pa[1]) ** 2 + (pc[2] - pa[2]) ** 2) ** 0.5
            if max(dab, dbc, dca) > max_edge_mm:
                did_split = True
                mab = get_mid(a, b)
                mbc = get_mid(b, c)
                mca = get_mid(c, a)
                next_faces.append([a, mab, mca])
                next_faces.append([mab, b, mbc])
                next_faces.append([mca, mbc, c])
                next_faces.append([mab, mbc, mca])
            else:
                next_faces.append(f)

        cur_faces = next_faces
        if not did_split:
            break

    return np.array(verts_list, dtype=np.float64), np.array(cur_faces, dtype=np.int32)


def _compute_normals_centroids(verts: np.ndarray, faces: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    n = np.cross(v1 - v0, v2 - v0)
    nl = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, np.maximum(nl, 1e-9))
    c = (v0 + v1 + v2) / 3.0
    return n.astype(np.float32), c.astype(np.float32)


def _stretch_arm_z(pts: np.ndarray, target_L2: float) -> np.ndarray:
    """
    Giữ nguyên hình tròn 2 ổ trục của Arm.stl; nếu target_L2 != 100 mm thì chỉ co/giãn đoạn thân phẳng giữa.
    Khi dùng chuẩn STL Thực (L2 = 100.0 mm), delta = 0 -> giữ nguyên bản CAD gốc 100%!
    """
    delta = target_L2 - 100.0
    if abs(delta) < 1e-4:
        return pts
    out = pts.copy()
    z = out[:, 2]
    mid = (z > 27.5) & (z < 70.0)
    hi = z >= 70.0
    out[mid, 2] = 27.5 + (z[mid] - 27.5) * max(0.15, (42.5 + delta) / 42.5)
    out[hi, 2] = z[hi] + delta
    return out


def _build_part_from_stl(
    stl_path: str,
    name: str,
    frame: str,
    transform_fn,
    color: Tuple[int, int, int],
    cell_mm: float,
    min_area: float = 0.35,
    max_edge_mm: float = 55.0,
    alert_on_collision: bool = False,
    jaw_slide_axis: Optional[Tuple[float, float, float]] = None,
) -> MeshPart:
    tris = _load_stl_triangles(stl_path)
    pts_flat = tris.reshape(-1, 3)
    pts_tf = transform_fn(pts_flat)
    tris_tf = pts_tf.reshape(-1, 3, 3)

    verts, faces = _weld_and_decimate(tris_tf, cell_mm=cell_mm, min_area=min_area)
    if max_edge_mm > 0.0 and len(faces) > 0:
        verts, faces = _subdivide_large_triangles(verts, faces, max_edge_mm=max_edge_mm)
    normals, centroids = _compute_normals_centroids(verts, faces)
    return MeshPart(
        name=name,
        frame=frame,
        verts=verts.astype(np.float32),
        faces=faces.astype(np.int32),
        normals=normals,
        centroids=centroids,
        color=color,
        alert_on_collision=alert_on_collision,
        jaw_slide_axis=jaw_slide_axis,
    )


def _build_all_parts(
    stl_dir: str,
    L1: float = 160.0,
    L2: float = 100.0,
    L3: float = 156.5,
    base_box_h: float = 80.0,
    base_origin_at_table: bool = True,
) -> List[MeshPart]:
    """Đọc 9 file STL gốc, căn chỉnh khít với kích thước DH đang chọn (L1, L2, L3, z_table)."""
    def p(fn: str) -> str:
        return os.path.join(stl_dir, fn)

    z_table = 0.0 if base_origin_at_table else -base_box_h
    z_base_top = base_box_h if base_origin_at_table else 0.0
    pillar_h = L1 - z_base_top  # 80.0 mm cho cả 2 chuẩn!

    # Vị trí mặt bích cổ tay End_Effector trong Khung {3} (O2 ở -L3, cổ tay ở 120 - L3)
    # Chuẩn STL Thực (L3=156.5): wrist_x = -36.5 -> Gripper dài 36.3 mm khớp khít 0.0 mm tại O3!
    # Chuẩn Vở DH (L3=147.5):    wrist_x = -27.5 -> Gripper lồng vào cổ tay và đầu kẹp chạm O3!
    wrist_x = 120.0 - L3
    mount_x0 = min(wrist_x, -36.3)  # Đảm bảo đầu ngàm cố định luôn dừng sát O3 (x3 ≈ 0)

    parts: List[MeshPart] = []

    # 1. Hộp đế Base (180×150×80 mm) gắn World {0}: đáy tại z_table, mặt trên tại z_base_top
    if os.path.isfile(p("Base.stl")):
        parts.append(_build_part_from_stl(
            p("Base.stl"),
            name="base",
            frame="world",
            transform_fn=lambda pts: np.column_stack([pts[:, 0] - 90.0, pts[:, 1] - 75.0, pts[:, 2] + z_table]),
            color=(142, 154, 170),
            cell_mm=3.8,
            min_area=0.8,
            max_edge_mm=60.0,
            alert_on_collision=False,
        ))

    # 2. Trụ đế xoay Base_Arm gắn Khung {1} (T01): đáy trụ tại y1 = -pillar_h (z = z_base_top), tâm vai ở O1=(0,0,0)
    if os.path.isfile(p("Base_Arm.stl")):
        parts.append(_build_part_from_stl(
            p("Base_Arm.stl"),
            name="base_arm",
            frame="T01",
            transform_fn=lambda pts: np.column_stack([pts[:, 0], pts[:, 2] - pillar_h, -pts[:, 1]]),
            color=(38, 118, 212),
            cell_mm=3.5,
            min_area=0.6,
            max_edge_mm=45.0,
            alert_on_collision=False,
        ))

    # 3. Nắp chụp bầu motor Vai Cap.stl gắn Khung {1} (T01)
    if os.path.isfile(p("Cap.stl")):
        parts.append(_build_part_from_stl(
            p("Cap.stl"),
            name="cap_shoulder",
            frame="T01",
            transform_fn=lambda pts: np.column_stack([-pts[:, 0], pts[:, 1], 38.0 - pts[:, 2]]),
            color=(166, 98, 214),
            cell_mm=4.2,
            min_area=0.7,
            max_edge_mm=45.0,
            alert_on_collision=False,
        ))

    # 4. Cánh tay trên Arm.stl gắn Khung {2} (T02): tâm vai ở x2=-L2 (O1), tâm khuỷu ở x2=0 (O2)
    if os.path.isfile(p("Arm.stl")):
        def tf_arm(pts: np.ndarray) -> np.ndarray:
            s = _stretch_arm_z(pts, target_L2=L2)
            return np.column_stack([s[:, 2] - L2, -s[:, 0], -35.0 - s[:, 1]])

        parts.append(_build_part_from_stl(
            p("Arm.stl"),
            name="arm",
            frame="T02",
            transform_fn=tf_arm,
            color=(230, 140, 46),
            cell_mm=3.5,
            min_area=0.6,
            max_edge_mm=45.0,
            alert_on_collision=True,
        ))

    # 5. Nắp chụp bầu motor Khuỷu Cap.stl gắn Khung {2} (T02)
    if os.path.isfile(p("Cap.stl")):
        parts.append(_build_part_from_stl(
            p("Cap.stl"),
            name="cap_elbow",
            frame="T02",
            transform_fn=lambda pts: np.column_stack([pts[:, 0], pts[:, 1], pts[:, 2] - 84.0]),
            color=(166, 98, 214),
            cell_mm=4.2,
            min_area=0.7,
            max_edge_mm=45.0,
            alert_on_collision=True,
        ))

    # 6. Cánh tay ngoài End_Effector.stl gắn Khung {3} (T03): ổ khuỷu ở x3=-L3 (O2), mặt phẳng đối xứng z3=0!
    if os.path.isfile(p("End_Effector.stl")):
        parts.append(_build_part_from_stl(
            p("End_Effector.stl"),
            name="end_effector",
            frame="T03",
            transform_fn=lambda pts: np.column_stack([pts[:, 2] - L3, pts[:, 0], pts[:, 1] - 11.0]),
            color=(64, 178, 114),
            cell_mm=2.8,
            min_area=0.5,
            max_edge_mm=45.0,
            alert_on_collision=True,
        ))

    # 7. Bộ tay kẹp SG90 (4 chi tiết STL) gắn lên mặt bích cổ tay, vươn tới đúng O3 (TCP) = (0, 0, 0)
    if os.path.isfile(p("Gripper_Mount.stl")):
        parts.append(_build_part_from_stl(
            p("Gripper_Mount.stl"),
            name="gripper_mount",
            frame="T03",
            transform_fn=lambda pts: np.column_stack([
                (pts[:, 0] + 182.08) + mount_x0,
                pts[:, 2] - 8.2,
                -(pts[:, 1] - 55.0),
            ]),
            color=(68, 168, 108),
            cell_mm=1.2,
            min_area=0.15,
            max_edge_mm=20.0,
            alert_on_collision=True,
        ))

    if os.path.isfile(p("Gripper_Round_gear.stl")):
        gear_x = mount_x0 + 14.5
        parts.append(_build_part_from_stl(
            p("Gripper_Round_gear.stl"),
            name="gripper_round_gear",
            frame="T03",
            transform_fn=lambda pts: np.column_stack([
                (pts[:, 0] + 159.48) + gear_x,
                (pts[:, 2] - 2.42) + 4.5,
                -(pts[:, 1] - 49.11) + 2.0,
            ]),
            color=(172, 102, 224),
            cell_mm=1.2,
            min_area=0.12,
            max_edge_mm=15.0,
            alert_on_collision=False,
        ))

    if os.path.isfile(p("Gripper_Linear_gear.stl")):
        rack_x = mount_x0 + 12.0
        parts.append(_build_part_from_stl(
            p("Gripper_Linear_gear.stl"),
            name="gripper_linear_gear",
            frame="T03_jaw",
            transform_fn=lambda pts: np.column_stack([
                (pts[:, 1] - 20.29) + rack_x,
                (pts[:, 2] - 2.42) - 4.0,
                (pts[:, 0] + 158.40) - 2.5,
            ]),
            color=(236, 152, 54),
            cell_mm=1.2,
            min_area=0.12,
            max_edge_mm=15.0,
            alert_on_collision=False,
            jaw_slide_axis=(0.0, 0.0, 1.0),
        ))

    if os.path.isfile(p("Gripper_Arm.stl")):
        parts.append(_build_part_from_stl(
            p("Gripper_Arm.stl"),
            name="gripper_arm",
            frame="T03_jaw",
            transform_fn=lambda pts: np.column_stack([
                -(pts[:, 1] - 43.65) - 27.0,
                -(pts[:, 2] - 2.4) - 5.5,
                (pts[:, 0] + 152.00) + 6.5,
            ]),
            color=(52, 134, 232),
            cell_mm=0.8,
            min_area=0.08,
            max_edge_mm=15.0,
            alert_on_collision=True,
            jaw_slide_axis=(0.0, 0.0, 1.0),
        ))

    return parts


def load_spg30e_meshes(
    stl_dir: Optional[str] = None,
    L1: float = 160.0,
    L2: float = 100.0,
    L3: float = 156.5,
    base_box_h: float = 80.0,
    base_origin_at_table: bool = True,
    force_rebuild: bool = False,
) -> List[MeshPart]:
    """Nạp bộ mô hình 3D STL khớp kích thước DH hiện hành (tự lưu cache riêng theo bộ kích thước)."""
    if stl_dir is None:
        stl_dir = STL_DIR
    if not os.path.isdir(stl_dir):
        return []

    tag = f"{int(round(L1*10))}_{int(round(L2*10))}_{int(round(L3*10))}_{1 if base_origin_at_table else 0}"
    cache_path = os.path.join(CACHE_DIR, f"spg30e_cache_{tag}.npz")

    if not force_rebuild and os.path.isfile(cache_path):
        try:
            data = np.load(cache_path, allow_pickle=False)
            if int(data["cache_version"]) == CACHE_VERSION:
                n_parts = int(data["n_parts"])
                parts: List[MeshPart] = []
                for i in range(n_parts):
                    pfx = f"p{i}_"
                    slide_flag = int(data[pfx + "has_slide"])
                    slide_axis = tuple(float(v) for v in data[pfx + "slide"]) if slide_flag else None
                    col = tuple(int(v) for v in data[pfx + "color"])
                    parts.append(MeshPart(
                        name=str(data[pfx + "name"]),
                        frame=str(data[pfx + "frame"]),
                        verts=data[pfx + "verts"].astype(np.float32),
                        faces=data[pfx + "faces"].astype(np.int32),
                        normals=data[pfx + "normals"].astype(np.float32),
                        centroids=data[pfx + "centroids"].astype(np.float32),
                        color=(col[0], col[1], col[2]),
                        alert_on_collision=bool(int(data[pfx + "alert"])),
                        jaw_slide_axis=slide_axis,
                    ))
                return parts
        except Exception:
            pass

    parts = _build_all_parts(
        stl_dir,
        L1=L1, L2=L2, L3=L3,
        base_box_h=base_box_h,
        base_origin_at_table=base_origin_at_table,
    )
    if parts:
        save_dict = {
            "cache_version": np.array(CACHE_VERSION, dtype=np.int32),
            "n_parts": np.array(len(parts), dtype=np.int32),
        }
        for i, part in enumerate(parts):
            pfx = f"p{i}_"
            save_dict[pfx + "name"] = np.array(part.name)
            save_dict[pfx + "frame"] = np.array(part.frame)
            save_dict[pfx + "verts"] = part.verts
            save_dict[pfx + "faces"] = part.faces
            save_dict[pfx + "normals"] = part.normals
            save_dict[pfx + "centroids"] = part.centroids
            save_dict[pfx + "color"] = np.array(part.color, dtype=np.int32)
            save_dict[pfx + "alert"] = np.array(1 if part.alert_on_collision else 0, dtype=np.int32)
            if part.jaw_slide_axis is not None:
                save_dict[pfx + "has_slide"] = np.array(1, dtype=np.int32)
                save_dict[pfx + "slide"] = np.array(part.jaw_slide_axis, dtype=np.float32)
            else:
                save_dict[pfx + "has_slide"] = np.array(0, dtype=np.int32)
                save_dict[pfx + "slide"] = np.zeros(3, dtype=np.float32)
        try:
            os.makedirs(CACHE_DIR, exist_ok=True)
            np.savez_compressed(cache_path, **save_dict)
        except Exception:
            pass
    return parts
