"""Vẽ hệ trục DH trên CAD robot RRR theo quy ước trong AGENTS.md.

Hình chuẩn:  python Hardware/Kinematics/draw_frames.py
Tư thế khác: python Hardware/Kinematics/draw_frames.py --pose 30 60 -90 --out out.png
Kèm bút:     python Hardware/Kinematics/draw_frames.py --pen 100 --out out.png
"""
import argparse
import sys
from pathlib import Path
from unittest import mock

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "Host"))
from robot_model import stl_loader  # noqa: E402
from robot_model.kinematics import SPG30EKinematics  # noqa: E402

# Quy ước hình vẽ: đổi ở đây thì đổi cả AGENTS.md.
AXIS_COLORS = {"x": "#d62828", "y": "#2a9d3a", "z": "#1d5fd6"}
AXIS_LENGTH_MM = 52.0
LABEL_GAP_MM = 10.0
VIEW_AZIMUTH_DEG, VIEW_ELEVATION_DEG = 28.0, 22.0
AXIS_WIDTH_PT, ORIGIN_SIZE_PT, LABEL_SIZE_PT = 2.4, 6.0, 14
LIGHT = np.array([-0.3, 0.6, 0.74])
DPI = 200
MAX_EDGE_MM = 9.0  # lưới đủ mịn để sắp theo chiều sâu không bị sai lớp

# Hệ bút T trong hệ 3: z_T theo -y3 (ra ngòi), x_T // x3, y_T // z3.
PEN_ROTATION = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])


def pastel(rgb):
    return (0.51 + 0.45 * np.asarray(rgb) / 255) * 0.55 + 0.45


def subdivide(tris):
    """Chia 4 các tam giác có cạnh dài hơn MAX_EDGE_MM."""
    done = []
    while len(tris):
        edge = np.linalg.norm(tris - np.roll(tris, -1, axis=1), axis=2).max(axis=1)
        done.append(tris[edge <= MAX_EDGE_MM])
        a, b, c = np.moveaxis(tris[edge > MAX_EDGE_MM], 1, 0)
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        tris = np.concatenate([np.stack(t, axis=1) for t in
                               ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    return np.concatenate(done)


def load_parts():
    """Trả về [(frame, tam giác, màu)], dùng phép đặt chi tiết của Host nhưng giữ lưới STL gốc."""
    def full_mesh(path, name, frame, transform_fn, color, **_):
        points = stl_loader._load_stl_triangles(path).reshape(-1, 3)
        return frame, subdivide(transform_fn(points).reshape(-1, 3, 3)), pastel(color)

    with mock.patch.object(stl_loader, "_build_part_from_stl", full_mesh):
        parts = stl_loader._build_all_parts(stl_loader.STL_DIR)
    if not parts:
        raise FileNotFoundError(f"Không có STL trong {stl_loader.STL_DIR}")
    return parts


def view_matrix():
    az, el = np.radians([VIEW_AZIMUTH_DEG, VIEW_ELEVATION_DEG])
    ca, sa, ce, se = np.cos(az), np.sin(az), np.cos(el), np.sin(el)
    return (np.array([[1, 0, 0], [0, se, ce], [0, -ce, se]])
            @ np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]]))


def draw(pose_deg, out, pen_mm=None):
    fk = SPG30EKinematics().forward_kinematics(*pose_deg)
    frames = [("0", np.eye(4)), ("1", fk["T01"]), ("2", fk["T02"]), ("3", fk["T03"])]
    placed = {"world": np.eye(4), "T01": fk["T01"], "T02": fk["T02"],
              "T03": fk["T03"], "T03_jaw": fk["T03"]}
    view = view_matrix()

    def project(point):
        return (view @ point)[:2]

    polys, depths, colors = [], [], []
    for frame, tris, color in load_parts():
        pose = placed[frame]
        seen = (tris @ pose[:3, :3].T + pose[:3, 3]) @ view.T
        normal = np.cross(seen[:, 1] - seen[:, 0], seen[:, 2] - seen[:, 0])
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-9)
        front = normal[:, 2] > 0
        shade = 0.72 + 0.28 * np.clip(normal[front] @ LIGHT, -1, 1)
        polys.append(seen[front][:, :, :2])
        depths.append(seen[front][:, :, 2].mean(axis=1))
        colors.append(np.clip(color * shade[:, None], 0, 1))
    order = np.argsort(np.concatenate(depths))
    colors = np.concatenate(colors)[order]

    fig, ax = plt.subplots(figsize=(9, 6.5))
    ax.add_collection(PolyCollection(np.concatenate(polys)[order], facecolors=colors,
                                     edgecolors=colors, linewidths=0.3))
    if pen_mm is not None:
        tool = np.eye(4)
        tool[:3, :3] = PEN_ROTATION
        tool[1, 3] = -pen_mm
        tip = fk["T03"] @ tool
        frames.append(("T", tip))
        ax.plot(*zip(project(fk["T03"][:3, 3]), project(tip[:3, 3])), color="#333333", lw=5)

    box = dict(fc="white", ec="none", alpha=0.8, pad=0.6)
    for name, pose in frames:
        origin = project(pose[:3, 3])
        for column, axis in enumerate("xyz"):
            end = project(pose[:3, 3] + AXIS_LENGTH_MM * pose[:3, column])
            arrow = dict(arrowstyle="-|>", color=AXIS_COLORS[axis], lw=AXIS_WIDTH_PT,
                         shrinkA=0, shrinkB=0)
            ax.annotate("", end, origin, arrowprops=arrow, zorder=9)
            length = np.linalg.norm(end - origin)
            if length > 1:  # trục chĩa thẳng vào mắt thì không có hướng để đặt nhãn
                ax.text(*(end + (end - origin) / length * LABEL_GAP_MM), f"${axis}_{name}$",
                        color=AXIS_COLORS[axis], fontsize=LABEL_SIZE_PT, ha="center",
                        va="center", zorder=10, bbox=box)
                ax.plot(*(end + (end - origin) / length * 2 * LABEL_GAP_MM), alpha=0, marker=".")
        ax.plot(*origin, "ko", ms=ORIGIN_SIZE_PT, zorder=11)
        ax.text(*(origin + [-10, -12]), f"$O_{name}$", fontsize=LABEL_SIZE_PT - 1,
                ha="center", va="center", zorder=10, bbox=box)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.axis("off")
    fig.savefig(out, dpi=DPI, bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--pose", nargs=3, type=float, default=(0.0, 0.0, 0.0), metavar=("Q1", "Q2", "Q3"), help="góc khớp, độ")
    cli.add_argument("--pen", type=float, metavar="H", help="khoảng cách O3 tới ngòi bút, mm")
    cli.add_argument("--out", default=str(HERE / "rrr_frames_reference.png"))
    args = cli.parse_args()
    draw(args.pose, args.out, args.pen)
