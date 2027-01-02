# -*- coding: utf-8 -*-
"""
HOST COMPUTER (BẢN HỢP NHẤT) — PHẦN MỀM ĐIỀU KHIỂN, KIỂM TRA VA CHẠM,
HOẠCH ĐỊNH QUỸ ĐẠO CARTESIAN / JOINT-SPACE, PHÂN TÍCH ĐỒ THỊ THỜI GIAN THỰC
VÀ GIAO TIẾP NHỊ PHÂN UART PROTOCOL V1.0 (115200 bps, 8N1) CHO ROBOT 3-DOF SPG30E ↔ STM32.

Tính năng đầy đủ:
  1. Mô hình 3D Solid từ 9 file STL chính chủ (PyQt5 thuần, không cần MuJoCo) + tự tô ĐỎ khi va chạm
  2. Chuẩn kích thước STL Thực / ABC1 mặc định (gốc O0 mặt bàn: d1=160, a2=100, a3=156.5 mm)
     + nút đổi nhanh sang Chuẩn Vở DH (gốc O0 mặt trên đế: d1=80, a2=127.5, a3=147.5 mm) ở Tab 6
  3. Khóa giới hạn khớp an toàn & CollisionCheck(q) 3 tầng tức thì (< 0.1 ms)
  4. Cả 2 chế độ quỹ đạo mượt Quintic / Cubic:
     - Cartesian (Đường thẳng TCP — giải IK liên tục tại từng thời điểm t_k!)
     - Joint-space (Nội suy góc khớp A -> B)
  5. Tab Đồ thị phân tích (Joints q/q̇/q̈ + chồng JOINT_STATE 0x90 thực tế | TCP XYZ/v/a | TCP Path 3D)
     + Xuất CSV báo cáo & Xuất CSV quỹ đạo UART Protocol V1.0 (tối đa 128 waypoint, rad/ms)
  6. Giao tiếp nhị phân chuẩn UART Protocol V1.0 (115200 bps, 8N1, không flow control):
     - Frame: AA 55 | VER(0x01) | ID | SEQ | LEN | PAYLOAD(LE) | CRC16-CCITT-FALSE(LE)
     - Gửi HEARTBEAT (0x50) mỗi 100 ms; quỹ đạo BEGIN (0x22) -> POINT (0x21) -> START (0x23)
     - Điều khiển tay: SET_JOINT (0x20, rad), GRIPPER (0x30, 0/1), ENABLE/DISABLE, HOME, STOP, RESET_FAULT
     - Giải mã đầy đủ 9 gói tin STM32 -> Host (ACK/NACK/PONG/ROBOT_INFO/STATE_REPLY/JOINT_STATE/CONTROL_DEBUG/FAULT/EVENT)

Chạy chương trình:
    python Host/host_gui.py
"""

import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QRadioButton,
    QSlider,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from robot_model.kinematics import SPG30EConfig, SPG30EKinematics, TrajectoryData
from robot_model.collision_model import SPG30ECollisionChecker
from planning.workspace_planner import SPG30EWorkspacePlanner
from communication.serial_stm32 import (
    STM32UartV1Comm,
    JointStateTelemetry,
    MAX_TRAJECTORY_POINTS,
    decode_fault_flags,
)
from gui.viewport_3d import SPG30E3DViewport
from gui.trajectory_plots import (
    JointPlotsWidget,
    TcpPlotsWidget,
    TcpPath3DWidget,
    export_analysis_csv,
    export_uart_v1_csv,
)

APP_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(APP_DIR, "config.json")
OUTPUT_DIR = os.path.join(APP_DIR, "output")  # file sinh ra khi chạy, không commit
EXPORT_DIR = os.path.join(OUTPUT_DIR, "trajectory_exports")


STYLESHEET = """
QMainWindow, QWidget {
    background-color: #f8fafc;
    color: #0f172a;
    font-family: "Segoe UI", Arial, sans-serif;
    font-size: 9.5pt;
}
QGroupBox {
    background-color: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 6px;
    margin-top: 10px;
    padding-top: 8px;
    font-weight: bold;
    color: #0369a1;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 6px;
    background-color: #ffffff;
}
QLabel, QCheckBox, QRadioButton {
    background-color: transparent;
    color: #0f172a;
}
QTabWidget::pane {
    border: 1px solid #cbd5e1;
    border-radius: 6px;
    background-color: #ffffff;
}
QTabBar::tab {
    background-color: #e2e8f0;
    color: #334155;
    border: 1px solid #cbd5e1;
    border-bottom: none;
    padding: 5px 8px;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
    margin-right: 2px;
    font-weight: bold;
    font-size: 8.8pt;
}
QTabBar::tab:hover { background-color: #cbd5e1; color: #0f172a; }
QTabBar::tab:selected { background-color: #0284c7; color: #ffffff; border-color: #0284c7; }
QPushButton {
    background-color: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 5px;
    padding: 5px 8px;
    color: #0f172a;
    font-weight: 600;
}
QPushButton:hover { background-color: #e0f2fe; border-color: #0284c7; color: #0369a1; }
QPushButton:pressed { background-color: #bae6fd; }
QPushButton#btnPrimary { background-color: #0284c7; border-color: #0369a1; color: #ffffff; }
QPushButton#btnPrimary:hover { background-color: #0369a1; color: #ffffff; }
QPushButton#btnSuccess { background-color: #16a34a; border-color: #15803d; color: #ffffff; }
QPushButton#btnSuccess:hover { background-color: #15803d; color: #ffffff; }
QPushButton#btnDanger  { background-color: #dc2626; border-color: #b91c1c; color: #ffffff; }
QPushButton#btnDanger:hover { background-color: #b91c1c; color: #ffffff; }
QPushButton#btnAccent  { background-color: #7c3aed; border-color: #6d28d9; color: #ffffff; }
QPushButton#btnAccent:hover { background-color: #6d28d9; color: #ffffff; }
QPushButton#btnWarn    { background-color: #d97706; border-color: #b45309; color: #ffffff; }
QPushButton#btnWarn:hover { background-color: #b45309; color: #ffffff; }
QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit, QPlainTextEdit, QTableWidget {
    background-color: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 4px;
    padding: 3px 6px;
    color: #0f172a;
    selection-background-color: #0284c7;
    selection-color: #ffffff;
}
QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus {
    border-color: #0284c7;
}
QComboBox QAbstractItemView {
    background-color: #ffffff;
    color: #0f172a;
    border: 1px solid #cbd5e1;
    selection-background-color: #0284c7;
    selection-color: #ffffff;
}
QTableWidget {
    gridline-color: #e2e8f0;
    alternate-background-color: #f8fafc;
}
QHeaderView::section {
    background-color: #f1f5f9;
    color: #1e293b;
    padding: 4px;
    border: 1px solid #cbd5e1;
    font-weight: bold;
}
QSlider::groove:horizontal { height: 6px; background: #cbd5e1; border-radius: 3px; }
QSlider::sub-page:horizontal { background: #0284c7; border-radius: 3px; }
QSlider::handle:horizontal {
    background: #0284c7;
    border: 2px solid #ffffff;
    width: 14px;
    margin: -5px 0;
    border-radius: 8px;
}
QSplitter::handle { background-color: #e2e8f0; }
"""


class SPG30EHostWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("3-DOF SPG30E Robot Arm — Host Computer (STL 3D | Cartesian & Joint-space | Plots | UART Protocol V1.0)")
        self.resize(1380, 840)

        self.config = self._load_config()
        self.kin = SPG30EKinematics(self.config)
        self.checker = SPG30ECollisionChecker(self.kin)
        self.planner = SPG30EWorkspacePlanner(self.kin, self.checker)
        self.comm = STM32UartV1Comm(
            log_callback=self.append_log,
            state_callback=self._on_stm32_joint_state,
            event_callback=self._on_stm32_event,
            fault_callback=self._on_stm32_fault,
        )

        # Khởi động ở tư thế READY (thoát điểm kỳ dị q3 = 0°)
        self.q1: float = self.config.ready_q1
        self.q2: float = self.config.ready_q2
        self.q3: float = self.config.ready_q3
        self.grip_ratio: float = 1.0
        self._updating_ui: bool = False
        self._last_slider_log_t: float = 0.0

        # Hàng đợi mô phỏng quỹ đạo 3D & đồng bộ con trỏ đồ thị:
        # (q1, q2, q3, grip_ratio, dwell_ticks, traj_idx, send_grip_at_end)
        self.motion_queue: List[Tuple[float, float, float, float, int, int, Optional[bool]]] = []
        self.active_traj: Optional[TrajectoryData] = None
        self._traj_start_wall_t: Optional[float] = None
        self.dwell_remaining: int = 0
        self.waypoints: List[Dict] = []
        self.playback_active: bool = False
        self.playback_idx: int = 0

        self.motion_timer = QTimer(self)
        self.motion_timer.timeout.connect(self._on_motion_tick)

        # Bộ đếm đọc frame UART non-blocking (20 ms, khớp chu kỳ JOINT_STATE 20 ms của STM32!)
        self.rx_timer = QTimer(self)
        self.rx_timer.timeout.connect(self._poll_stm32_rx)
        self.rx_timer.start(20)

        # Bộ đếm HEARTBEAT (0x50) mỗi 100 ms đúng chuẩn UART Protocol V1.0 (timeout 500 ms)
        self.hb_timer = QTimer(self)
        self.hb_timer.timeout.connect(self._on_heartbeat_tick)
        self.hb_timer.start(100)

        self._build_ui()
        self.refresh_ports()
        self._sync_enable_btn()
        self._apply_state(self.q1, self.q2, self.q3, self.grip_ratio, send_uart=False, record_trail=False)
        preset_lbl = "STL Thực / ABC1" if self.config.base_origin_at_table else "Vở DH / PDF"
        self.append_log(
            f"[READY] Host Computer 3-DOF SPG30E — Chuẩn {preset_lbl} "
            f"(d1={self.config.L1:.1f}, a2={self.config.L2:.1f}, a3={self.config.L3:.1f} mm, z_bàn={self.config.z_table:.0f} mm) | UART Protocol V1.0 (115200 8N1)."
        )

    # -------------------- Config --------------------
    def _load_config(self) -> SPG30EConfig:
        if os.path.exists(CONFIG_PATH):
            try:
                with open(CONFIG_PATH, "r", encoding="utf-8") as f:
                    return SPG30EConfig.from_dict(json.load(f))
            except Exception:
                pass
        return SPG30EConfig.preset_stl_real()

    def _save_config(self):
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(self.config.to_dict(), f, indent=2, ensure_ascii=False)
        self.append_log(f"[CONFIG] Đã lưu cấu hình vào {CONFIG_PATH}")

    # -------------------- UI Layout --------------------
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(9, 7, 9, 7)
        root.setSpacing(6)

        root.addLayout(self._build_top_bar())
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(self._build_left_pane())
        splitter.addWidget(self._build_right_pane())
        splitter.setStretchFactor(0, 11)
        splitter.setStretchFactor(1, 10)
        root.addWidget(splitter, stretch=1)

    def _build_top_bar(self) -> QHBoxLayout:
        bar = QHBoxLayout()
        bar.setSpacing(5)

        bar.addWidget(QLabel("UART (8N1):"))
        self.combo_port = QComboBox(); self.combo_port.setMinimumWidth(145)
        bar.addWidget(self.combo_port)

        b_ref = QPushButton("Quét"); b_ref.clicked.connect(self.refresh_ports)
        bar.addWidget(b_ref)

        self.combo_baud = QComboBox(); self.combo_baud.addItems(["115200", "230400", "57600", "9600"])
        self.combo_baud.setFixedWidth(84)
        bar.addWidget(self.combo_baud)

        self.btn_conn = QPushButton("Kết nối UART"); self.btn_conn.setObjectName("btnPrimary")
        self.btn_conn.clicked.connect(self.toggle_connection)
        bar.addWidget(self.btn_conn)

        b_ping = QPushButton("PING")
        b_ping.setToolTip("Gửi lệnh PING (0x01) + GET_INFO (0x02) kiểm tra STM32")
        b_ping.clicked.connect(self.on_ping_info)
        bar.addWidget(b_ping)

        self.btn_enable = QPushButton("ENABLE")
        self.btn_enable.setObjectName("btnWarn")
        self.btn_enable.setToolTip("Bật/Tắt động cơ trên STM32: ENABLE (0x10) / DISABLE (0x11)")
        self.btn_enable.clicked.connect(self.toggle_enable)
        bar.addWidget(self.btn_enable)

        self.lbl_conn = QLabel("● MÔ PHỎNG")
        self.lbl_conn.setStyleSheet("color: #b45309; font-weight: bold; padding: 0 5px;")
        bar.addWidget(self.lbl_conn)

        bar.addStretch(1)

        b_ready = QPushButton("READY"); b_ready.setObjectName("btnSuccess"); b_ready.clicked.connect(self.go_ready)
        b_home = QPushButton("HOME (0x12)"); b_home.setObjectName("btnAccent"); b_home.clicked.connect(self.go_home)
        b_rst = QPushButton("RESET FAULT"); b_rst.clicked.connect(self.send_reset_fault)
        b_stop = QPushButton("DỪNG (0x40)"); b_stop.setObjectName("btnDanger"); b_stop.clicked.connect(self.emergency_stop)
        for b in (b_ready, b_home, b_rst, b_stop):
            bar.addWidget(b)
        return bar

    def _build_left_pane(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 4, 0)
        lay.setSpacing(6)

        vb = QHBoxLayout()
        vb.addWidget(QLabel("Mô phỏng 3D STL SPG30E:"))
        vb.addStretch(1)

        chk_dh = QCheckBox("Trục DH"); chk_dh.setChecked(True)
        chk_dh.toggled.connect(lambda c: self.viewport.set_show_dh_frames(c))
        vb.addWidget(chk_dh)

        chk_ws = QCheckBox("Mây WS"); chk_ws.setChecked(True)
        chk_ws.toggled.connect(lambda c: self.viewport.set_show_workspace_cloud(c))
        vb.addWidget(chk_ws)
        lay.addLayout(vb)

        self.viewport = SPG30E3DViewport(self.config)
        lay.addWidget(self.viewport, stretch=4)

        info = QFrame()
        info.setStyleSheet("background-color: #ffffff; border: 1px solid #cbd5e1; border-radius: 5px;")
        il = QHBoxLayout(info); il.setContentsMargins(8, 4, 8, 4)
        self.lbl_angles = QLabel("q = (0.0°, 65.0°, -55.0°) | (0.00, 1.13, -0.96) rad")
        self.lbl_angles.setFont(QFont("Consolas", 9, QFont.Bold))
        self.lbl_angles.setStyleSheet("color: #0369a1; border: none;")
        self.lbl_pulses = QLabel("Encoder: (0, 433, -367) xung | Grip=OPEN")
        self.lbl_pulses.setFont(QFont("Consolas", 9, QFont.Bold))
        self.lbl_pulses.setStyleSheet("color: #15803d; border: none;")
        il.addWidget(self.lbl_angles); il.addStretch(1); il.addWidget(self.lbl_pulses)
        lay.addWidget(info)

        lg = QGroupBox("UART Protocol V1.0 Monitor (115200 8N1 — AA 55 ... CRC16)")
        ll = QVBoxLayout(lg); ll.setSpacing(4)
        self.txt_log = QPlainTextEdit(); self.txt_log.setReadOnly(True); self.txt_log.setFont(QFont("Consolas", 9))
        self.txt_log.setMaximumHeight(130)
        ll.addWidget(self.txt_log)

        cr = QHBoxLayout()
        self.edit_raw = QLineEdit()
        self.edit_raw.setPlaceholderText("Lệnh nhanh: PING | GET_INFO | GET_STATE | SET 30 60 -45 | GRIP 1 | SIM_STATE 10 50 -40 | hoặc Hex AA 55 ...")
        self.edit_raw.returnPressed.connect(self.send_manual_cmd)
        cr.addWidget(self.edit_raw)
        b_s = QPushButton("Gửi"); b_s.setObjectName("btnPrimary"); b_s.clicked.connect(self.send_manual_cmd)
        b_c = QPushButton("Xóa"); b_c.clicked.connect(self.txt_log.clear)
        cr.addWidget(b_s); cr.addWidget(b_c)
        ll.addLayout(cr)
        lay.addWidget(lg, stretch=2)
        return w

    def _build_right_pane(self) -> QWidget:
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_tab_fk_ik(), "1. FK / IK")
        self.tabs.addTab(self._build_tab_plots(), "2. Đồ thị && CSV")
        self.tabs.addTab(self._build_tab_traj(), "3. Chuỗi điểm")
        self.tabs.addTab(self._build_tab_cspace(), "4. C-Space && WS")
        self.tabs.addTab(self._build_tab_dh(), "5. DH && Kỳ dị")
        self.tabs.addTab(self._build_tab_cfg(), "6. Cấu hình")
        return self.tabs

    # -------------------- Tab 1: FK / IK --------------------
    def _build_tab_fk_ik(self) -> QWidget:
        tab = QWidget(); lay = QVBoxLayout(tab); lay.setSpacing(7)

        fk_g = QGroupBox("Động học Thuận (FK) — Chỉnh trực tiếp q1, q2, q3 (gửi SET_JOINT 0x20 rad)")
        fg = QGridLayout(fk_g)
        self.fk_sliders: List[QSlider] = []
        self.fk_spins: List[QDoubleSpinBox] = []
        lims = self.config.joint_limits()
        for i, name in enumerate(["q1 (Base):", "q2 (Vai):", "q3 (Khuỷu):"]):
            lo, hi = lims[i]
            fg.addWidget(QLabel(name), i, 0)
            bm = QPushButton("-5°"); bm.setFixedWidth(36); bm.clicked.connect(lambda _, idx=i: self._nudge(idx, -5.0))
            fg.addWidget(bm, i, 1)
            sl = QSlider(Qt.Horizontal); sl.setRange(int(lo * 10), int(hi * 10))
            sl.valueChanged.connect(lambda v, idx=i: self._on_fk_slider(idx, v / 10.0))
            sl.sliderReleased.connect(self._on_slider_released)
            self.fk_sliders.append(sl); fg.addWidget(sl, i, 2)
            bp = QPushButton("+5°"); bp.setFixedWidth(36); bp.clicked.connect(lambda _, idx=i: self._nudge(idx, +5.0))
            fg.addWidget(bp, i, 3)
            sp = QDoubleSpinBox(); sp.setRange(lo, hi); sp.setDecimals(1); sp.setSuffix("°"); sp.setFixedWidth(76)
            sp.valueChanged.connect(lambda v, idx=i: self._on_fk_spin(idx, v))
            self.fk_spins.append(sp); fg.addWidget(sp, i, 4)
        lay.addWidget(fk_g)

        ik_g = QGroupBox("Động học Nghịch (IK) && Quỹ đạo (BEGIN 0x22 → POINT 0x21 → START 0x23)")
        il = QVBoxLayout(ik_g); il.setSpacing(6)
        cg = QGridLayout()
        self.sp_x = QDoubleSpinBox(); self.sp_x.setRange(-300, 300); self.sp_x.setSuffix(" mm")
        self.sp_y = QDoubleSpinBox(); self.sp_y.setRange(-300, 300); self.sp_y.setSuffix(" mm")
        self.sp_z = QDoubleSpinBox(); self.sp_z.setRange(-80, 440); self.sp_z.setSuffix(" mm")
        cg.addWidget(QLabel("X:"), 0, 0); cg.addWidget(self.sp_x, 0, 1)
        cg.addWidget(QLabel("Y:"), 0, 2); cg.addWidget(self.sp_y, 0, 3)
        cg.addWidget(QLabel("Z:"), 0, 4); cg.addWidget(self.sp_z, 0, 5)
        il.addLayout(cg)

        mr = QHBoxLayout()
        mr.addWidget(QLabel("Kiểu quỹ đạo:"))
        self.combo_mode = QComboBox()
        self.combo_mode.addItem("Cartesian — Đường thẳng TCP (IK từng lúc)", "cartesian")
        self.combo_mode.addItem("Joint-space — Nội suy góc khớp A → B", "joint")
        mr.addWidget(self.combo_mode, stretch=1)
        mr.addWidget(QLabel("Thời gian T:"))
        self.sp_dur = QDoubleSpinBox(); self.sp_dur.setRange(0.3, 15.0); self.sp_dur.setSingleStep(0.5); self.sp_dur.setValue(2.0); self.sp_dur.setSuffix(" s")
        self.sp_dur.setFixedWidth(74)
        mr.addWidget(self.sp_dur)
        il.addLayout(mr)

        r1 = QHBoxLayout()
        self.rb_up = QRadioButton("Elbow-Up (q3 ≤ 0)"); self.rb_up.setChecked(True)
        self.rb_dn = QRadioButton("Elbow-Down (q3 ≥ 0)")
        self.combo_prof = QComboBox(); self.combo_prof.addItems(["Quintic (Bậc 5)", "Cubic (Bậc 3)"])
        r1.addWidget(self.rb_up); r1.addWidget(self.rb_dn); r1.addWidget(self.combo_prof)
        il.addLayout(r1)

        b_go = QPushButton("▶ Giải IK → Kiểm duyệt Va chạm → Nạp UART V1.0 && Chạy")
        b_go.setObjectName("btnPrimary"); b_go.clicked.connect(self.move_ik_safe)
        il.addWidget(b_go)

        self.lbl_ik_msg = QLabel("Trạng thái: Sẵn sàng (UART Protocol V1.0 — tối đa 128 waypoint/chuyến)")
        self.lbl_ik_msg.setWordWrap(True)
        self.lbl_ik_msg.setStyleSheet("color: #15803d; font-size: 8.8pt; font-weight: 600;")
        il.addWidget(self.lbl_ik_msg)
        lay.addWidget(ik_g)

        gg = QGroupBox("Tay kẹp 1 Servo SG90 — Lệnh GRIPPER (0x30: 0=open, 1=close)")
        gl = QVBoxLayout(gg)
        gr = QHBoxLayout()
        bo = QPushButton("Mở kẹp (OPEN = 0)"); bo.setObjectName("btnSuccess"); bo.clicked.connect(lambda: self.set_grip(1.0))
        bc = QPushButton("Đóng kẹp (CLOSE = 1)"); bc.setObjectName("btnDanger"); bc.clicked.connect(lambda: self.set_grip(0.0))
        gr.addWidget(bo); gr.addWidget(bc); gl.addLayout(gr)
        sr = QHBoxLayout()
        sr.addWidget(QLabel("Mô phỏng mở:"))
        self.sl_grip = QSlider(Qt.Horizontal); self.sl_grip.setRange(0, 100); self.sl_grip.setValue(100)
        self.sl_grip.valueChanged.connect(lambda v: self._on_grip_slider(v))
        self.sl_grip.sliderReleased.connect(self._on_grip_released)
        sr.addWidget(self.sl_grip)
        self.lbl_grip = QLabel("OPEN (0)"); self.lbl_grip.setFixedWidth(92)
        sr.addWidget(self.lbl_grip); gl.addLayout(sr)
        lay.addWidget(gg)
        lay.addStretch(1)
        return tab

    # -------------------- Tab 2: Đồ thị phân tích & Xuất CSV --------------------
    def _build_tab_plots(self) -> QWidget:
        tab = QWidget(); lay = QVBoxLayout(tab); lay.setSpacing(6)

        self.plot_tabs = QTabWidget()
        self.joint_plots = JointPlotsWidget()
        self.tcp_plots = TcpPlotsWidget()
        self.tcp_path_3d = TcpPath3DWidget()
        self.plot_tabs.addTab(self.joint_plots, "Joints (q, q̇, q̈ + 0x90)")
        self.plot_tabs.addTab(self.tcp_plots, "TCP (X, Y, Z, v, a)")
        self.plot_tabs.addTab(self.tcp_path_3d, "TCP Path 3D")
        lay.addWidget(self.plot_tabs, stretch=1)

        self.lbl_traj_stats = QLabel("Chưa có dữ liệu quỹ đạo — hãy chạy IK ở Tab 1 hoặc bấm Demo ở Tab 3.")
        self.lbl_traj_stats.setWordWrap(True)
        self.lbl_traj_stats.setFont(QFont("Consolas", 8))
        self.lbl_traj_stats.setStyleSheet("background-color: #f8fafc; border: 1px solid #cbd5e1; border-radius: 5px; padding: 6px; color: #0f172a;")
        lay.addWidget(self.lbl_traj_stats)

        er = QHBoxLayout()
        b_csv_ana = QPushButton("Xuất CSV Phân tích (q, q̇, q̈, XYZ)")
        b_csv_ana.setObjectName("btnSuccess")
        b_csv_ana.clicked.connect(self.on_export_analysis_csv)

        b_csv_uart = QPushButton("Xuất CSV Quỹ đạo (UART V1.0 — rad)")
        b_csv_uart.setObjectName("btnPrimary")
        b_csv_uart.clicked.connect(self.on_export_uart_csv)

        b_clr_enc = QPushButton("Xóa mẫu JOINT_STATE")
        b_clr_enc.clicked.connect(self.joint_plots.clear_encoder)

        er.addWidget(b_csv_ana); er.addWidget(b_csv_uart); er.addWidget(b_clr_enc)
        lay.addLayout(er)
        return tab

    # -------------------- Tab 3: Chuỗi điểm Gắp & Thả --------------------
    def _build_tab_traj(self) -> QWidget:
        tab = QWidget(); lay = QVBoxLayout(tab); lay.setSpacing(6)

        lbl_hint = QLabel("Chỉnh robot ở Tab 1 tới từng vị trí rồi bấm '+ Lưu điểm', sau đó bấm 'Chạy chuỗi điểm' (hoặc bấm Demo bên dưới). Mỗi đoạn tự nạp BEGIN→POINT→START qua UART V1.0.")
        lbl_hint.setWordWrap(True)
        lbl_hint.setStyleSheet("color: #475569; font-size: 8.8pt;")
        lay.addWidget(lbl_hint)

        tb = QHBoxLayout()
        b_sv = QPushButton("+ Lưu điểm (Save Point)"); b_sv.setObjectName("btnSuccess"); b_sv.clicked.connect(self.save_wp)
        b_dl = QPushButton("Xóa điểm"); b_dl.clicked.connect(self.del_wp)
        b_ca = QPushButton("Xóa hết"); b_ca.clicked.connect(self.clear_wps)
        tb.addWidget(b_sv); tb.addWidget(b_dl); tb.addWidget(b_ca)
        lay.addLayout(tb)

        self.tbl_wp = QTableWidget(0, 6)
        self.tbl_wp.setHorizontalHeaderLabels(["#", "X", "Y", "Z", "q1, q2, q3", "Kẹp"])
        self.tbl_wp.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_wp.setSelectionBehavior(QTableWidget.SelectRows)
        lay.addWidget(self.tbl_wp, stretch=1)

        pr = QHBoxLayout()
        b_pl = QPushButton("▶ Chạy chuỗi điểm an toàn"); b_pl.setObjectName("btnPrimary"); b_pl.clicked.connect(self.play_wps)
        b_demo = QPushButton("Demo: Gắp && Thả (Pick && Place)"); b_demo.setObjectName("btnAccent"); b_demo.clicked.connect(self.run_demo_pick_place)
        self.chk_loop = QCheckBox("Loop")
        pr.addWidget(b_pl); pr.addWidget(b_demo); pr.addWidget(self.chk_loop)
        lay.addLayout(pr)
        return tab

    # -------------------- Tab 4: Quét C-Space & Safe Workspace 3D --------------------
    def _build_tab_cspace(self) -> QWidget:
        tab = QWidget(); lay = QVBoxLayout(tab); lay.setSpacing(8)

        g4 = QGroupBox("Quét Safe C-Space && Chiếu Mây Safe Workspace 3D")
        l4 = QHBoxLayout(g4)
        l4.addWidget(QLabel("Bước góc Δq:"))
        self.combo_dq = QComboBox(); self.combo_dq.addItems(["12° (Rất nhanh ~0.3s)", "10° (Chuẩn ~0.6s)", "5° (Chi tiết ~4s)"])
        self.combo_dq.setCurrentIndex(1)
        l4.addWidget(self.combo_dq)
        b4 = QPushButton("Quét && Vẽ Vùng An Toàn 3D"); b4.setObjectName("btnPrimary"); b4.clicked.connect(self.run_step4_cspace)
        l4.addWidget(b4)
        lay.addWidget(g4)

        self.txt_scan = QPlainTextEdit(); self.txt_scan.setReadOnly(True); self.txt_scan.setFont(QFont("Consolas", 9))
        self.txt_scan.setPlainText(
            "Bấm nút phía trên để máy tính quét toàn bộ các bộ góc (q1, q2, q3)\n"
            "qua hàm kiểm tra va chạm 3 tầng CollisionCheck(q):\n\n"
            "  • Bộ góc AN TOÀN (không chạm bàn, hộp đế, trụ đứng)\n"
            "    → lưu vào file safe_cspace.npz (Bản đồ C-Space).\n"
            "  • Chiếu các góc an toàn qua FK(q) để vẽ đám mây điểm\n"
            "    màu XANH LÁ lên khung 3D (Vùng tay robot với tới — Safe Workspace)!"
        )
        lay.addWidget(self.txt_scan, stretch=1)
        return tab

    # -------------------- Tab 5: DH & Singularity --------------------
    def _build_tab_dh(self) -> QWidget:
        tab = QWidget(); lay = QVBoxLayout(tab); lay.setSpacing(7)
        lay.addWidget(QLabel("Bảng Denavit-Hartenberg (DH) chuẩn — 3-DOF SPG30E:"))
        self.tbl_dh = QTableWidget(3, 5)
        self.tbl_dh.setHorizontalHeaderLabels(["Khớp i", "q_i (°)", "d_i (mm)", "a_i (mm)", "α_i (°)"])
        self.tbl_dh.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_dh.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_dh.setMaximumHeight(125)
        lay.addWidget(self.tbl_dh)

        self.txt_dh = QPlainTextEdit(); self.txt_dh.setReadOnly(True); self.txt_dh.setFont(QFont("Consolas", 9))
        lay.addWidget(self.txt_dh, stretch=1)

        b_cp = QPushButton("Copy Bảng DH + T03 + Jacobian vào Clipboard"); b_cp.setObjectName("btnPrimary")
        b_cp.clicked.connect(self.copy_dh)
        lay.addWidget(b_cp)
        return tab

    # -------------------- Tab 6: Cấu hình & Đổi nhanh 2 chuẩn DH --------------------
    def _build_tab_cfg(self) -> QWidget:
        tab = QWidget(); lay = QVBoxLayout(tab); lay.setSpacing(8)

        pg = QGroupBox("Đổi nhanh Bộ chuẩn kích thước DH && Gốc tọa độ O0")
        pl = QVBoxLayout(pg); pl.setSpacing(6)
        pr = QHBoxLayout()
        b_stl = QPushButton("Chuẩn STL Thực / ABC1 (160 / 100 / 156.5 | Gốc bàn)")
        b_stl.setObjectName("btnPrimary")
        b_stl.clicked.connect(self.apply_preset_stl_real)
        b_book = QPushButton("Chuẩn Vở DH / PDF (80 / 127.5 / 147.5 | Gốc đế)")
        b_book.setObjectName("btnAccent")
        b_book.clicked.connect(self.apply_preset_book_dh)
        pr.addWidget(b_stl); pr.addWidget(b_book)
        pl.addLayout(pr)
        lbl_p = QLabel("• Chuẩn STL Thực / ABC1 (mặc định): đo trực tiếp từ file STL in 3D thật, gốc O0 ở mặt bàn (z_bàn = 0).\n• Chuẩn Vở DH / PDF: khớp các tài liệu PDF & file threedofsim.m, gốc O0 ở mặt trên hộp đế (z_bàn = -80).")
        lbl_p.setWordWrap(True); lbl_p.setStyleSheet("color: #475569; font-size: 8.6pt;")
        pl.addWidget(lbl_p)
        lay.addWidget(pg)

        g = QGroupBox("Thông số khâu (mm), Gốc tọa độ, Encoder PPR && Biên an toàn")
        gl = QGridLayout(g)
        self.cf_l1 = QDoubleSpinBox(); self.cf_l1.setRange(10, 400); self.cf_l1.setDecimals(1); self.cf_l1.setValue(self.config.L1)
        self.cf_l2 = QDoubleSpinBox(); self.cf_l2.setRange(10, 400); self.cf_l2.setDecimals(1); self.cf_l2.setValue(self.config.L2)
        self.cf_l3 = QDoubleSpinBox(); self.cf_l3.setRange(10, 400); self.cf_l3.setDecimals(1); self.cf_l3.setValue(self.config.L3)
        self.cf_ppr = QSpinBox(); self.cf_ppr.setRange(100, 50000); self.cf_ppr.setValue(self.config.ppr1)
        self.cf_mrg = QDoubleSpinBox(); self.cf_mrg.setRange(0, 30); self.cf_mrg.setValue(self.config.safety_margin); self.cf_mrg.setSuffix(" mm")
        self.cf_orig_tbl = QCheckBox("Đặt gốc O0=(0,0,0) tại mặt bàn (z_bàn = 0; bỏ chọn → gốc tại mặt trên hộp đế)")
        self.cf_orig_tbl.setChecked(self.config.base_origin_at_table)

        gl.addWidget(QLabel("d1 / L1 (mm):"), 0, 0); gl.addWidget(self.cf_l1, 0, 1)
        gl.addWidget(QLabel("a2 / L2 (Arm, mm):"), 1, 0); gl.addWidget(self.cf_l2, 1, 1)
        gl.addWidget(QLabel("a3 / L3 (EE + TCP, mm):"), 2, 0); gl.addWidget(self.cf_l3, 2, 1)
        gl.addWidget(QLabel("Encoder PPR (xung/vòng):"), 3, 0); gl.addWidget(self.cf_ppr, 3, 1)
        gl.addWidget(QLabel("Safety Margin δ:"), 4, 0); gl.addWidget(self.cf_mrg, 4, 1)
        gl.addWidget(self.cf_orig_tbl, 5, 0, 1, 2)
        lay.addWidget(g)

        br = QHBoxLayout()
        b_ap = QPushButton("Áp dụng && Lưu config.json"); b_ap.setObjectName("btnSuccess"); b_ap.clicked.connect(self.apply_cfg)
        br.addWidget(b_ap)
        lay.addLayout(br)
        lay.addStretch(1)
        return tab

    # =====================================================================
    # CORE LOGIC & UART PROTOCOL V1.0 HANDLERS
    # =====================================================================
    def append_log(self, msg: str):
        if hasattr(self, "txt_log"):
            self.txt_log.appendPlainText(msg)

    def _sync_enable_btn(self):
        if self.comm.is_enabled:
            self.btn_enable.setText("ENABLED (Tắt)")
            self.btn_enable.setStyleSheet("background-color: #16a34a; border: 1px solid #15803d; color: #ffffff; font-weight: bold;")
        else:
            self.btn_enable.setText("ENABLE (0x10)")
            self.btn_enable.setStyleSheet("background-color: #d97706; border: 1px solid #b45309; color: #ffffff; font-weight: bold;")

    def on_ping_info(self):
        self.comm.send_ping()
        self.comm.send_get_info()
        self.comm.send_get_state()

    def toggle_enable(self):
        if self.comm.is_enabled:
            self.comm.send_disable()
        else:
            self.comm.send_enable()
        self._sync_enable_btn()

    def _on_heartbeat_tick(self):
        if self.comm.is_connected:
            self.comm.send_heartbeat()

    def _poll_stm32_rx(self):
        self.comm.poll_rx()
        self._sync_enable_btn()
        if not self.comm.is_connected and self.btn_conn.text() == "Ngắt kết nối":
            self.btn_conn.setText("Kết nối UART")
            self.lbl_conn.setText("● MÔ PHỎNG")
            self.lbl_conn.setStyleSheet("color: #b45309; font-weight: bold; padding: 0 5px;")

    def _on_stm32_joint_state(self, st: JointStateTelemetry):
        """Nhận gói JOINT_STATE (0x90) / STATE_REPLY (0x84) mỗi 20 ms -> cập nhật trạng thái & đồ thị Encoder!"""
        if self.comm.is_connected:
            col = "#dc2626" if st.state == 0x06 or st.fault_flags else "#15803d"
            self.lbl_conn.setText(f"● {st.state_name} ({self.comm.port_name})")
            self.lbl_conn.setStyleSheet(f"color: {col}; font-weight: bold; padding: 0 5px;")
        if self.active_traj is not None and self._traj_start_wall_t is not None:
            t_rel = max(0.0, min(self.active_traj.duration_s, time.monotonic() - self._traj_start_wall_t))
            self.joint_plots.add_encoder_sample(
                t_rel,
                st.q_deg[0], st.q_deg[1], st.q_deg[2],
                st.dq_deg_s[0], st.dq_deg_s[1], st.dq_deg_s[2],
            )

    def _on_stm32_event(self, ev_code: int, traj_id: int, detail: int):
        if ev_code == 0x01:  # HOMING_DONE
            self._apply_state(self.config.home_q1, self.config.home_q2, self.config.home_q3, 1.0, send_uart=False, record_trail=True)

    def _on_stm32_fault(self, ts_ms: int, fault_mask: int):
        self.stop_motion()
        flts = ", ".join(decode_fault_flags(fault_mask)) or f"0x{fault_mask:04X}"
        self.lbl_conn.setText(f"● FAULT: {flts}")
        self.lbl_conn.setStyleSheet("color: #dc2626; font-weight: bold; padding: 0 5px;")

    def refresh_ports(self):
        self.combo_port.clear()
        ports = self.comm.list_ports()
        if not ports:
            self.combo_port.addItem("(Chưa có cổng COM)", "")
        else:
            for dev, lbl in ports:
                self.combo_port.addItem(lbl, dev)

    def toggle_connection(self):
        if self.comm.is_connected:
            self.comm.disconnect()
            self.btn_conn.setText("Kết nối UART")
            self.lbl_conn.setText("● MÔ PHỎNG")
            self.lbl_conn.setStyleSheet("color: #b45309; font-weight: bold; padding: 0 5px;")
            self._sync_enable_btn()
            return
        port = self.combo_port.currentData()
        if not port:
            QMessageBox.information(self, "Chưa có cổng COM", "Chưa phát hiện cổng UART nối STM32. Bạn vẫn có thể test 100% tính năng & xem frame Hex ở Chế độ Mô phỏng.")
            return
        ok, msg = self.comm.connect(port, int(self.combo_baud.currentText()))
        if ok:
            self.btn_conn.setText("Ngắt kết nối")
            self.lbl_conn.setText(f"● {msg}")
            self.lbl_conn.setStyleSheet("color: #15803d; font-weight: bold; padding: 0 5px;")
            self.comm.send_ping()
            self.comm.send_get_info()
        else:
            QMessageBox.warning(self, "Lỗi kết nối UART", msg)

    def send_manual_cmd(self):
        raw = self.edit_raw.text().strip()
        if not raw:
            return
        up = raw.upper()
        parts = up.split()
        cmd = parts[0]

        if cmd == "PING":
            self.comm.send_ping()
        elif cmd == "GET_INFO":
            self.comm.send_get_info()
        elif cmd == "GET_STATE":
            self.comm.send_get_state()
        elif cmd == "ENABLE":
            self.comm.send_enable(); self._sync_enable_btn()
        elif cmd == "DISABLE":
            self.comm.send_disable(); self._sync_enable_btn()
        elif cmd == "HOME":
            self.go_home()
        elif cmd == "CLEAR":
            self.comm.send_trajectory_clear()
        elif cmd == "STOP":
            self.emergency_stop()
        elif cmd == "RESET_FAULT":
            self.send_reset_fault()
        elif cmd == "GRIP" and len(parts) >= 2:
            close = (parts[1] in ("1", "CLOSE"))
            self.set_grip(0.0 if close else 1.0)
        elif cmd in ("SET", "SET_JOINT") and len(parts) >= 4:
            try:
                q1, q2, q3 = float(parts[1]), float(parts[2]), float(parts[3])
                self._apply_state(q1, q2, q3, send_uart=True)
            except ValueError:
                self.append_log("[ERROR] Cú pháp: SET <q1_deg> <q2_deg> <q3_deg>")
        elif cmd == "SIM_STATE" and len(parts) >= 4:
            try:
                q1, q2, q3 = float(parts[1]), float(parts[2]), float(parts[3])
                self.comm.inject_sim_joint_state((q1, q2, q3))
                self.append_log(f"[SIM RX] Đã bơm thử 1 frame JOINT_STATE (0x90) q=({q1:.1f}°, {q2:.1f}°, {q3:.1f}°)")
            except ValueError:
                self.append_log("[ERROR] Cú pháp: SIM_STATE <q1_deg> <q2_deg> <q3_deg>")
        else:
            ok, msg = self.comm.send_raw_hex(raw)
            if not ok:
                self.append_log(f"[ERROR] {msg}")

    def _apply_state(
        self,
        q1: float,
        q2: float,
        q3: float,
        grip_ratio: Optional[float] = None,
        send_uart: bool = True,
        silent_log: bool = False,
        record_trail: bool = True,
    ):
        self.q1, self.q2, self.q3 = float(q1), float(q2), float(q3)
        if grip_ratio is not None:
            self.grip_ratio = max(0.0, min(1.0, float(grip_ratio)))

        fk = self.kin.forward_kinematics(self.q1, self.q2, self.q3)
        px, py, pz = fk["position"]
        is_safe, col_msg, clear_mm = self.checker.check(self.q1, self.q2, self.q3)
        Jv, det_j, is_sing, sing_msg = self.kin.jacobian_linear(self.q1, self.q2, self.q3)
        pulses = self.kin.deg_to_pulses(self.q1, self.q2, self.q3)
        grip_closed = (self.grip_ratio < 0.5)
        grip_txt = "CLOSE (1)" if grip_closed else "OPEN (0)"

        self._updating_ui = True
        try:
            for idx, val in enumerate((self.q1, self.q2, self.q3)):
                self.fk_spins[idx].setValue(val)
                self.fk_sliders[idx].setValue(int(round(val * 10)))
            self.sp_x.setValue(px); self.sp_y.setValue(py); self.sp_z.setValue(pz)
            self.sl_grip.setValue(int(round(self.grip_ratio * 100)))
            self.lbl_grip.setText(grip_txt)
            r1, r2, r3 = math.radians(self.q1), math.radians(self.q2), math.radians(self.q3)
            self.lbl_angles.setText(f"q = ({self.q1:5.1f}°, {self.q2:5.1f}°, {self.q3:5.1f}°) | ({r1:+.2f}, {r2:+.2f}, {r3:+.2f}) rad")
            self.lbl_pulses.setText(f"Encoder: {pulses} | {grip_txt}")
        finally:
            self._updating_ui = False

        self.viewport.update_robot(
            joints=fk["joints"],
            T01=fk["T01"], T02=fk["T02"], T03=fk["T03"],
            gripper_open_ratio=self.grip_ratio,
            base_box=(self.config.base_box_x, self.config.base_box_y, self.config.base_box_h),
            max_reach=self.config.max_reach,
            is_safe=is_safe,
            collision_msg=col_msg,
            clearance_mm=clear_mm,
            is_singular=is_sing,
            record_trail=record_trail,
            q_deg=(self.q1, self.q2, self.q3),
        )
        self._refresh_dh_tab(fk, Jv, det_j, sing_msg, is_safe, col_msg, clear_mm)

        if send_uart:
            if is_safe:
                self.comm.send_set_joint_deg(self.q1, self.q2, self.q3, silent=silent_log)
            elif not silent_log:
                self.append_log(f"[BLOCKED] Đã chặn gửi SET_JOINT (0x20) do va chạm: {col_msg}")

    def _refresh_dh_tab(self, fk, Jv, det_j, sing_msg, is_safe, col_msg, clear_mm):
        for r_i, row in enumerate(self.kin.dh_table(self.q1, self.q2, self.q3)):
            for c_i, txt in enumerate([f"{row['joint']} ({row['name']})", f"{row['theta']:.2f}", f"{row['d']:.1f}", f"{row['a']:.1f}", f"{row['alpha']:.1f}"]):
                it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter)
                self.tbl_dh.setItem(r_i, c_i, it)

        T = fk["T03"]
        px, py, pz = fk["position"]
        ok_chk, ang_chk, _ = self.kin.inverse_kinematics(px, py, pz, elbow_up=(self.q3 <= 0), default_q1=self.q1, enforce_limits=False)
        err_s = "N/A"
        if ok_chk and ang_chk:
            err = math.dist((px, py, pz), self.kin.forward_kinematics(*ang_chk)["position"])
            err_s = f"IK -> ({ang_chk[0]:.2f}°, {ang_chk[1]:.2f}°, {ang_chk[2]:.2f}°) | Sai số = {err:.6f} mm"

        orig_str = "Mặt bàn (z_bàn = 0 mm)" if self.config.base_origin_at_table else f"Mặt trên hộp đế (z_bàn = -{self.config.base_box_h:.0f} mm)"
        lines = [
            f"Chuẩn DH đang dùng: d1={self.config.L1:.1f}, a2={self.config.L2:.1f}, a3={self.config.L3:.1f} mm | Gốc O0: {orig_str}",
            f"Tầm với hình học: [{self.config.min_reach:.1f}, {self.config.max_reach:.1f}] mm | Giao thức: UART V1.0 (rad, CRC-16)",
            "",
            "Ma trận biến đổi thuần nhất T03 = T01 · T12 · T23:",
            *[f"  [ {T[r,0]:8.4f}  {T[r,1]:8.4f}  {T[r,2]:8.4f}  {T[r,3]:9.3f} ]" for r in range(4)],
            "",
            f"Tọa độ đầu công tác (TCP): Px={px:.2f}, Py={py:.2f}, Pz={pz:.2f} mm",
            f"Đối chiếu FK ↔ IK: {err_s}",
            "",
            "Ma trận Jacobian vận tốc J_v(q) (xlec04.pdf):",
            *[f"  [ {Jv[r,0]:9.2f}  {Jv[r,1]:9.2f}  {Jv[r,2]:9.2f} ]" for r in range(3)],
            f"det(J_v) = {det_j:,.1f}  →  {sing_msg}",
            f"CollisionCheck(q): {col_msg} (độ hở nhỏ nhất = {clear_mm:.1f} mm)",
        ]
        self.txt_dh.setPlainText("\n".join(lines))

    def _update_trajectory_plots(self, traj: TrajectoryData):
        self.active_traj = traj
        self._traj_start_wall_t = time.monotonic()
        self.joint_plots.set_trajectory(traj, clear_encoder=True)
        self.tcp_plots.set_trajectory(traj)
        self.tcp_path_3d.set_trajectory(traj)

        mode_str = "CARTESIAN (Đường thẳng TCP)" if traj.mode == "cartesian" else "JOINT-SPACE (Nội suy khớp)"
        warn_s = f"\n⚠ Lưu ý: {traj.warning_msg}" if traj.warning_msg else ""
        self.lbl_traj_stats.setText(
            f"Chế độ: {mode_str} | {traj.profile.upper()} | T={traj.duration_s:.2f}s ({len(traj.time_s)}/{MAX_TRAJECTORY_POINTS} waypoint UART V1.0)\n"
            f"Tốc độ khớp đỉnh |q̇|: J1={traj.max_qd_deg_s[0]:.1f}, J2={traj.max_qd_deg_s[1]:.1f}, J3={traj.max_qd_deg_s[2]:.1f} °/s  |  "
            f"Gia tốc |q̈|: ({traj.max_qdd_deg_s2[0]:.0f}, {traj.max_qdd_deg_s2[1]:.0f}, {traj.max_qdd_deg_s2[2]:.0f}) °/s²\n"
            f"Tốc độ TCP đỉnh: {traj.max_tcp_speed_mm_s:.1f} mm/s  |  Lệch thẳng AB: {traj.max_line_dev_mm:.2f} mm  |  Độ hở va chạm min: {traj.min_clearance_mm:.1f} mm"
            + warn_s
        )

    # -------------------- Handlers --------------------
    def _on_fk_slider(self, idx: int, val: float):
        if self._updating_ui:
            return
        self.stop_motion()
        qs = [self.q1, self.q2, self.q3]; qs[idx] = val
        now = time.monotonic()
        should_log = (now - self._last_slider_log_t) >= 0.15
        if should_log:
            self._last_slider_log_t = now
        self._apply_state(qs[0], qs[1], qs[2], send_uart=True, silent_log=(not should_log))

    def _on_slider_released(self):
        if self._updating_ui:
            return
        self._last_slider_log_t = time.monotonic()
        self._apply_state(self.q1, self.q2, self.q3, self.grip_ratio, send_uart=True, silent_log=False, record_trail=False)

    def _on_fk_spin(self, idx: int, val: float):
        if self._updating_ui:
            return
        self.stop_motion()
        qs = [self.q1, self.q2, self.q3]; qs[idx] = val
        self._apply_state(qs[0], qs[1], qs[2], send_uart=True)

    def _nudge(self, idx: int, delta: float):
        self.stop_motion()
        lo, hi = self.config.joint_limits()[idx]
        qs = [self.q1, self.q2, self.q3]; qs[idx] = max(lo, min(hi, qs[idx] + delta))
        self._apply_state(qs[0], qs[1], qs[2], send_uart=True)

    def _on_grip_slider(self, val: int):
        if self._updating_ui:
            return
        self._apply_state(self.q1, self.q2, self.q3, val / 100.0, send_uart=False, silent_log=True, record_trail=False)

    def _on_grip_released(self):
        if self._updating_ui:
            return
        self.comm.send_gripper(close=(self.grip_ratio < 0.5))

    def set_grip(self, ratio: float, silent: bool = False):
        self._apply_state(self.q1, self.q2, self.q3, ratio, send_uart=False, silent_log=True, record_trail=False)
        self.comm.send_gripper(close=(self.grip_ratio < 0.5), silent=silent)

    def _profile_name(self) -> str:
        return "quintic" if self.combo_prof.currentIndex() == 0 else "cubic"

    def _traj_mode(self) -> str:
        return str(self.combo_mode.currentData() or "cartesian")

    def _resample_for_uart_v1(self, traj: TrajectoryData) -> Tuple[List[float], List[Tuple[float, float, float]]]:
        """Bảo đảm số điểm <= 128 waypoint theo giới hạn cứng của UART Protocol V1.0."""
        n = len(traj.time_s)
        if n <= MAX_TRAJECTORY_POINTS:
            return traj.time_s.tolist(), [tuple(row.tolist()) for row in traj.q_deg]
        idxs = np.linspace(0, n - 1, MAX_TRAJECTORY_POINTS, dtype=int)
        return traj.time_s[idxs].tolist(), [tuple(traj.q_deg[i].tolist()) for i in idxs]

    def _enqueue_and_upload_traj(
        self,
        traj: TrajectoryData,
        target_grip: float,
        dwell_end: int = 0,
        send_grip_change: Optional[bool] = None,
    ) -> bool:
        """
        Nạp quỹ đạo chuẩn UART V1.0 (BEGIN -> POINT × N -> START) rồi chạy mô phỏng 3D + con trỏ đồ thị song song!
        """
        t_list, q_list = self._resample_for_uart_v1(traj)
        ok_u, tid, msg_u = self.comm.upload_and_start_trajectory(t_list, q_list)
        if not ok_u:
            self.append_log(f"[UART FAIL] {msg_u}")
            return False
        self.append_log(f"[UART V1.0] {msg_u}")

        self._update_trajectory_plots(traj)
        self.viewport.set_planned_trail([p.copy() for p in traj.tcp_mm])
        n = len(traj.time_s)
        for idx in range(1, n):
            q = traj.q_deg[idx]
            is_last = (idx == n - 1)
            gr = target_grip if is_last else self.grip_ratio
            self.motion_queue.append((
                float(q[0]), float(q[1]), float(q[2]),
                gr, dwell_end if is_last else 0,
                idx, send_grip_change if is_last else None,
            ))
        return True

    def move_ik_safe(self):
        self.stop_motion()
        px, py, pz = self.sp_x.value(), self.sp_y.value(), self.sp_z.value()
        mode = self._traj_mode()
        dur = self.sp_dur.value()
        # Chọn dt sao cho số mẫu luôn gọn <= 128 waypoint (tối thiểu 30 ms)
        dt_s = max(0.03, dur / 100.0)
        prefer_up = self.rb_up.isChecked()

        ok, traj, msg = self.planner.plan_timed_trajectory(
            (self.q1, self.q2, self.q3),
            (px, py, pz),
            mode=mode,
            duration_s=dur,
            dt_s=dt_s,
            elbow_up=prefer_up,
            profile=self._profile_name(),
        )
        if not ok or traj is None:
            self.lbl_ik_msg.setText(msg); self.lbl_ik_msg.setStyleSheet("color: #dc2626; font-size: 8.8pt; font-weight: 600;")
            self.append_log(f"[PLAN FAIL] {msg}")
            return

        self.lbl_ik_msg.setText(msg); self.lbl_ik_msg.setStyleSheet("color: #15803d; font-size: 8.8pt; font-weight: 600;")
        self.append_log(f"[PLAN OK] {msg}")
        if self._enqueue_and_upload_traj(traj, target_grip=self.grip_ratio, dwell_end=0):
            self.motion_timer.start(int(round(traj.dt_s * 1000.0)))

    def go_home(self):
        self.stop_motion()
        q_home = (self.config.home_q1, self.config.home_q2, self.config.home_q3)
        self.comm.send_home()
        if self.comm.is_connected:
            self.append_log("[HOME] Đã gửi lệnh HOME (0x12) qua UART V1.0 — chờ EVENT HOMING_DONE (0x01) từ STM32.")
            return
        p_home = self.kin.forward_kinematics(*q_home)["position"]
        ok, traj, msg = self.planner.plan_timed_trajectory(
            (self.q1, self.q2, self.q3), p_home, mode="joint", duration_s=1.2, dt_s=0.03, elbow_up=True, profile="quintic"
        )
        if ok and traj is not None:
            self._update_trajectory_plots(traj)
            self.viewport.set_planned_trail([p.copy() for p in traj.tcp_mm])
            for idx in range(1, len(traj.time_s)):
                q = traj.q_deg[idx]
                self.motion_queue.append((float(q[0]), float(q[1]), float(q[2]), 1.0, 0, idx, None))
            self.motion_timer.start(30)
            self.append_log(f"[HOME] Mô phỏng về tư thế HOME (0°, 0°, 0°) -> P=({p_home[0]:.1f}, {p_home[1]:.1f}, {p_home[2]:.1f}) mm.")
        else:
            self.append_log(f"[HOME WARN] {msg}")

    def go_ready(self):
        self.stop_motion()
        q_r = (self.config.ready_q1, self.config.ready_q2, self.config.ready_q3)
        p_r = self.kin.forward_kinematics(*q_r)["position"]
        ok, traj, _ = self.planner.plan_timed_trajectory(
            (self.q1, self.q2, self.q3), p_r, mode="joint", duration_s=1.2, dt_s=0.03, elbow_up=True, profile="quintic"
        )
        if ok and traj is not None:
            if self._enqueue_and_upload_traj(traj, target_grip=1.0, dwell_end=0):
                self.motion_timer.start(30)
                self.append_log("[READY] Đưa robot về tư thế sẵn sàng làm việc (thoát điểm kỳ dị).")

    def send_reset_fault(self):
        self.comm.send_reset_fault()
        self.append_log("[RESET_FAULT] Đã gửi lệnh xóa cờ lỗi RESET_FAULT (0x41) qua UART V1.0.")

    def emergency_stop(self):
        self.stop_motion()
        self.comm.send_stop()
        self._sync_enable_btn()
        self.append_log("[STOP] Đã gửi lệnh DỪNG KHẨN CẤP STOP (0x40) ưu tiên cao nhất qua UART V1.0!")

    def stop_motion(self):
        self.playback_active = False
        self.motion_queue.clear()
        self.dwell_remaining = 0
        self.motion_timer.stop()

    def _on_motion_tick(self):
        if self.dwell_remaining > 0:
            self.dwell_remaining -= 1
            return
        if not self.motion_queue:
            if self.playback_active:
                self._enqueue_next_wp()
            if not self.motion_queue:
                self.motion_timer.stop()
                return

        q1, q2, q3, gr, dw, tidx, send_grip = self.motion_queue.pop(0)
        self.dwell_remaining = dw
        # Quỹ đạo đã nạp trọn gói qua BEGIN->POINT->START, ở mỗi tick chỉ cập nhật 3D & con trỏ đồ thị (không spam SET_JOINT!)
        self._apply_state(q1, q2, q3, gr, send_uart=False, silent_log=True)
        if send_grip is not None:
            self.comm.send_gripper(close=send_grip)

        if self.active_traj is not None and tidx < len(self.active_traj.time_s):
            t_cur = float(self.active_traj.time_s[tidx])
            self.joint_plots.set_cursor_time(t_cur)
            self.tcp_plots.set_cursor_time(t_cur)
            self.tcp_path_3d.set_cursor_index(tidx)

    # -------------------- Tab 2: Export CSV --------------------
    def on_export_analysis_csv(self):
        if self.active_traj is None:
            QMessageBox.information(self, "Chưa có quỹ đạo", "Hãy chạy 1 quỹ đạo IK ở Tab 1 hoặc bấm Demo ở Tab 3 trước khi xuất CSV!")
            return
        os.makedirs(EXPORT_DIR, exist_ok=True)
        default_p = os.path.join(EXPORT_DIR, f"spg30e_{self.active_traj.mode}_analysis.csv")
        path, _ = QFileDialog.getSaveFileName(self, "Lưu CSV Phân tích Quỹ đạo", default_p, "CSV Files (*.csv)")
        if not path:
            return
        out = export_analysis_csv(self.active_traj, path)
        self.append_log(f"[EXPORT] Đã xuất bảng phân tích (t, q, q̇, q̈, X, Y, Z, v_TCP) → {out}")

    def on_export_uart_csv(self):
        if self.active_traj is None:
            QMessageBox.information(self, "Chưa có quỹ đạo", "Hãy chạy 1 quỹ đạo IK ở Tab 1 hoặc bấm Demo ở Tab 3 trước khi xuất CSV UART V1.0!")
            return
        os.makedirs(EXPORT_DIR, exist_ok=True)
        default_p = os.path.join(EXPORT_DIR, f"uart_v1_trajectory_{self.active_traj.mode}.csv")
        path, _ = QFileDialog.getSaveFileName(self, "Lưu CSV Quỹ đạo chuẩn UART Protocol V1.0", default_p, "CSV Files (*.csv)")
        if not path:
            return
        out_csv, out_mf = export_uart_v1_csv(self.active_traj, path)
        self.append_log(f"[EXPORT UART V1.0] Đã xuất quỹ đạo rad/ms → {out_csv} (+ {os.path.basename(out_mf)})")

    # -------------------- Tab 3: Chuỗi điểm Gắp & Thả --------------------
    def _refresh_wp_table(self):
        self.tbl_wp.setRowCount(len(self.waypoints))
        vis = []
        for i, wp in enumerate(self.waypoints):
            vis.append((wp["x"], wp["y"], wp["z"]))
            for c, txt in enumerate([f"P{i+1}", f"{wp['x']:.0f}", f"{wp['y']:.0f}", f"{wp['z']:.0f}", f"{wp['q1']:.0f}, {wp['q2']:.0f}, {wp['q3']:.0f}", "Mở" if wp["grip"] >= 0.5 else "Đóng"]):
                it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter)
                self.tbl_wp.setItem(i, c, it)
        self.viewport.set_waypoints(vis)

    def save_wp(self):
        px, py, pz = self.kin.forward_kinematics(self.q1, self.q2, self.q3)["position"]
        self.waypoints.append({"x": px, "y": py, "z": pz, "q1": self.q1, "q2": self.q2, "q3": self.q3, "grip": self.grip_ratio})
        self._refresh_wp_table()

    def del_wp(self):
        r = self.tbl_wp.currentRow()
        if 0 <= r < len(self.waypoints):
            self.waypoints.pop(r); self._refresh_wp_table()

    def clear_wps(self):
        self.stop_motion(); self.waypoints.clear(); self._refresh_wp_table()

    def play_wps(self):
        if not self.waypoints:
            QMessageBox.information(self, "Trống", "Hãy lưu ít nhất 1 điểm hoặc bấm Demo!")
            return
        self.stop_motion()
        self.playback_active = True
        self.playback_idx = 0
        self._enqueue_next_wp()
        self.motion_timer.start(30)

    def _enqueue_next_wp(self):
        if self.playback_idx >= len(self.waypoints):
            if self.chk_loop.isChecked():
                self.playback_idx = 0
            else:
                self.playback_active = False
                self.append_log("[PLAY] Hoàn tất chuỗi điểm an toàn!")
                return
        wp = self.waypoints[self.playback_idx]; self.playback_idx += 1
        mode = self._traj_mode()
        dur = max(0.8, min(self.sp_dur.value(), 2.5))
        ok, traj, msg = self.planner.plan_timed_trajectory(
            (self.q1, self.q2, self.q3),
            (wp["x"], wp["y"], wp["z"]),
            mode=mode,
            duration_s=dur,
            dt_s=0.03,
            elbow_up=(wp["q3"] <= 0.0),
            profile=self._profile_name(),
        )
        if (not ok or traj is None) and mode == "cartesian":
            ok, traj, msg = self.planner.plan_timed_trajectory(
                (self.q1, self.q2, self.q3),
                (wp["x"], wp["y"], wp["z"]),
                mode="joint",
                duration_s=dur,
                dt_s=0.03,
                elbow_up=(wp["q3"] <= 0.0),
                profile=self._profile_name(),
            )
            if ok:
                msg = "[Tự chuyển Joint-space] " + msg
        if not ok or traj is None:
            self.append_log(f"[PLAY STOP] Điểm P{self.playback_idx} bị chặn: {msg}")
            self.playback_active = False
            return
        self.append_log(f"[PLAY -> P{self.playback_idx}] {msg}")
        want_close = (wp["grip"] < 0.5)
        cur_close = (self.grip_ratio < 0.5)
        grip_cmd = want_close if (want_close != cur_close) else None
        if not self._enqueue_and_upload_traj(traj, target_grip=wp["grip"], dwell_end=10, send_grip_change=grip_cmd):
            self.playback_active = False

    def run_demo_pick_place(self):
        """Demo chuẩn Pick & Place 6 bước tự thích ứng theo cả Chuẩn STL Thực (z_bàn=0) và Chuẩn Vở DH (z_bàn=-80)."""
        self.stop_motion()
        self.viewport.clear_trail()
        if self.config.base_origin_at_table:
            pts = [
                (145.0, -95.0, 185.0, 1.0),
                (145.0, -95.0, 115.0, 0.0),
                (145.0, -95.0, 205.0, 0.0),
                (145.0, +95.0, 205.0, 0.0),
                (145.0, +95.0, 115.0, 1.0),
                (145.0, +95.0, 185.0, 1.0),
            ]
        else:
            pts = [
                (155.0, -110.0,  95.0, 1.0),
                (155.0, -110.0,  20.0, 0.0),
                (155.0, -110.0, 120.0, 0.0),
                (155.0, +110.0, 120.0, 0.0),
                (155.0, +110.0,  20.0, 1.0),
                (155.0, +110.0, 100.0, 1.0),
            ]
        self.waypoints.clear()
        for x, y, z, gr in pts:
            ok, ang, _ = self.kin.inverse_kinematics(x, y, z, elbow_up=True)
            if ok and ang and self.checker.check(*ang)[0]:
                self.waypoints.append({"x": x, "y": y, "z": z, "q1": ang[0], "q2": ang[1], "q3": ang[2], "grip": gr})
        self._refresh_wp_table()
        self.tabs.setCurrentIndex(2)
        self.play_wps()

    # -------------------- Tab 4: Quét C-Space & Mây Safe Workspace 3D --------------------
    def run_step4_cspace(self):
        dq = [12.0, 10.0, 5.0][self.combo_dq.currentIndex()]
        self.txt_scan.setPlainText(f"Đang quét Safe C-Space & Mây Safe Workspace 3D (Δq = {dq}°)...")
        QApplication.processEvents()
        out_npz = os.path.join(OUTPUT_DIR, "safe_cspace.npz")
        res = self.planner.scan_cspace(step_deg=dq, save_path=out_npz)
        self.viewport.set_workspace_cloud(self.planner.safe_xyz_cloud)
        summary = (
            f"=== KẾT QUẢ QUÉT SAFE C-SPACE & SAFE WORKSPACE 3D ===\n"
            f"Chuẩn kích thước: d1={self.config.L1:.1f}, a2={self.config.L2:.1f}, a3={self.config.L3:.1f} mm (z_bàn={self.config.z_table:.0f} mm)\n"
            f"Kích thước lưới (q1, q2, q3): {res['shape']} (bước Δq = {res['step_deg']}°)\n"
            f"Tổng số bộ góc đã thử:        {res['total_configs']:,}\n"
            f"  • Bộ góc AN TOÀN (C_free):  {res['safe_configs']:,} ({res['safe_ratio_pct']:.1f}%)\n"
            f"  • Bộ góc VA CHẠM (C_obs):   {res['collision_configs']:,}\n"
            f"Đã lưu bản đồ: {out_npz}\n"
            f"Đã vẽ đám mây điểm XANH LÁ (vùng tay với tới) lên khung 3D bên trái!"
        )
        self.txt_scan.setPlainText(summary)
        self.append_log(f"[C-SPACE & WS] Quét xong: {res['safe_configs']}/{res['total_configs']} góc an toàn ({res['safe_ratio_pct']:.1f}%).")

    # -------------------- Tab 5 & 6: DH & Cấu hình Preset --------------------
    def copy_dh(self):
        QApplication.clipboard().setText(self.txt_dh.toPlainText())
        self.append_log("[COPY] Đã sao chép Bảng DH, T03 & Jacobian vào Clipboard!")

    def _apply_new_config(self, new_cfg: SPG30EConfig, log_label: str):
        self.stop_motion()
        self.config = new_cfg
        self.kin.cfg = self.config
        self.planner.safe_mask = None
        self.viewport.set_workspace_cloud(None)
        self.viewport.clear_trail()
        self.viewport.reload_meshes(self.config)

        self.cf_l1.setValue(self.config.L1)
        self.cf_l2.setValue(self.config.L2)
        self.cf_l3.setValue(self.config.L3)
        self.cf_ppr.setValue(self.config.ppr1)
        self.cf_mrg.setValue(self.config.safety_margin)
        self.cf_orig_tbl.setChecked(self.config.base_origin_at_table)

        self._save_config()
        self._apply_state(self.config.ready_q1, self.config.ready_q2, self.config.ready_q3, 1.0, send_uart=False, record_trail=False)
        self.append_log(f"[PRESET] Đã chuyển sang {log_label} (d1={self.config.L1:.1f}, a2={self.config.L2:.1f}, a3={self.config.L3:.1f}, z_bàn={self.config.z_table:.0f} mm).")

    def apply_preset_stl_real(self):
        self._apply_new_config(SPG30EConfig.preset_stl_real(), "Chuẩn STL Thực / ABC1")

    def apply_preset_book_dh(self):
        self._apply_new_config(SPG30EConfig.preset_book_dh(), "Chuẩn Vở DH / PDF")

    def apply_cfg(self):
        self.config.L1 = self.cf_l1.value()
        self.config.L2 = self.cf_l2.value()
        self.config.L3 = self.cf_l3.value()
        self.config.ppr1 = self.config.ppr2 = self.config.ppr3 = self.cf_ppr.value()
        self.config.safety_margin = self.cf_mrg.value()
        self.config.base_origin_at_table = self.cf_orig_tbl.isChecked()
        self.config.preset_name = "STL_REAL" if self.config.base_origin_at_table else "BOOK_DH"
        self._apply_new_config(self.config, "Cấu hình tùy chỉnh")

    def closeEvent(self, event):
        self.stop_motion()
        self.comm.disconnect()
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyleSheet(STYLESHEET)
    win = SPG30EHostWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
