# Host Computer (Bản Hợp Nhất) — Robot 3-DOF SPG30E ↔ STM32 (UART Protocol V1.0)

Phần mềm điều khiển, mô phỏng 3D Solid từ **9 file STL SolidWorks chính chủ**, kiểm tra va chạm 3 tầng tức thì, hoạch định quỹ đạo **Cartesian (đường thẳng đầu công tác — giải IK từng thời điểm)** & **Joint-space**, vẽ **3 bộ đồ thị phân tích + phản hồi `JOINT_STATE` (0x90)**, xuất **CSV** và giao tiếp nhị phân chuẩn **UART Protocol V1.0 (115200 bps, 8N1)**.

> **Không cần cài MuJoCo, không cần Matplotlib** — chỉ cần `PyQt5`, `numpy`, `pyserial` (chạy mượt 40–60 FPS trên Windows).

## Chạy chương trình
```powershell
python host_gui.py
```

## Hai chuẩn kích thước DH tích hợp sẵn (đổi 1 click trong Tab `6. Cấu hình`)
1. **Chuẩn STL Thực / ABC1 (Mặc định — khớp 100% file STL in 3D thật & `ABC1/07_forward_kinematics.py`, sai số $< 10^{-13}\text{ mm}$):**
   - Gốc $O_0 = (0, 0, 0)$ đặt tại **mặt bàn** ($z_{\text{bàn}} = 0\text{ mm}$, hộp đế $z \in [0, 80]\text{ mm}$).
   - $d_1 = 160.0\text{ mm}$ (80 đế + 80 trụ), $a_2 = 100.0\text{ mm}$ (tâm-tâm `Arm.stl` thật), $a_3 = 156.5\text{ mm}$ (120 `End_Effector.stl` + 36.5 đầu kẹp TCP).
   - Tầm với: $[56.5,\; 256.5]\text{ mm}$. `HOME (0°, 0°, 0°)` $\to (256.5,\; 0.0,\; 160.0)\text{ mm}$.
2. **Chuẩn Vở DH / PDF (`threedofsim.m`):**
   - Gốc $O_0 = (0, 0, 0)$ đặt tại **mặt trên hộp đế** ($z_{\text{bàn}} = -80\text{ mm}$).
   - $d_1 = 80.0\text{ mm},\; a_2 = 127.5\text{ mm},\; a_3 = 147.5\text{ mm}$. Tầm với: $[20.0,\; 275.0]\text{ mm}$.

## Giao thức nhị phân `UART Protocol V1.0` (115200 bps, 8N1, không flow control)
- **Cấu trúc frame (8–136 byte, không EOF):** `AA 55 | VER(0x01) | ID | SEQ(0–255) | LEN(0–128) | PAYLOAD(LE) | CRC16-CCITT-FALSE(LE)`
- **Đơn vị:** Góc **rad** (`<f` IEEE754 float32), vận tốc **rad/s**, thời gian **ms** (`<I`), thứ tự `J1, J2, J3`, cấm `NaN/Inf`.
- **Host → STM32 (15 lệnh):** `PING (0x01)`, `GET_INFO (0x02)`, `GET_STATE (0x03)`, `ENABLE (0x10)`, `DISABLE (0x11)`, `HOME (0x12)`, `SET_JOINT (0x20, <3f)`, `TRAJECTORY_BEGIN (0x22, <HH)`, `TRAJECTORY_POINT (0x21, <HHI3f, tối đa 128 điểm)`, `TRAJECTORY_START (0x23, <H)`, `TRAJECTORY_CLEAR (0x24)`, `GRIPPER (0x30, 0=open/1=close)`, `STOP (0x40)`, `RESET_FAULT (0x41)`, `HEARTBEAT (0x50, tự gửi mỗi 100 ms)`.
- **STM32 → Host (9 bản tin):** `ACK (0x80)`, `NACK (0x81)`, `PONG (0x82)`, `ROBOT_INFO (0x83)`, `STATE_REPLY (0x84)`, `JOINT_STATE (0x90, mỗi 20 ms → vẽ chồng lên đồ thị Joints!)`, `CONTROL_DEBUG (0x91)`, `FAULT (0xA0)`, `EVENT (0xA1)`.

## Các file trong thư mục
- `host_gui.py` — Giao diện chính 6 Tab (`FK/IK`, `Đồ thị & CSV`, `Chuỗi điểm`, `C-Space & WS`, `DH & Kỳ dị`, `Cấu hình`).
- `serial_stm32.py` — Codec & Stream Parser nhị phân chuẩn `UART Protocol V1.0` (CRC-16/CCITT-FALSE, ACK/retry, Heartbeat 100 ms).
- `kinematics_spg30e.py` — Standard DH, FK, IK giải tích đa nhánh, Jacobian/Singularity, Encoder, Quintic/Cubic.
- `collision_model.py` — Kiểm tra va chạm 3 tầng (Giới hạn khớp mềm `[-150,150] / [-10,190] / [-135,135]` → Mặt bàn & Hộp đế → Tự va chạm trụ).
- `workspace_planner.py` — Quét Safe C-Space + Safe Workspace 3D + Hoạch định quỹ đạo thời gian thực Cartesian & Joint-space.
- `trajectory_plots.py` — 3 bộ đồ thị (`Joints + JOINT_STATE`, `TCP`, `TCP Path 3D`) và xuất CSV phân tích + CSV `UART V1.0`.
- `stl_loader.py` & `stl/` — Nạp, rút gọn và căn chỉnh tự động 9 file STL SolidWorks.
- `viewport_3d.py` — Khung mô phỏng 3D Solid tự tô đỏ khi va chạm.
