# Robot RRR 3-DOF

Robot tay máy nối tiếp ba bậc tự do, bài tập lớn môn Kỹ thuật Robot.

1. **Vẽ chữ BK** bằng bút gắn vuông góc khâu 3.
2. **Gắp vật** bằng gripper SG90, sau khi vẽ được chữ BK.

> [!IMPORTANT]
> Chưa xác nhận vận hành đủ ba khớp trên robot thật. J2 và J3 vẫn khóa trong bench 3 khớp. Không chạy motor chỉ dựa trên kết quả build hoặc mô phỏng.

## Cấu trúc repo

| Thư mục | Vai trò |
|---|---|
| [`Hardware/`](Hardware/README.md) | File 3D, hệ trục, bảng DH, FK, danh sách linh kiện |
| [`Firmware/`](Firmware/README.md) | Code STM32F407: điều khiển khớp, homing, safety, UART |
| [`Host/`](Host/README.md) | Phần mềm trên PC: IK, quỹ đạo, kiểm tra va chạm, giao diện, UART |
| [`Docs/`](Docs/README.md) | Báo cáo thí nghiệm, dữ liệu đo, tài liệu cũ |
| [`AGENTS.md`](AGENTS.md) | Quy ước làm việc trong repo và vẽ hình |

## Luồng dữ liệu

```mermaid
flowchart LR
    HW["Hardware<br/>STL, DH"] -->|"kích thước khâu"| IK
    subgraph Host
        P["Nét chữ hoặc<br/>điểm gắp"] --> T["Quỹ đạo"] --> IK["IK"] --> C["Giới hạn khớp,<br/>va chạm"]
    end
    C -->|"UART: góc khớp, rad"| FW["Firmware<br/>điều khiển 3 khớp"]
    FW --> R["Motor, gripper"]
    R -->|"encoder"| FW
    FW -->|"telemetry"| Host
```

## Lộ trình

### Giai đoạn 1: vẽ chữ BK

| Bước | Nơi thực hiện | Trạng thái |
|---|---|---|
| Hệ trục, bảng DH, FK | `Hardware/Kinematics/` | Xong |
| Đo vị trí bút: a₃ và `h` | Robot thật | Chưa làm |
| IK cho ngòi bút | `Host/robot_model/` | Mới có IK cho đầu kẹp |
| Nét chữ BK, nhấc và hạ bút | `Host/planning/` | Chưa làm |
| Quỹ đạo, giới hạn khớp, va chạm | `Host/planning/`, `Host/robot_model/` | Có nền tảng, chưa tính bút |
| Điều khiển J1 | `Firmware/HardwareTests/J1/` | Đã chạy bench trên motor |
| Điều khiển J2, J3, homing | `Firmware/` | Chưa kiểm chứng trên robot |
| Nhận và chạy quỹ đạo từ Host | `Firmware/Controller/`, `Host/communication/` | Mới chạy mô phỏng |

### Giai đoạn 2: gắp vật

| Bước | Nơi thực hiện | Trạng thái |
|---|---|---|
| Hiệu chuẩn đóng, mở gripper | `Firmware/Application/` | Có logic, chưa hiệu chuẩn |
| Chuỗi tiếp cận, gắp, nhấc, đặt | `Host/planning/` | Chưa làm |

## Bắt đầu

```bash
pip install -r Host/requirements.txt
python Host/host_gui.py
```

- Build firmware: mở `Firmware/MDK-ARM/Firmware.uvprojx` bằng Keil. Chi tiết ở [Firmware/README.md](Firmware/README.md#9-build-và-kiểm-thử).
- Test công cụ bench: chạy `python -m unittest` trong `Firmware/Tests/HostTools/`.
