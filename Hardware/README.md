# Hardware

| Đường dẫn | Nội dung |
|---|---|
| [`CAD/stl/`](CAD/stl/) | 9 file STL. Robot được in theo đúng các file này |
| [`Kinematics/`](Kinematics/README.md) | Hệ trục, bảng DH, FK, hệ tool của bút |

## Linh kiện

| Linh kiện | Dùng cho |
|---|---|
| Board JL-32F4XX, STM32F407VET6 | Chạy firmware |
| 3 motor JGB37-520, 12 V, 60 rpm, có encoder | J1, J2, J3 |
| 2 driver Cytron MDD3A | Dùng 3 trong 4 kênh |
| 3 công tắc hành trình | Homing |
| Servo SG90 | Gripper |
| USB-UART CP2102 | Nối Host với STM32 |
| Nguồn 12 V, 5 A | Chưa xác nhận đủ dòng cho cả 3 motor |

Chân nối của từng khớp nằm ở [Firmware/README.md](../Firmware/README.md#7-cấu-hình-stm32).

Khi sửa file trong `CAD/stl/`, xóa `Host/output/mesh_cache/` để Host nạp lại lưới, rồi đo lại bảng DH.
