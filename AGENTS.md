# AGENTS.md

Quy ước làm việc trong repo robot RRR.

## Đặt file đúng chỗ

| Nội dung | Thư mục |
|---|---|
| File 3D, hệ trục, bảng DH, linh kiện | `Hardware/` |
| Code chạy trên STM32, test và công cụ bench | `Firmware/` |
| Code chạy trên PC: IK, quỹ đạo, va chạm, giao diện | `Host/` |
| Báo cáo thí nghiệm và dữ liệu đo | `Docs/Experiments/` |

- Kích thước khâu và bảng DH lấy từ [`Hardware/Kinematics/README.md`](Hardware/Kinematics/README.md). Đổi số ở đó thì đổi cả `Host/robot_model/kinematics.py`.
- Trong `Host/`, `robot_model/` không import từ `planning/`, `communication/` hay `gui/`.
- Không commit file sinh ra khi build hoặc chạy: `.o`, `.axf`, `.hex`, `.exe`, `__pycache__/`, `Host/output/`, `build/`.
- Giữ nguyên tên và vị trí các thư mục trong `Firmware/`, vì project Keil và CubeMX trỏ tới chúng.

## Hình chuẩn

![Hình chuẩn](Hardware/Kinematics/rrr_frames_reference.png)

- Hình mới phải giống hình này về màu, góc nhìn, cách đặt trục và nhãn.
- Vẽ bằng [`Hardware/Kinematics/draw_frames.py`](Hardware/Kinematics/draw_frames.py), không vẽ lại bằng tay. Cần `numpy` và `matplotlib`.
- Khi đổi quy ước, sửa cả script, hình chuẩn và file này trong cùng một commit.

```bash
python Hardware/Kinematics/draw_frames.py                                   # vẽ lại hình chuẩn
python Hardware/Kinematics/draw_frames.py --pose 30 60 -90 --out out.png    # tư thế khác, độ
python Hardware/Kinematics/draw_frames.py --pen 100 --out out.png           # kèm bút, mm
```

## Quy cách hình vẽ

| Thành phần | Quy định |
|---|---|
| Trục x / y / z | Đỏ `#d62828` / lục `#2a9d3a` / lam `#1d5fd6` |
| Chiều dài trục | 52 mm theo tỉ lệ robot, bằng nhau ở mọi hệ |
| Nét trục | 2.4 pt, mũi tên đặc, luôn nằm trên CAD |
| Gốc hệ | Chấm đen 6 pt, nhãn O_i ở phía dưới bên trái |
| Nhãn trục | x_i, y_i, z_i cùng màu với trục, cách mũi tên 10 mm, nền trắng mờ |
| Góc nhìn | Chiếu trực giao, azimuth 28°, elevation 22° |
| CAD | Màu pastel, không viền, nền hình màu trắng |
| Bút | Nét `#333333`, 5 pt, từ O₃ tới O_T |

Màu chi tiết trước khi tính sáng tối:

| Chi tiết | Màu |
|---|---|
| Hộp đế | `#dde0e4` |
| Trụ vai | `#c4d7ef` |
| Khâu 2 | `#f3ddc6` |
| Khâu 3 | `#cae6d6` |
| Nắp motor | `#e3d3ef` |

- Mỗi hệ vẽ đủ ba trục. Không bỏ trục, không đổi màu theo khớp.
- Không đặt tiêu đề trong hình. Tiêu đề và chú thích ghi trong tài liệu chứa hình.
- Hình PNG, 200 DPI, hình động học lưu ở `Hardware/Kinematics/`, tên file tiếng Anh dạng `snake_case`.

## Đơn vị và ký hiệu

- Chiều dài: mm. Góc: độ trong tài liệu và giao diện, rad trong firmware và giao thức UART.
- Ký hiệu: θ₁, θ₂, θ₃ trong tài liệu; `q1`, `q2`, `q3` trong code.
- Viết tắt: c₂ = cos θ₂, s₂₃ = sin(θ₂ + θ₃).
