# AGENTS.md

Quy ước đặt hệ trục và vẽ hình cho robot RRR. Áp dụng cho mọi hình, tài liệu và code động học trong repo.

## Hình chuẩn

![Hình chuẩn](Readme/Figures/rrr_frames_reference.png)

- Hình mới phải giống hình này về màu, góc nhìn, cách đặt trục và nhãn.
- Vẽ bằng [`Readme/Figures/draw_frames.py`](Readme/Figures/draw_frames.py), không vẽ lại bằng tay. Cần `numpy` và `matplotlib`.
- Khi đổi quy ước, sửa cả script, hình chuẩn và file này trong cùng một commit.

```bash
python Readme/Figures/draw_frames.py                                   # vẽ lại hình chuẩn
python Readme/Figures/draw_frames.py --pose 30 60 -90 --out out.png    # tư thế khác, độ
python Readme/Figures/draw_frames.py --pen 100 --out out.png           # kèm bút, mm
```

## Đặt hệ trục

Dùng Standard DH: `A_i = Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)`. Không dùng Modified DH. Mọi hệ đều là tam diện thuận.

| Hệ | Gốc | Trục z | Trục x |
|---|---|---|---|
| 0 | Giao của trục khớp 1 với mặt bàn | Hướng lên, trùng trục khớp 1 | Hướng ra trước robot |
| 1 | Giao của trục khớp 1 và trục vai | Trùng trục vai, hướng −y₀ khi θ₁ = 0 | Nằm ngang, theo hướng tay |
| 2 | Trên trục khuỷu, trong mặt phẳng giữa của tay | Song song z₁ | Dọc khâu 2 |
| 3 | Giao của trục bút (hoặc đầu kẹp) với đường tâm khâu 3 | Song song z₂ | Dọc khâu 3 |
| T | Ngòi bút | Dọc thân bút, hướng ra khỏi ngòi, tức −y₃ | Song song x₃ |

- Tư thế gốc θ = (0°, 0°, 0°): tay duỗi ngang theo +x₀.
- Chiều dương theo quy tắc bàn tay phải quanh z. θ₂ > 0 và θ₃ > 0 nâng tay lên.
- θ₃ đo so với phương của khâu 2, không đo so với phương ngang.
- Dấu encoder và offset home xử lý ở firmware. Không đổi hệ trục để khớp dấu encoder.

## Bảng DH

Đo từ STL trong `Host/host_computer_spg30e/stl/`. Robot được in theo đúng các file này.

| Khâu | θ | d (mm) | a (mm) | α |
|---|---|---|---|---|
| 1 | θ₁ | 160 | 0 | +90° |
| 2 | θ₂ | 0 | 100 | 0° |
| 3 | θ₃ | 0 | 156.5 | 0° |

- a₃ = 120 mm (trục khuỷu tới mặt bích) + 36.5 mm (mặt bích tới đầu kẹp). Phần 36.5 mm là tạm tính, phải đo lại theo vị trí trục bút sau khi gắn.
- Bút vuông góc khâu 3, chĩa theo −y₃, cách O₃ một đoạn `h`. `h` chưa đo: để thành tham số, không tự điền số.
- Độ lệch do bút nằm trong ma trận tool, không gộp vào bảng DH:

```text
T_3T = [ 1  0  0  0 ]
       [ 0  0 -1 -h ]
       [ 0  1  0  0 ]
       [ 0  0  0  1 ]
```

- Không dùng bộ 80 / 127.5 / 147.5 mm trong `robot_config.h`, `so_do_he_truc_DH_SPG30E.png` và preset "Vở DH" của Host. Hai số sau là chiều dài đọc nhầm trên bản vẽ, không phải khoảng cách giữa các trục.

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
- Hình PNG, 200 DPI, lưu ở `Readme/Figures/`, tên file tiếng Anh dạng `snake_case`.

## Đơn vị và ký hiệu

- Chiều dài: mm. Góc: độ trong tài liệu và giao diện, rad trong firmware và giao thức UART.
- Ký hiệu: θ₁, θ₂, θ₃ trong tài liệu; `q1`, `q2`, `q3` trong code.
- Viết tắt: c₂ = cos θ₂, s₂₃ = sin(θ₂ + θ₃).
