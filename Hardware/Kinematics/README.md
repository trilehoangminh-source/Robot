# Động học robot RRR

![Hệ trục robot RRR](rrr_frames_reference.png)

Cách vẽ hình và ký hiệu theo [AGENTS.md](../../AGENTS.md).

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

Đo từ STL trong [`Hardware/CAD/stl/`](../CAD/stl/). Robot được in theo đúng các file này.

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

- Không dùng bộ 80 / 127.5 / 147.5 mm trong `robot_config.h`, các hình trong `Docs/Archive/` và preset "Vở DH" của Host. Hai số sau là chiều dài đọc nhầm trên bản vẽ, không phải khoảng cách giữa các trục.

## Động học thuận

Tới O₃ (mm):

```text
r = 100·c₂ + 156.5·c₂₃
x = r·c₁
y = r·s₁
z = 160 + 100·s₂ + 156.5·s₂₃
```

Tới ngòi bút, x và y giữ công thức trên với `r` mới:

```text
r = 100·c₂ + 156.5·c₂₃ + h·s₂₃
z = 160 + 100·s₂ + 156.5·s₂₃ − h·c₂₃
```

![Hệ trục kèm bút, minh họa với h = 100 mm](rrr_frames_pen.png)

Code FK và IK nằm ở [`Host/robot_model/kinematics.py`](../../Host/robot_model/kinematics.py).
