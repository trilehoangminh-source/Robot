# Hệ trục, bảng DH và FK robot RRR

## DH Tables

Robot có d₁ = 160 mm, a₂ = 100 mm, a₃ = 156.5 mm, theo Standard DH (Rz·Tz·Tx·Rx).

| Khâu i | θᵢ | dᵢ (mm) | aᵢ (mm) | αᵢ |
|---|---|---|---|---|
| 1 | θ₁ | 160 | 0 | +90° |
| 2 | θ₂ | 0 | 100 | 0° |
| 3 | θ₃ | 0 | 156.5 | 0° |

a₃ gồm 120 mm từ trục khuỷu tới mặt bích + 36.5 mm tới đầu kẹp.

## Coordinates

Tại θ = (0°, 0°, 0°), tay duỗi ngang theo +x₀.

![Hệ trục DH gắn trên CAD và sơ đồ góc khớp trong mặt phẳng tay](rrr_frames_dh.png)

Chiều dương theo quy tắc bàn tay phải.

## Size from STL

Các tâm trục lấy bằng cách fit đường tròn vào mặt trụ của từng lỗ.

| Thông số | Giá trị (mm) | Cách đo |
|---|---|---|
| d₁ | 80 + 80 = 160 | Chiều cao `Base.stl` + cao độ trục vai trong `Base_Arm.stl` |
| a₁ | 0 | Trục vai cắt trục khớp 1 |
| a₂ | 100 | Khoảng cách hai tâm trục trong `Arm.stl` |
| a₃ tới mặt bích | 120 | Trục khuỷu tới mặt đầu `End_Effector.stl` |
| Tool | 36.5 | Giá trị của Host; `Gripper_Mount.stl` dài 36.3 |
| d₂ + d₃ | 0 | Lệch ngang −35 + 24 + 11 triệt tiêu, với giả thiết các mặt lắp áp sát |

## Forward Kinematics

Ký hiệu c₁ = cos θ₁, s₁ = sin θ₁, c₂₃ = cos(θ₂ + θ₃), s₂₃ = sin(θ₂ + θ₃).

Ma trận từng khâu:

```math
A_1=\begin{bmatrix}c_1&0&s_1&0\\s_1&0&-c_1&0\\0&1&0&d_1\\0&0&0&1\end{bmatrix},\quad
A_i=\begin{bmatrix}c_i&-s_i&0&a_i c_i\\s_i&c_i&0&a_i s_i\\0&0&1&0\\0&0&0&1\end{bmatrix}\ (i=2,3)
```

Tích T = A₁A₂A₃:

```math
{}^{0}T_3=\begin{bmatrix}c_1c_{23}&-c_1s_{23}&s_1&c_1(a_2c_2+a_3c_{23})\\s_1c_{23}&-s_1s_{23}&-c_1&s_1(a_2c_2+a_3c_{23})\\s_{23}&c_{23}&0&d_1+a_2s_2+a_3s_{23}\\0&0&0&1\end{bmatrix}
```

Vị trí TCP (mm):

```math
\begin{aligned}r&=100\,c_2+156.5\,c_{23}\\x&=r\,c_1,\quad y=r\,s_1\\z&=160+100\,s_2+156.5\,s_{23}\end{aligned}
```

Góc nghiêng của khâu cuối so với phương ngang là φ = θ₂ + θ₃. Ba khớp đã dùng hết cho x, y, z nên không đặt φ độc lập được: góc bút sẽ thay đổi theo vị trí khi viết chữ BK.

## FK tới ngòi bút

Bút vuông góc khâu 3, chĩa theo −y₃, nên ngòi bút cách O₃ một đoạn h. Độ lệch này nằm trong ma trận tool, bảng DH giữ nguyên.

![Hệ trục robot kèm bút vuông góc khâu 3, hệ T đặt ở ngòi bút](rrr_frames_pen.png)

```math
{}^{3}T_T=\begin{bmatrix}1&0&0&0\\0&0&-1&-h\\0&1&0&0\\0&0&0&1\end{bmatrix}
```

```math
\begin{aligned}r&=100\,c_2+156.5\,c_{23}+h\,s_{23}\\x&=r\,c_1,\quad y=r\,s_1\\z&=160+100\,s_2+156.5\,s_{23}-h\,c_{23}\end{aligned}
```

Hình minh họa dùng h = 100 mm; giá trị thật chưa đo. Bút thẳng đứng khi θ₂ + θ₃ = 0.

h càng dài thì bút càng ít nghiêng khi viết trên mặt bàn (z = 0). Các góc dưới đây tính với giới hạn khớp mềm của Host và chưa xét va chạm.

| h (mm) | Nghiêng tại r = 160 mm | Nghiêng tại r = 200 mm | Nghiêng tại r = 240 mm |
|---|---|---|---|
| 60 | 48° | Vượt giới hạn θ₂ | Ngoài tầm với |
| 100 | 38° | 25° | Ngoài tầm với |
| 150 | 27° | 17° | 6° |

## Xác nhận trên robot thật

- [ ] Khoảng cách tâm vai tới tâm khuỷu là 100 mm
- [ ] Cao độ trục vai so với mặt bàn là 160 mm
- [ ] Cách gắn bút và khoảng cách từ trục khuỷu tới ngòi bút, gồm cả phần lệch khỏi trục khâu 3
- [ ] Chiều quay dương của từng khớp khớp với dấu encoder
- [ ] Vị trí θ = 0 của từng khớp so với công tắc home
