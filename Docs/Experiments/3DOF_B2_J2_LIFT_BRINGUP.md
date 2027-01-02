# 3DOF-B2 — J2 Lift-Only Bring-up & TIM3 Encoder Audit

Ngày 2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`; branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30` (không reset/commit/push/merge).

**Trạng thái:** J1 đã PASS hardware trial `+0.3 rad` trên `Robot3DOF_Bench`. **J2 và J3 vẫn bị khóa cứng gravity lock trên phần cứng (`lock_mask = 0x06`, `R3D_HARDWARE_VALIDATED = 0U`). Chưa flash MCU hoặc kích hoạt motor J2/J3.**

---

## 1. Xác nhận Hardware Trial J1 `+0.3 rad` trên `Robot3DOF_Bench`

Dữ liệu thực nghiệm: `build/3dof_b1_j1_single_p03.{csv,trace.csv,session.json,png}` (không chỉnh sửa dữ liệu gốc):

| Chỉ tiêu | Giá trị đo trên STM32 | Ghi chú |
|---|---:|---|
| Mode / Target | Single-joint J1 / `+0.3 rad` | S-curve + Model-based FF + P–PI + KF (baseline J1B15) |
| Final `j1_theta` | `0.2970694 rad` | Sai số cuối `0.0029306 rad` (`<= 0.01 rad` PASS) |
| Final `j1_accumulated` | `-352 counts` | Raw `4294966944` (TIM2 32-bit) |
| `total_max_cycles` | `18,850` (~112.2 µs @ 168 MHz) | Giảm 3× so với đỉnh `56,730` của J1B15 nhờ reset trace O(1) |
| `shared_max_cycles` / J1 / J2 / J3 max | `3,880` / `14,350` / `437` / `344` | Đo thực tế trên STM32 |
| `max_wake_latency` / `max_jitter` | `545` / `32` cycles | 0 missed ticks, 0 deadline misses, 0 overruns |
| `stack_high_water_words` / `min_free_heap` | `650` words (~2.600 B dư) / `22,064 B` | Trên stack ControlTask 4.096 B và heap 32.768 B |
| Cô lập J2 / J3 | `j2_applied = 0`, `j3_applied = 0`, `lock_mask = 0x06` | `j2_state = j3_state = 1 (ENCODER_ONLY)`, `fault_reason = OK` |

---

## 2. Audit Nguyên nhân Encoder-Only Báo `0 Counts` khi Nâng J2 bằng Tay

Đối chiếu toàn bộ 5 bộ dữ liệu phần cứng `build/3dof_b1_*.{csv,trace.csv,session.json}`:

| Phiên | Nguồn 12 V | J1 `raw / acc` | J2 `raw / acc` | J3 `raw / acc` | Non-zero trace ticks (J1/J2/J3) |
|---|---|---|---|---|---|
| `3dof_b1_1_encoder_only` | OFF | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0 / 0` |
| `3dof_b1_static_reference` | OFF | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0 / 0` |
| `3dof_b1_j1_encoder_check` | OFF | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0 / 0` |
| `3dof_b1_j2_encoder_sign` | OFF | `0 / 0` | `0 / 0` | `0 / 0` | `0 / 0 / 0` |
| `3dof_b1_j1_single_p03` | **ON** | `0..4294967294 / -352` | `0 / 0` | **`0..1 / -1`** | **`500 / 0 / 324`** |

### Kết luận Audit
1. **Không phải lỗi phần mềm khởi tạo `TIM3`:** `MX_TIM3_Init()` (`ARR=65535`, `TI12`, `PSC=0`) và `HAL_TIM_Encoder_MspInit()` (`PC6/PC7`, `AF2`, `GPIO_NOPULL`) giống hệt cấu hình `TIM4` (`PD12/PD13`) — vốn **đã đếm thực tế (`0 -> 1`, 324/500 trace ticks)** trong phiên `3dof_b1_j1_single_p03`, và `bsp_encoder_start(1)` trả `BSP_OK`.
2. **Bằng chứng thực nghiệm cốt lõi:** Trong `3dof_b1_j1_encoder_check` (khi tắt 12 V), **ngay cả J1 — encoder đã chứng minh hoạt động tốt ở trial `+0.3 rad` — cũng báo `0 / 0`!**
3. **Ba nguyên nhân phần cứng/cơ khí cần kiểm chứng trực tiếp:**
   - **Nguyên nhân #1 (khả năng cao nhất): Nguồn VCC của 3 encoder đang lấy từ nhánh phụ thuộc nguồn 12 V** (ví dụ mạch hạ áp từ 12 V hoặc `5VO` trên MDD3A). Khi tắt nguồn 12 V, Hall sensor của cả 3 encoder mất nguồn → luôn ra 0 xung.
   - **Nguyên nhân #2 (cơ khí hộp số 168:1):** JGB37-520 60 RPM có tỉ số truyền ~168:1 (`7445 CPR`), gần như không quay ngược được nhẹ nhàng bằng tay; nhấc nhẹ tay máy chủ yếu ăn vào độ rơ khớp nối/bánh răng mà chưa quay được trục rotor gắn đĩa nam châm encoder.
   - **Nguyên nhân #3 (đấu dây riêng J2):** Cần xác nhận dây `PC6/PC7`, GND chung và mức điện áp logic thực tế của kênh A/B J2 (lưu ý STM32 cấu hình `GPIO_NOPULL`).
4. **Công cụ chẩn đoán mới (`R3D_CMD_ENCODER_DIAG = 0x79 -> 0xB9`):** Đọc trực tiếp bộ đếm `TIM2/TIM3/TIM4->CNT`, mức logic chân thật `PA5/PA1` (J1), `PC6/PC7` (J2), `PD12/PD13` (J3), `PE2/PE3/PE4` (limit) và `PB7` **với PWM = 0 hoàn toàn** để phân biệt ngay chân bị kéo 0/0 (mất nguồn/đứt dây) với chân có pull-up 1/1 nhưng trục rotor chưa quay.

---

## 3. Thiết kế 3DOF-B2 cho J2 Lift-Only (Chưa Mở Khóa Phần Cứng)

Giữ nguyên toàn bộ PI (`Kp=0.18032, Ki=2.47229`), Position `Kp=3.0`, Kalman (`Sa=0.1, R=5.93538762e-8`), S-curve (`V=0.4, A=1.5, J=40`), Model-based FF (`K=6.741397, tau=0.07293653`), PWM cap `<= 15%`, J1 unchanged và J3 locked.

### 3.1. Quy ước tọa độ & giới hạn riêng J2
- `q2 = 0 rad`: vị trí giới hạn cơ khí dưới hiện tại.
- Chiều dương (`+`): nâng tay máy; chiều âm (`-`): hạ tay máy.
- Ràng buộc cứng trong `robot3dof_config.h`, `robot3dof_joint.c`, `robot3dof_coordinator.c` và `robot3dof_bench.py`:
  - `lift_only = true`: **từ chối tuyệt đối `target <= 0 rad`** (`R3D_REJECT_DIRECTION_FORBIDDEN`), cấm quỹ đạo hạ và cấm tự động quay về gốc `q2 = 0`.
  - Giới hạn góc mềm riêng cho J2: `min_angle_rad = 0.0f`, `max_angle_rad = 0.25f`, biên bảo vệ `±0.02 rad` (`R3D_REASON_LOWER_LIMIT`, `R3D_REASON_UPPER_LIMIT`).
  - Mục tiêu thử ban đầu: **`+0.1 rad`** (`~118.5 counts` tại 7445 CPR, count budget bảo thủ `220 counts`), chỉ chạy sau khi xác nhận khoảng hở cơ khí và mở khóa an toàn.
  - Không mặc định `encoder_sign` của J2 giống J1 (`encoder_sign = 0` trong firmware; Host bắt buộc truyền tường minh `--encoder-sign` sau khi đo TIM3).

### 3.2. Chính sách Giữ Tải & Chống Rơi cho J2

| Tình huống | Hành vi Firmware 3DOF-B2 | Yêu cầu Cơ khí Độc lập Nguồn |
|---|---|---|
| **Hoàn thành quỹ đạo nâng** | Không cắt PWM tức thì (`terminal_pwm_off_allowed = false`); chuyển sang **`R3D_STATE_HOLDING`** giữ tại `target_rad` bằng cùng Cascade P–PI (`u_ff = 0`, **PWM `<= 15%`**) trong cửa sổ hữu hạn `hold_timeout_ms` (`3000 ms`, tối đa `5000 ms`). Nếu tải tụt quá `0.03 rad` → fault **`R3D_REASON_HOLD_DROP`**. | Người vận hành cài chốt/chống cơ khí đỡ tay máy trong thời gian `HOLDING` rồi nhấn `STOP`, hoặc chờ hết cửa sổ sau khi đã có chốt đỡ. |
| **`STOP` / `Ctrl+C`** | Tắt PWM ngay lập tức (`mdd3a_disable`), xóa integral/FF. | **Bắt buộc có cơ cấu chống rơi độc lập điện** (chốt đỡ / đệm giảm chấn / người đỡ) để tay máy không đập xuống cữ dưới. |
| **Bất kỳ `FAULT` nào** | Coordinated Stop cả 3 khớp, tắt PWM ngay, chốt lỗi gốc. | **Bắt buộc có cơ cấu chống rơi độc lập điện.** |
| **Mất nguồn 12 V / 3.3 V** | Phần mềm không thể tạo mô-men giữ tải khi mất điện. | **Bắt buộc có cơ cấu chống rơi độc lập nguồn điện trước khi mở khóa J2 actuation.** |

- *Lưu ý giới hạn PWM 15%:* Không nâng giới hạn PWM. Nếu mô-men trọng lực tĩnh của J2 lớn hơn khả năng ở 15% PWM, bộ điều khiển sẽ bão hòa trung thực ở +15% và kích hoạt `NO_COUNTS` / `HOLD_DROP` / `LOWER_LIMIT` thay vì bypass safety.

### 3.3. Chế độ Kiểm tra Cực tính Micro-Pulse (`R3D_CMD_POLARITY_PULSE = 0x7A`)
- Chỉ tác động 1 khớp được chọn (giữ J1 và J3 disabled), duty `<= 15%`, thời lượng `20..250 ms`, giới hạn `10..200 counts`, giữ `NO_COUNTS` 150 ms / HB / PB7 / STOP.
- **Hiện vẫn bị khóa cứng trên STM32 đối với J2 và J3 (`R3D_REJECT_GRAVITY_LOCK`, `lock_mask = 0x06`)** cho đến khi hoàn thành kiểm tra encoder TIM3 và xác nhận cơ cấu chống rơi độc lập nguồn điện.

---

## 4. Kết quả Kiểm thử, Build Keil AC6.24 & Bảo toàn Baseline

- **Native C (`MSVC /W4 /WX`):**
  - `run_tests.cmd`: **18/18 PASS** (Production/Portable).
  - `run_j1_tests.cmd`: **ALL PASS** (gồm 77/77 J1 runtime scenarios).
  - `run_3dof_tests.cmd`: **ALL PASS** — `test_robot3dof_sync`, `test_robot3dof_control` (thêm test J2 lift-only: cấm `<= 0` và `> 0.25`, nâng `+0.1 rad` có trọng lực `-0.05` → `HOLDING` → `DONE` giữ J1/J3 disabled, quá tải `-0.22` fault trung thực, micro-pulse polarity), `test_robot3dof_runtime` (**8/8 scenarios**, gồm Scenario 7 kiểm tra `0x79 -> 0xB9` zero-PWM và xác nhận `0x7A` trên J2 bị khóa cứng `R3D_REJECT_GRAVITY_LOCK`).
- **Python HostTools (`unittest discover`):** **70/70 PASS** (gồm 9 test `test_robot3dof_bench.py`, 0 warning với `-W error`).
- **Project Audits:** `check_uart_project.py`, `check_j1_project.py`, `check_3dof_project.py` — **3/3 PASS**.
- **Keil AC6.24 Rebuilds (`0 Error / 0 Warning` cả 3 target):**
  - `Firmware` (Production): `Code=50,334`, `RAM=44,992 B` — HEX `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B` (**byte-identical**).
  - `J1_Bench`: `Code=86,756`, `RAM=103,080 B` — HEX `4795F31B754CC35B0BFECE60B41C03DEDBD98F7689DE6E17168CF8D65A11F58F` (**byte-identical**).
  - `Robot3DOF_Bench`: `Code=84,952`, `RAM=83,752 B` (`RW_IRAM1 0x14728`, **100% trong SRAM1**, `0 B` SRAM2; `rx_dma 0x2000B480`, `tx_dma 0x2000B92C`; `robot3dof_bench_run` Max Depth `1,648 B + Unknown`) — HEX `011A676EDD4DEE79C38D657AD923ED30B01975598CE0EBFF2DC9752D97E8D34A`.
- **Protected SHA256 (`build/3dof_b2_verification.json`):** `Firmware.hex`, `J1_Bench.hex`, 30 file `Host/host_computer_spg30e/`, 12 file `HardwareTests/J1/`, 28 file `build/j1b15_*.csv` **byte-identical**.

---

## 5. Thứ tự Lệnh CLI Chính xác & Điều kiện Còn thiếu trước khi Cho phép Motion J2

### Bước 1 — Chẩn đoán chân encoder sống `TIM3 (PC6/PC7)` (KHÔNG bật PWM; chạy ngay sau khi nạp `Robot3DOF_Bench.hex` `011A676E...` và Reset MCU)

```powershell
# 1A. Chạy khi 12 V TẮT để xem PC6/PC7 có điện áp hay bị kéo 0/0:
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --encoder-diag --diag-samples 15 --diag-interval-ms 250 --csv build/3dof_b2_enc_diag_12v_off.csv

# 1B. Nếu 1A cho thấy PC6/PC7 và PA5/PA1 đều 0/0 (do encoder VCC phụ thuộc nguồn 12 V):
#     Đảm bảo tay máy J2/J3 đã đỡ chắc, bật 12 V (firmware KHÔNG bật bất kỳ PWM nào), Reset MCU và đọc lại:
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --encoder-diag --diag-samples 15 --diag-interval-ms 250 --csv build/3dof_b2_enc_diag_12v_on.csv
```

### Bước 2 — Xác minh `TIM3` đếm & chốt `encoder_sign` J2 (Encoder-only, TẤT CẢ PWM DISABLED; Reset MCU trước khi chạy)

```powershell
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --encoder-only --duration-ms 20000 --trace-window 1 --csv build/3dof_b2_j2_encoder_verify.csv
```
- Gõ `START ENCODER 3DOF`. Khi encoder đã có nguồn VCC hợp lệ, quay/nhấc tay máy J2 theo chiều nâng (đủ thắng độ rơ hộp số) để `j2_raw` và `j2_accumulated` thay đổi rõ rệt; ghi nhận dấu đếm khi nâng → chốt `encoder_sign` (`+1` nếu nâng đếm dương, `-1` nếu nâng đếm âm).

### Bước 3 — Xác minh cực tính Motor J2 (HIỆN ĐANG BỊ KHÓA GRAVITY LOCK `lock_mask = 0x06`)

Lệnh dự kiến **chỉ được mở khóa sau khi đủ 5 điều kiện bên dưới** (chạy ngay lúc này sẽ bị chặn an toàn với `BLOCKED: gravity-locked`):

```powershell
# KHÔNG chạy trên phần cứng trước khi hoàn thành Bước 1-2 và xác nhận cơ cấu chống rơi độc lập nguồn!
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --polarity-test 2 --polarity-pwm 10 --polarity-ms 120 --polarity-max-counts 120 --csv build/3dof_b2_j2_polarity.csv
```
- Xác nhận: `POLARITY TEST 3DOF J2`.

### Bước 4 — S-curve Lift-Only J2 `+0.1 rad` + Holding (HIỆN ĐANG BỊ KHÓA GRAVITY LOCK `lock_mask = 0x06`)

Lệnh dự kiến **chỉ được mở khóa sau khi xong Bước 1–3 và thay `<VERIFIED_SIGN>` bằng `+1` hoặc `-1` đã đo thực tế**:

```powershell
# KHÔNG chạy trên phần cứng trước khi mở khóa an toàn có xác nhận!
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --single-joint 2 --target 0.1 --encoder-sign <VERIFIED_SIGN> --cruise-velocity 0.4 --profile-accel 1.5 --profile-jerk 40 --position-kp 3.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --model-feedforward --travel-limit 220 --position-limit 220 --timeout-ms 8000 --trace-window 2 --csv build/3dof_b2_j2_lift_p01.csv
```
- Xác nhận: `ARM START 3DOF J2`.

### Điều kiện Bắt buộc Còn thiếu trước khi Mở Khóa Hardware Motion cho J2
1. **Xác nhận nguồn cấp VCC và mức logic `PC6/PC7` của encoder J2 (Bước 1)** — giải quyết dứt điểm hiện tượng `0 counts`.
2. **Xác nhận dữ liệu `TIM3` đếm liên tục và chốt `encoder_sign` thực tế của J2 (Bước 2)** — tuyệt đối không copy `-1` của J1.
3. **Xác nhận cơ cấu chống rơi độc lập với nguồn điện đã lắp đặt/sẵn sàng** (chốt đỡ cơ khí, đệm giảm chấn giới hạn dưới, cơ cấu bắt giữ khi hết `HOLDING` / `STOP` / `FAULT` / mất điện).
4. **Xác nhận khoảng hở cơ khí an toàn cho hành trình nâng `+0.1 rad` (~5.73°) và trần `+0.25 rad` (~14.3°)** cũng như cực tính công tắc hành trình `PE3`.
5. **Xác nhận cực tính motor J2 (Bước 3)** để chắc chắn lệnh `+` tạo mô-men **nâng** (không ép xuống cữ cơ khí dưới) trước khi cấp phép chạy vòng kín Bước 4.
