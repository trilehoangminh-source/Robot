# 3DOF-B1 — Three-Joint Control Integration

Ngày 2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`; branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30` (working tree dirty, không reset/commit/push/merge).

Báo cáo này tổng hợp kết quả triển khai phần mềm, phân tích an toàn, thời gian thực, bộ nhớ và kiểm thử cho giai đoạn **3DOF-B1** (ưu tiên hoàn thành **B1.1 — Encoder-only 3 khớp** và chuẩn bị hạ tầng **B1.2 — Single-joint / Synchronized 3-DOF**). **Chưa flash MCU, chưa cấp nguồn chạy motor J2/J3 và chưa tuyên bố hardware PASS. Cờ `hardware_validated` giữ nguyên `false` (`R3D_HARDWARE_VALIDATED = 0U`).**

---

## 1. Kế thừa Baseline J1B15 & Kiểm chứng Thông số Dùng chung

Kế thừa kết quả thực nghiệm J1B15 trên khớp J1 đã lắp hoàn chỉnh có tải (8/8 hardware trials PASS theo tiêu chí encoder: Forward +0.5 rad 3/3, Reverse -0.5 rad 3/3, Validation ±0.3 rad 2/2; 0 overshoot, 0 missed ticks, 0 estimator failure, 0 PWM saturation; max observed Control cycles `56730` tại 168 MHz).

Thông số khởi tạo dùng chung trong `Firmware/HardwareTests/Robot3DOF/robot3dof_config.h` (cho phép override độc lập từng khớp qua `robot3dof_joint_params_t`):

| Thông số | Giá trị mặc định 3DOF-B1 | Trạng thái |
|---|---|---|
| CPR | `7445` | Provisional (đã thử J1, chưa hiệu chuẩn chính thức) |
| Model `K` / `tau` | `6.741397` / `0.07293653 s` | Đã thử J1; **unvalidated** cho J2/J3 |
| Kalman `Sa` / `R` | `0.1` / `5.93538762e-8 rad²` | Đã thử J1; **unvalidated** cho J2/J3 |
| Velocity PI `Kp` / `Ki` | `0.18032` / `2.47229` | Đã thử J1; **unvalidated** cho J2/J3 |
| Position `Kp` | `3.0 s⁻¹` | Đã thử J1; **unvalidated** cho J2/J3 |
| S-curve `V / A / J` | `0.4 rad/s` / `1.5 rad/s²` / `40 rad/s³` | Baseline chung |
| Limits `vel / accel / PWM` | `0.6 rad/s` / `2.0 rad/s²` / `15%` | Giữ nguyên giới hạn an toàn |
| Tolerance / Arrival vel | `0.01 rad` / `0.05 rad/s` | Giữ nguyên |
| Chu kỳ Inner / Outer | `1 ms` / `10 ms` | Giữ nguyên |
| Model-based FF | Bật trong trajectory tracking | Tái sử dụng luật J1B15 |
| `encoder_sign` | J1: `-1` (provisional); **J2: `0` (UNKNOWN); J3: `0` (UNKNOWN)** | **Không sao chép từ J1 sang J2/J3** |
| Count budget mặc định | `256` counts | **Không dùng 800 hoặc 25000 của J1 làm giới hạn cơ khí** |
| `hardware_validated` | `false` (`0U`) | Giữ nguyên `false` |

---

## 2. Audit Tái sử dụng & Kiến trúc Triển khai

Trước khi viết mới, toàn bộ tầng `Algorithm/`, `BSP/`, `Device/`, `Tasks/`, `Communication/` và `HardwareTests/J1/` đã được kiểm tra khả năng tái sử dụng:

- **Tái sử dụng trực tiếp (không sửa đổi mã nguồn):**
  - `Firmware/Algorithm/pid.c/.h` — dùng nguyên bản với cơ chế dịch cửa sổ output (`shifted-window`) cho anti-windup tổng `PI + FF` như J1B15.
  - `Firmware/Algorithm/kalman.c/.h` — bộ lọc Kalman vận tốc không đổi 2 trạng thái với Joseph form covariance.
  - `Firmware/HardwareTests/J1/j1_scurve.c/.h` — bộ lập kế hoạch S-curve 7 pha giải tích.
  - `Firmware/BSP/bsp_encoder.c/.h`, `bsp_pwm.c/.h`, `bsp_gpio.c/.h`, `bsp_uart.c/.h`, `bsp_timer.c/.h`, `bsp_timebase.c/.h`.
  - `Firmware/Device/mdd3a.c/.h` — 3 instance `mdd3a_t` độc lập cho J1/J2/J3.
  - `Firmware/Communication/*` và `Firmware/Tasks/shared_data.c/.h`, `communication_task.c/.h`.
- **Lý do không nhân bản `j1_estimator.c` / `j1_smoke.c` / `j1_velocity.c` thành 3 bản:**
  1. `j1_smoke.c` hardcode `32` bit trong `bsp_encoder_delta(t->raw, raw, 32, &delta)` — **sai cho encoder 16-bit TIM3/TIM4 của J2/J3**.
  2. `j1_estimator_t` nhúng trực tiếp mảng `samples[1000]` (56.000 B); nhân ba sẽ tốn 168 KB > 128 KiB SRAM1+SRAM2.
  3. `j1_velocity.c` hardcode hằng số `J1_COUNT_RAD`/`J1_FF_K`/`J1_FF_TAU` và áp đặt cứng `reverse-PWM inhibition` + `terminal PWM-off`, vi phạm quy định an toàn cho J2/J3 chịu trọng lực.
- **Kiến trúc mới (`Firmware/HardwareTests/Robot3DOF/`):**
  - `robot3dof_config.h`: tham số dùng chung, struct override riêng từng khớp, enum trạng thái/lỗi/cờ, opcode riêng `0x72..0x78` / `0x94` / `0xB5..0xB8`.
  - `robot3dof_sync.c/.h`: bộ lập kế hoạch S-curve đồng bộ 3 khớp và quỹ đạo nhiều waypoint liên tục không dừng tại waypoint trung gian.
  - `robot3dof_joint.c/.h`: **một bộ mã controller/estimator duy nhất**, khởi tạo 3 instance độc lập (`joints[0..2]`) với encoder state, Kalman state, PI integral, FF, reference, limiter, safety state và DWT cycles hoàn toàn tách biệt.
  - `robot3dof_coordinator.c/.h`: điều phối 3 khớp, chế độ Encoder-only, Single-joint isolation, Multi-joint sync, Coordinated Stop khi có lỗi và **một buffer trace dùng chung** (`500 × 68 B = 34.000 B`).
  - `robot3dof_bench_runtime.c/.h`: runtime chạy trong **một `ControlTask` 1 ms duy nhất** (giữ nguyên FreeRTOS 4 task, shared data và `CommTask` sole TX), kích hoạt độc lập bằng macro `ROBOT_3DOF_BENCH_ENABLED=1` chỉ trong target mới `Robot3DOF_Bench.uvprojx`.

---

## 3. Đối chiếu Hardware Mapping & Wrap-around 16-bit

Đã đối chiếu chéo 4 nguồn: `Firmware/Firmware.ioc`, `Firmware/Core/Src/main.c`, `Firmware/Core/Src/stm32f4xx_hal_msp.c` và `Firmware/Config/hardware_config.h` — **khớp 100%**:

| Khớp | PWM (20 kHz) | Timer / ARR / AF | Encoder (x4 TI12) | Độ rộng counter | Limit switch |
|---|---|---|---|---|---|
| **J1** | `PE9 / PE11` (`TIM1 CH1/2`) | APB2 168 MHz, PSC=0, ARR=8399, AF1 | `PA5 / PA1` (`TIM2 CH1/2`, AF1) | **32-bit** (`ARR=4294967295`) | `PE2` (`GPIO_PULLUP`) |
| **J2** | `PE13 / PE14` (`TIM1 CH3/4`) | APB2 168 MHz, PSC=0, ARR=8399, AF1 | `PC6 / PC7` (`TIM3 CH1/2`, AF2) | **16-bit** (`ARR=65535`) | `PE3` (`GPIO_PULLUP`) |
| **J3** | `PB14 / PB15` (`TIM12 CH1/2`) | APB1 84 MHz, PSC=0, ARR=4199, AF9 | `PD12 / PD13` (`TIM4 CH1/2`, AF2) | **16-bit** (`ARR=65535`) | `PE4` (`GPIO_PULLUP`) |

- **Kiểm chứng wrap-around 16-bit (TIM3/TIM4):**
  - `bsp_encoder_read_raw()` mask `0xFFFFU` cho J2/J3 và `UINT32_MAX` cho J1.
  - `robot3dof_joint_sample()` truyền `j->params.encoder_bits` (`32` cho J1, `16` cho J2/J3) vào `bsp_encoder_delta()`.
  - Đã kiểm thử thực tế trên native test: tràn dương `65500 -> 65535 -> 0 -> ...`, tràn âm `20 -> 0 -> 65535 -> ...`, và phát hiện bước nhảy mơ hồ đúng nửa dải (`0x8000` = 32768) trả `BSP_OVERFLOW_AMBIGUOUS` → fault `R3D_REASON_ENCODER` + coordinated stop.
  - Tốc độ cực đại thiết kế 0.6 rad/s ≈ 0.71 count/ms (tối đa cho phép 32 count/ms << 32768), nên 16-bit counter không bao giờ bị alias ở tốc độ hợp lệ khi lấy mẫu 1 kHz.

---

## 4. Synchronized Trajectory (S-curve 3 khớp & Multi-Waypoint)

1. **S-curve 7 pha đồng bộ (`robot3dof_sync_plan`):**
   - Bước 1: gọi `j1_scurve_initialize()` cho từng khớp để tìm thời gian tối thiểu $T_{i,\min}$.
   - Bước 2: chọn thời gian đồng bộ khả thi $T_{\text{sync}} = \max_i T_{i,\min}$.
   - Bước 3: với mỗi khớp có displacement khác 0 và $T_{i,\min} < T_{\text{sync}}$, áp dụng phép co giãn thời gian đều với $\lambda_i = T_{i,\min}/T_{\text{sync}} \in (0, 1]$:
     $$(V'_i, A'_i, J'_i) = (\lambda_i V_i,\; \lambda_i^2 A_i,\; \lambda_i^3 J_i)$$
     Gọi lại `j1_scurve_initialize()` với bộ tham số đã scale. Tính bất biến toán học đảm bảo: cùng thời điểm bắt đầu/kết thúc $T_{\text{sync}}$, bảo toàn chính xác endpoint, liên tục $C^2$ ($q, \omega, \alpha$), giới hạn $|v| \le V_i$, $|a| \le A_i$, $|j| \le J_i$, xử lý chính xác cả trường hợp full 7 pha, reduced/short move, displacement khác dấu và displacement bằng 0 (khớp có displacement = 0 không bao giờ bật PWM).
2. **Multi-waypoint liên tục không dừng tại waypoint trung gian (`robot3dof_waypoint_plan`):**
   - Với 2 waypoint: ủy quyền trực tiếp sang S-curve đồng bộ 7 pha.
   - Với 3..16 waypoint: sinh các đoạn Quintic Hermite $C^2$ đồng bộ với vận tốc trung gian khác 0 trên các đoạn đơn điệu (chỉ bằng 0 ở hai đầu mút hoặc khi đảo chiều), tự kiểm tra ràng buộc vận tốc/gia tốc/jerk từng đoạn và giữ controller trong trạng thái `TRACKING` xuyên suốt các waypoint trung gian (không buộc dừng/settle tại từng waypoint).

---

## 5. Audit An toàn & Blocker Khớp Chịu Trọng lực (J2 / J3)

### Các biện pháp an toàn đã triển khai trong code
- **Mặc định tất cả PWM disabled:** lúc khởi động tắt servo (`bsp_pwm_stop_servo()`) và disable cả 3 kênh MDD3A trước khi mở 3 encoder.
- **Encoder-only 3 khớp (B1.1):** chỉ đọc raw encoder + wrap-around + raw limit switch `PE2/PE3/PE4`, không bao giờ gọi `enable_motor`/`write_pwm`.
- **Single-joint isolation:** chỉ cho phép bật/ghi PWM đúng khớp được chọn; 2 khớp còn lại giữ trạng thái `ENCODER_ONLY` (PWM disabled) nhưng vẫn đọc encoder để quan sát rung/couplings.
- **Coordinated stop:** bất kỳ lỗi nào ở một khớp (`NO_COUNTS`, `ENCODER`, `DRIVER`, `TRAVEL`, `POSITION`, `ESTIMATOR`, `PI`, `POSITION_FINAL`, `NOT_STOPPED`, `GRAVITY_LOCK`) hoặc lỗi toàn cục (`USER_STOP`, `LINK`, `HEARTBEAT`, `TIMEOUT`, `INTERLOCK/PB7`, `DEADLINE`) đều lập tức tắt PWM cả 3 khớp, xóa `requested`/`applied`/`u_ff`/PI integral, chốt đúng `fault_joint` + `fault_reason` gốc và chuyển các khớp còn lại sang `COORDINATED_STOP`.
- **Không áp dụng máy móc chính sách J1 sang J2/J3:** `reverse_pwm_inhibit = false` và `terminal_pwm_off_allowed = false` mặc định cho J2/J3; không tự thêm gravity compensation hay tăng PWM > 15%.

### Danh sách BLOCKERS khóa kích hoạt phần cứng J2 và J3 (Hardware Actuation LOCKED)

Trên firmware `Robot3DOF_Bench`, **kích hoạt phần cứng J2 và J3 bị khóa cứng ở cả 3 lớp** (`robot3dof_config.h`, `robot3dof_coordinator.c`, và `hw_enable_motor`/`hw_write_pwm` trong `robot3dof_bench_runtime.c` trả `BSP_NOT_READY` / `NACK_STATE`, `lock_mask = 0x06`) do các blocker an toàn chưa được giải quyết:

1. **Chưa có phương án chống rơi / giữ tải trọng lực (Gravity Drop Blocker):** J2 (shoulder) và J3 (elbow) chịu mô-men trọng lực. Hiện chưa có phanh điện từ/cơ khí, đối trọng hay bộ giữ vị trí chủ động (active holding) được kiểm chứng. Khi kết thúc quỹ đạo (terminal PWM-off), khi xảy ra fault/coordinated stop, mất liên lạc UART hoặc ngắt nguồn 12 V, cắt PWM sẽ làm tay máy rơi tự do dưới trọng lực (đã minh chứng trong `test_robot3dof_control.c` Case C).
2. **Chưa xác nhận `encoder_sign` và cực tính motor cho J2/J3:** cả hai đang là `0` (UNKNOWN); cần hoàn thành bước **B1.1 encoder-only** bằng quay tay trước.
3. **Chưa xác nhận Homing, Limit switch polarity, Joint limits & Collision clearance:** `HW_LIMIT_POLARITY_VERIFIED = 0`, `ROBOT_JOINT_LIMITS_VERIFIED = 0`, `ROBOT_HOME_OFFSETS_VERIFIED = 0`, chưa kiểm chứng va chạm cơ khí trong không gian khớp.
4. **Nguồn 12 V 5 A chưa được kiểm chứng cho 3 động cơ chạy đồng thời** (kể cả dòng khởi động/tái sinh trên 2 driver MDD3A).
5. **Chưa có E-stop phần cứng độc lập:** STOP qua UART và chân PB7 đều phụ thuộc CPU/Control Task còn chạy.

---

## 6. Audit Thời gian thực (1 ms) & Bộ nhớ (SRAM1/SRAM2/DMA/Stack/UART)

### 6.1. Giải mã mốc `56730` cycles của J1B15 và dự toán 3 khớp
Phân tích trực tiếp dữ liệu CSV phần cứng J1B15 (`build/j1b15_ff_a15_approach.csv`, `build/j1b15_ff_validation_forward_p03.csv`) tách rõ chi phí chung và chi phí từng khớp:
- **Nguyên nhân đỉnh `56606..56730` cycles (~337.7 µs @ 168 MHz):** chỉ xảy ra **một lần duy nhất ở tick ARM đầu tiên** (state 26) vì `j1_estimator_configure()` gọi `memset(e, 0, sizeof *e)` xóa trắng mảng trace 56.000 byte ngay bên trong tick 1 ms.
- **Chi phí thực trong pha TRACKING (state 27) cho 1 khớp J1:** chỉ **15.591–17.018 cycles** (~92.8–101.3 µs, ~10.1% của chu kỳ 1 ms), gồm:
  - Kalman Filter: `~8.160` cycles (max trace `8.962` ≈ 53.3 µs)
  - S-curve + outer P (10 ms): `~2.581–3.006` cycles (≈ 15.4–17.9 µs; riêng outer P `34` cycles)
  - PI + Model FF + AW: `~1.920–2.091` cycles (≈ 11.4–12.4 µs)
  - Chi phí chung Control Task (notify, UART status, STOP/HB, PB7, telemetry/snapshot): `~3.000–3.600` cycles.
- **Thiết kế 3DOF-B1:**
  - Loại bỏ `memset` buffer trace ở tick ARM (reset O(1) các chỉ số `count/truncated/frozen`), loại trừ hoàn toàn đỉnh 56k cycles.
  - Dự toán 3 khớp tracking đồng thời: `~3 × 14.000 + ~5.000 ≈ 47.000–52.000` cycles (~280–310 µs trên ngân sách 168.000 cycles = ~28–31% chu kỳ 1 ms).
  - **Chưa phải chứng minh WCET phần cứng:** cần đo thực tế trên STM32 qua gói diagnostics `0x76 -> 0xB6` (đã gắn DWT đo `total_max_cycles`, `shared_max_cycles`, `joint[0..2]` max total/estimator/PI cycles, `max_wake_latency_cycles`, `max_jitter_cycles`, `deadline_misses`, `notification_overruns`, `uxTaskGetStackHighWaterMark`, `xPortGetMinimumEverFreeHeapSize` — chỉ gọi stack/heap scan ngoài pha điều khiển tích cực).

### 6.2. Build Keil AC6.24, RAM, DMA & Static Stack

Cả 3 target build sạch **0 Error(s), 0 Warning(s)** bằng **Keil ARM Compiler 6.24** (`-fno-fast-math`):

| Target | Sources | Code (B) | RO (B) | RW (B) | ZI (B) | RAM RW+ZI (B) | HEX SHA256 |
|---|---:|---:|---:|---:|---:|---:|---|
| `Firmware` (Production) | 66 | 50,334 | 654 | 16 | 44,976 | 44,992 | `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B` **(byte-identical)** |
| `J1_Bench` | 73 | 86,756 | 696 | 16 | 103,064 | 103,080 | `4795F31B754CC35B0BFECE60B41C03DEDBD98F7689DE6E17168CF8D65A11F58F` **(byte-identical)** |
| `Robot3DOF_Bench` | 71 | 82,008 | 664 | 16 | 83,536 | **83,552** | `162EFC9A915643C9285EC1ACCBFA77496530BCB9B6046050BAF2EEB776466E48` |

- **Vùng nhớ `Robot3DOF_Bench.map`:**
  - `RW_IRAM1` (SRAM1, base `0x20000000`, max `114.688 B`): sử dụng `0x14660` = **83.552 B** (dư **31.136 B** ngay trong SRAM1).
  - `RW_IRAM2` (SRAM2, base `0x2001C000`, max `16.384 B`): **0 B** sử dụng. Không dùng CCM (`0x10000000`).
  - `rx_dma`: `0x2000B3B8` (256 B, SRAM1); `tx_dma`: `0x2000B864` (256 B, SRAM1); `rx_ring`: `0x2000B4B8` (512 B, SRAM1); `coord`: `0x20001018` (37.384 B, gồm 3 khớp + buffer trace dùng chung `500 × 68 B = 34.000 B`); `drivers`: `0x20000240` (48 B); `ucHeap`: `0x2000B964` (32.768 B).
- **Static Call Graph Stack (`Robot3DOF_Bench.htm`):**
  - Đã phát hiện và xử lý điểm nóng stack ban đầu (`3.408 B + Unknown`) bằng cách lập kế hoạch trực tiếp vào `coord.sync_plan` và chuyển `command_t`/`frame_t` sang static single-owner của ControlTask.
  - Sau tối ưu: `robot3dof_bench_run` Max Depth = **`1.640 B + Unknown`** (trên stack ControlTask `4.096 B`, biên tĩnh `2.456 B`); `robot3dof_coordinator_step` = `800 B + Unknown`; `communication_task_run` = `472 B + Unknown` (trên stack CommTask `2.048 B`). Cần đo `stack_high_water_words` thực tế trên MCU sau khi nạp.
- **Băng thông UART & Snapshot Coherence:**
  - Khung telemetry nguyên tử `0x94` dài `124 B` payload (`132 B` trên đường truyền), mang đồng bộ dữ liệu cả 3 khớp từ cùng một tick 1 ms (không lệch pha/drop cặp khung giữa các khớp).
  - Tần số gửi `25 Hz` (chu kỳ `40 ms`): `132 × 25 = 3.300 B/s` = **28.6%** băng thông UART `115200 8N1` (`11.520 B/s`), còn **71.4% headroom** cho ACK/NACK/diagnostics/heartbeat (`80 B/s` RX).

---

## 7. Kết quả Kiểm thử & Bảo toàn Dữ liệu

| Bộ kiểm thử | Kết quả | Chi tiết |
|---|---|---|
| Native Production/Portable (`run_tests.cmd`, MSVC `/W4 /WX`) | **18/18 PASS** | Algorithm, BSP math, Device, Platform, Controller, Comm, FSM, Safety, Homing, Gripper, Robot, SharedData, UART DMA & Task pipeline |
| Native J1 Baseline (`run_j1_tests.cmd`, MSVC `/W4 /WX`) | **ALL PASS** | Toàn bộ unit test J1 + **77/77 runtime scenarios** + J1B15 FF (28 paired synthetic + 100 safety) |
| Native 3DOF (`run_3dof_tests.cmd`, MSVC `/W4 /WX`) | **ALL PASS** | `test_robot3dof_sync` (đồng bộ, mixed signs, zero disp, short moves, multi-waypoint không dừng), `test_robot3dof_control` (encoder-only + wrap 16-bit/32-bit, gravity lock, single-joint isolation, 3-DOF sync, coordinated stop, mismatch ±20%, stiction 0.025/0.10, uncompensated gravity drop), `test_robot3dof_runtime` (**7/7 scenarios**: encoder-only, J2/J3 lock NACK + reject detail, J1 S-curve+FF, PB7 interlock, HB timeout, tái hiện `NACK 0x73 0x04` do chờ prompt >500 ms, và kịch bản xác nhận bản sửa post-confirmation HB) |
| Python HostTools (`unittest discover`, fake serial) | **68/68 PASS** | 61 test hiện hữu + 7 nhóm test mới `test_robot3dof_bench.py` (0 warning với `-W error`, gồm test chờ xác nhận 3.5 s với ngưỡng HB 500 ms và truy vấn diagnostics khi NACK) |
| Project Isolation Audits | **3/3 PASS** | `check_uart_project.py`, `check_j1_project.py`, `check_3dof_project.py` |
| Keil AC6.24 Rebuilds | **3/3 PASS (0/0)** | `Firmware`, `J1_Bench`, `Robot3DOF_Bench` |
| Protected SHA256 Check (`build/3dof_b1_verification.json`) | **PASS** | `Firmware.hex`, `J1_Bench.hex`, 30 file `Host/host_computer_spg30e/`, 12 file `HardwareTests/J1/`, 28 file `build/j1b15_*.csv` **byte-identical** |

---

## 8. Danh sách File Tạo mới & Chỉnh sửa

- **Tạo mới:**
  - Firmware 3DOF: `Firmware/HardwareTests/Robot3DOF/robot3dof_config.h`, `robot3dof_sync.h`, `robot3dof_sync.c`, `robot3dof_joint.h`, `robot3dof_joint.c`, `robot3dof_coordinator.h`, `robot3dof_coordinator.c`, `robot3dof_bench_runtime.h`, `robot3dof_bench_runtime.c`.
  - Keil target & audit: `Firmware/MDK-ARM/Robot3DOF_Bench.uvprojx`, `Firmware/MDK-ARM/Robot3DOF_Bench.uvoptx`, `Firmware/Tools/check_3dof_project.py`.
  - Tests C & Python: `Firmware/Tests/Unit/test_robot3dof_sync.c`, `Firmware/Tests/Unit/test_robot3dof_control.c`, `Firmware/Tests/Integration/test_robot3dof_runtime.c`, `Firmware/Tests/Unit/run_3dof_tests.cmd`, `Firmware/Tests/HostTools/robot3dof_bench.py`, `Firmware/Tests/HostTools/test_robot3dof_bench.py`.
  - Báo cáo & verification: `Readme/Experiments/3DOF_B1_CONTROL_INTEGRATION.md`, `build/3dof_b1_protected_before.json`, `build/3dof_b1_verification.json`.
- **Chỉnh sửa tối thiểu (bảo vệ bằng `#if defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED`, không ảnh hưởng Production hay J1_Bench):**
  - `Firmware/Communication/command.h`, `Firmware/Communication/command.c`
  - `Firmware/Tasks/control_task.c`, `Firmware/Tasks/communication_task.c`
  - `Firmware/Core/Src/main.c`
  - `Firmware/BSP/bsp_uart.c`
- **Không chỉnh sửa:** `Algorithm/`, `Config/`, `Device/`, `Platform/`, `Controller/`, `Application/`, `Firmware.ioc`, `Firmware.uvprojx`, `J1_Bench.uvprojx`, `HardwareTests/J1/`, `Host/host_computer_spg30e/`, dữ liệu `build/j1b15_*`.

---

## 9. Lệnh CLI Chính xác cho Bước B1.1 (Encoder-Only 3 Khớp)

> [!IMPORTANT]
> **An toàn bắt buộc cho bước B1.1:**
> 1. **NGẮT HOÀN TOÀN nguồn động lực 12 V** cho hai driver MDD3A trước khi nạp và trong suốt bài test encoder-only.
> 2. Người dùng tự mở `Firmware/MDK-ARM/Robot3DOF_Bench.uvprojx` trên Keil µVision, nạp đúng `Robot3DOF_Bench/Robot3DOF_Bench.hex` qua ST-Link SWD và Verify, sau đó nhấn Reset MCU.
> 3. Kiểm tra cổng COM thực của CP2102 (`python -m serial.tools.list_ports -v`, ví dụ `COM11`).

**Bước 1 — Kiểm tra giao tiếp UART (không motion, reset MCU trước khi chạy):**

```powershell
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --ping-only
```

**Bước 2 — Chạy B1.1 Encoder-Only cả 3 khớp (tất cả PWM bị tắt hoàn toàn; reset MCU trước khi chạy):**

```powershell
python Firmware/Tests/HostTools/robot3dof_bench.py COM11 --seq 0 --encoder-only --duration-ms 20000 --trace-window 1 --csv build/3dof_b1_1_encoder_only.csv
```

- Khi được hỏi xác nhận, gõ đúng: **`START ENCODER 3DOF`**.
- Trong 20 giây: quay tay nhẹ lần lượt từng khớp **J1**, rồi **J2** (đỡ tay máy chống rơi), rồi **J3** (đỡ tay máy), đồng thời bấm thử nhẹ từng công tắc hành trình `PE2/PE3/PE4` nếu đã đấu dây để kiểm tra cột `j*_limit_high` và `j*_accumulated`.
- Có thể gõ `STOP` + Enter hoặc nhấn `Ctrl+C` bất cứ lúc nào để dừng sớm; cổng COM sẽ tự đóng sạch và xuất `build/3dof_b1_1_encoder_only.csv`, `.trace.csv`, `.session.json`, `.png` cùng các chỉ số DWT cycles / jitter / stack high-water mark / free heap thực đo từ STM32.

**Kiểm chứng phần mềm offline:**

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
cmd /c Firmware\Tests\Unit\run_3dof_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p "test_*.py" -v
python Firmware/Tools/check_uart_project.py
python Firmware/Tools/check_j1_project.py
python Firmware/Tools/check_3dof_project.py
```

---

## 10. Bước tiếp theo sau B1.1

1. Người dùng thực hiện **B1.1 Encoder-Only** với nguồn 12 V tắt, gửi lại `build/3dof_b1_1_encoder_only.csv`, `.session.json` và chiều quay thực tế quan sát bằng mắt cho J1/J2/J3.
2. Từ dữ liệu B1.1, xác nhận `encoder_sign`, kiểm tra wrap-around TIM3/TIM4, xác nhận mức logic `PE2/PE3/PE4` và đọc thực đo DWT cycles / jitter / stack high-water mark trên STM32 thật.
3. Trước khi mở khóa kích hoạt J2/J3 (B1.2/B1.3): bắt buộc thống nhất và kiểm chứng phương án chống rơi / giữ tải trọng lực, giới hạn góc cơ khí, nguồn 12 V và E-stop phần cứng. Không bypass khóa trọng lực.

---

## 11. Audit & Bản sửa Lỗi `NACK 0x73 0x04` trên Phần cứng STM32

### 11.1. Hiện tượng trên STM32 thực tế
Khi chạy B1.1 (`robot3dof_bench.py COM11 --seq 0 --encoder-only ...`) trên STM32 thật, bước `PING (0x01)` và `PROBE (0x72 -> 0xB5 "3DFB1")` đều thành công, nhưng sau khi người dùng gõ `START ENCODER 3DOF`, MCU từ chối lệnh `0x73` với **`NACK` payload `0x73 0x04`** (`R3D_CMD_ENCODER_ONLY`, `NACK_STATE`).

### 11.2. Đối chiếu 9 hạng mục: Native Stub vs STM32 Thực tế

| Hạng mục audit | Kết quả đối chiếu | Kết luận |
|---|---|---|
| 1. Khởi tạo sau MCU reset | `PROBE (0x72)` thành công chứng minh `ControlTask` đã vào vòng lặp 1 kHz, `coord.mode == IDLE`, `!coord.used`, `ping_verified == true`. | Không phải nguyên nhân |
| 2. ControlTask & encoder init | `bsp_encoder_start(0/1/2)` thành công trước `PROBE`; tick 1 đánh dấu `joints[0..2].sampled = true`. | Không phải nguyên nhân |
| 3. PB7 interlock & limit switch | PB7 được kéo HIGH trong `main.c`; nếu LOW thì `coord.used` đã bị khóa và `PROBE` cũng sẽ bị từ chối. Limit switch `PE2/PE3/PE4` chỉ đọc trạng thái, không chặn `0x73`. | Không phải nguyên nhân |
| 4. **UART sequence & Heartbeat** | **`robot3dof_bench.py` cũ gửi 1 gói `HEARTBEAT (0x50)` TRƯỚC khi gọi `input()` chờ người dùng.** Trong 2–10 s gõ `START ENCODER 3DOF`, không có HB nào được gửi thêm. Khi gửi `0x73`, `common_arm_precheck()` kiểm `(now_ms - heartbeat_ms) >= 500 ms` → trả `false` → **`NACK 0x73 0x04`**. | **ROOT CAUSE CHÍNH** |
| 5–6. Thứ tự gửi command & timeout lúc chờ xác nhận | Host gửi `0x50` → chặn ở `input()` (>500 ms) → gửi thẳng `0x73` không làm mới `0x50` (trái ngược với `j1_smoke.py` vốn gửi `bench.heartbeat()` ngay **sau** `input()`). Ngoài ra `finally:` cũ luôn gửi `CMD_STOP` kể cả khi `--ping-only` hoặc hủy xác nhận, làm chốt `coord.used = true` nếu không reset MCU. | **ROOT CAUSE + Lỗi phụ đã sửa** |
| 7. Điều kiện chuyển `ENCODER_ONLY` | Mọi nhánh lỗi trong `common_arm_precheck()` và `robot3dof_bench_runtime.c` đều trả cùng mã `NACK_STATE (0x04)` nên không phân biệt được lý do cụ thể từ payload NACK 2 B. | Cần cải thiện diagnostics |
| 8. `encoder_sign = 0` & gravity lock | `robot3dof_joint_prepare_passive()` gọi `robot3dof_joint_params_valid(..., false)` — cho phép `encoder_sign = 0` và bỏ qua gravity lock vì `ENCODER_ONLY` không bao giờ bật PWM. | Không phải nguyên nhân |
| 9. Khác biệt native stub vs hardware | `test_robot3dof_runtime.c` bơm HB liên tục mỗi 50 ms và gửi `0x73` chỉ sau 15 ms; `test_robot3dof_bench.py` dùng `input_fn` tức thì (<1 ms) và `Fake3DOFSerial` cũ không kiểm ngưỡng 500 ms. | Đã bổ sung regression |

### 11.3. Bản sửa đã áp dụng (không bỏ bất kỳ safety guard nào)
- **Host ([robot3dof_bench.py](../../Firmware/Tests/HostTools/robot3dof_bench.py)):**
  1. Bỏ gửi heartbeat trước `input()`; gửi **`client.send_heartbeat()` + `sleep(0.02)` ngay SAU khi người dùng xác nhận** (áp dụng cho cả `--encoder-only`, `--single-joint`, `--multi-joint`) và bật `keepalive_hb=True` khi retry lệnh ARM.
  2. Chỉ gửi `CMD_STOP` trong `finally:` khi biến `armed == True` (hoặc khi `KeyboardInterrupt`), không làm khóa session khi chạy `--ping-only` hoặc hủy prompt.
  3. Cấu hình tường minh `serial.Serial(..., bytesize=8, parity='N', stopbits=1, write_timeout=0.1, rtscts=False, dsrdtr=False)`.
  4. Khi nhận NACK cho `0x73/0x74/0x75`, tự động gọi `R3D_CMD_GET_DIAGNOSTICS (0x76)` và in rõ tên mã NACK, `reject_cmd`, `reject_detail` (vd `HEARTBEAT_STALE(10)`), `hb_age_ms` và `lock_mask`.
- **Firmware 3DOF (`robot3dof_config.h`, `robot3dof_coordinator.h/.c`, `robot3dof_bench_runtime.c`):**
  1. Giữ nguyên toàn bộ safety guards (ngưỡng heartbeat `500 ms`, PB7, `n == 1`, token, khóa trọng lực J2/J3, `R3D_HARDWARE_VALIDATED = 0U`).
  2. Bổ sung enum `R3D_REJECT_*` (0..19) và chốt `last_reject_cmd`, `last_reject_detail`, `last_reject_hb_age_ms` vào 4 byte cuối của gói `R3D_MSG_DIAGNOSTICS (0xB6)` (mở rộng `124 -> 128 B`, giữ nguyên Binary V1.0 `NACK` 2 B).
- **Regression mới:**
  - `test_robot3dof_runtime.c` **Scenario 5**: tái hiện chính xác `PING -> PROBE -> HB@20ms -> chờ 2500ms -> 0x73` → xác nhận firmware trả `NACK 0x73 0x04` và `0xB6` báo `R3D_REJECT_HEARTBEAT_STALE (10)`, `hb_age_ms >= 2499`.
  - `test_robot3dof_runtime.c` **Scenario 6**: `PING -> PROBE -> chờ 2500ms không HB -> HB tươi@2520ms -> 0x73@2540ms` → xác nhận **ACK**, 0 motor enable, 3 khớp đọc encoder & wrap-around 16/32-bit thành công.
  - `test_robot3dof_bench.py`: nâng cấp `Fake3DOFSerial` kiểm ngưỡng HB `500 ms`; thêm `test_slow_user_confirmation_refreshes_heartbeat_after_prompt` (trễ xác nhận 3.5 s) và `test_nack_fetches_structured_diagnostics_and_ping_only_no_stop`.

> [!NOTE]
> Bản sửa Host (`robot3dof_bench.py`) tự giải quyết được lỗi `NACK 0x73 0x04` với cả bản firmware trước đó vì guard 500 ms trên MCU đã hoạt động đúng thiết kế. Tuy nhiên khuyến nghị nạp lại bản **`Robot3DOF_Bench.hex` mới** (`SHA256: 162EFC9A915643C9285EC1ACCBFA77496530BCB9B6046050BAF2EEB776466E48`) để có đầy đủ gói diagnostics NACK 128 B trên phần cứng.

