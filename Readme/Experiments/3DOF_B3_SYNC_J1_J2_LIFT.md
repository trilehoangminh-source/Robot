# 3DOF-B3 — Synchronized J1/J2 Lift-only Trajectory

> **Hardware Validation Status:** `hardware_validated = false` (`R3D_HARDWARE_VALIDATED = 0U`)
> **Target:** `Robot3DOF_Bench` (`STM32F407VET6`, 168 MHz, FreeRTOS, Keil AC6.24)
> **Hardware Safety Gate:** **J2 & J3 gravity lock REMAINS ACTIVE (`lock_mask = 0x06`)**. Chưa flash và chưa chạy động cơ trên robot thật.

---

## 1. Mục tiêu và Kế thừa Baseline

Giai đoạn **3DOF-B3** triển khai và kiểm thử hoạch định quỹ đạo đồng thời **J1 + J2** trên `Robot3DOF_Bench` trong khi **J3 luôn disabled**:

| Khớp | Dịch chuyển dự kiến | Chế độ / Trạng thái kết thúc | Ghi chú |
| --- | --- | --- | --- |
| **J1** | `+0.3 rad` | `TRACKING -> TERMINAL -> SETTLE -> DONE` (baseline J1B15) | Khớp dẫn hướng (dominant), `time_scale = 1.000`, `duration = 1055 ms`, `reverse_pwm_inhibit = true` |
| **J2** | `+0.1 rad` (từ mốc dưới `q2 = 0 rad`) | `TRACKING -> TERMINAL -> HOLDING -> DONE` (lift-only B2) | Đồng bộ theo J1 (`time_scale ≈ 0.527`, `duration = 1055 ms`), `lift_only = true`, `reverse_pwm_inhibit = false` |
| **J3** | `0.0 rad` | `ENCODER_ONLY` (disabled hoàn toàn) | `active_mask = 0x03`, `enable_calls[2] == 0`, `write_calls[2] == 0`, luôn giữ gravity lock |

Toàn bộ bộ điều khiển kế thừa nguyên vẹn từ **J1B15** (không tuning gain ở giai đoạn này):
- 7-phase S-curve + uniform time-scaling (`V = 0.4 rad/s`, `A = 1.5 rad/s²`, `J = 40 rad/s³`).
- Model-based Feedforward (`K = 6.741397`, `tau = 0.07293653`), Cascade P–PI (`pos_kp = 3.0`, `vel_kp = 0.18032`, `vel_ki = 2.47229`), Kalman Filter (`Sa = 0.1`, `R = 5.93538762e-8`).
- Giới hạn: `vel_limit = 0.6 rad/s`, `accel_limit = 2.0 rad/s²`, **PWM cap `<= 15%`**, `pos_tol = 0.01 rad`, `arrival_vel = 0.05 rad/s`, `inner = 1 ms`, `outer = 10 ms`.

---

## 2. Thiết kế và Ràng buộc Kỹ thuật B3

### 2.1. Kiểm tra mục tiêu so với vị trí hiện tại (không chỉ `target > 0`)
- Bổ sung `robot3dof_joint_current_angle_rad()` và `start_rad` vào [robot3dof_joint.h](../../Firmware/HardwareTests/Robot3DOF/robot3dof_joint.h) / [robot3dof_joint.c](../../Firmware/HardwareTests/Robot3DOF/robot3dof_joint.c) và [robot3dof_coordinator.c](../../Firmware/HardwareTests/Robot3DOF/robot3dof_coordinator.c).
- Trước khi hoạch định quỹ đạo đồng bộ (`robot3dof_coordinator_arm_sync()`), hệ thống đọc góc hiện tại `cur_q = robot3dof_joint_current_angle_rad(&c->joints[i])`:
  - Nếu khớp `lift_only` (J2) và `target[i] <= cur_q` (ví dụ đang ở `q2 = 0.10 rad` mà lệnh yêu cầu `target = 0.08 rad` dù `0.08 > 0`), firmware **từ chối ngay** với `R3D_REJECT_DIRECTION_FORBIDDEN (20)` — không cho phép hạ xuống hoặc tự động quay về gốc.
  - S-curve được hoạch định từ `start[i] = cur_q` tới `eff_target[i]`, dịch chuyển `fabsf(target - cur_q)` được kiểm tra so với `travel_limit` và `position_limit`.
  - Ở HostTools [robot3dof_bench.py](../../Firmware/Tests/HostTools/robot3dof_bench.py), bổ sung `--current-q2` để chặn trước các lệnh hạ so với vị trí hiện tại trước khi gửi frame UART.

### 2.2. Tách bạch rõ ràng: Hướng quỹ đạo tham chiếu ≠ Dấu mô-men điều khiển
- **Quỹ đạo tham chiếu không giảm (`lift_only = true` trên J2):**
  - Firmware từ chối nếu `desired->omega < -1e-6f`.
  - Trong cả `R3D_STATE_TRACKING` lẫn `R3D_STATE_HOLDING`, vận tốc tham chiếu `outer_limited` được kẹp trong `[0.0f, velocity_limit]` → toàn bộ quỹ đạo J2 không có vận tốc tham chiếu âm (`reference >= 0.0f` ở mọi tick 1 ms).
- **Dấu mô-men điều khiển (`reverse_pwm_inhibit = false` trên J2):**
  - Cửa sổ đầu ra của vòng PI+FF cho J2 vẫn giữ đối xứng `[-15%, +15%]`, cho phép bộ điều khiển hãm/triệt tiêu quán tính khi cần mà không đánh đồng hạn chế hướng chuyển động với hạn chế dấu mô-men.
  - J1 giữ nguyên `reverse_pwm_inhibit = true` theo baseline J1B15 (tính theo dấu dịch chuyển `target_rad - start_rad`).

### 2.3. Chu trình kết thúc bất đối xứng: J1 (`SETTLE -> DONE`) vs J2 (`HOLDING -> DONE`)
- Cả J1 và J2 kết thúc pha `TRACKING` đồng thời ở `t = 1055 ms`, sau đó đi qua `TERMINAL`:
  - **J1** (`hold_on_complete = false`, `terminal_pwm_off_allowed = true`): tắt PWM → `SETTLE` (tối thiểu 500 ms + 50 ms yên) → `DONE`.
  - **J2** (`hold_on_complete = true`, `terminal_pwm_off_allowed = false`): chuyển sang `R3D_STATE_HOLDING` (mặc định `R3D_J2_DEFAULT_HOLD_MS = 3000 ms`, PWM `<= 15%`, giữ tải chủ động và giám sát `R3D_REASON_HOLD_DROP` nếu sụt > 0.025 rad). Khi đạt `hold_timeout_ms`, bổ sung cửa sổ 200 ms chờ `robot3dof_joint_at_target(j)` ổn định qua nhiễu lượng tử 1 count của Kalman velocity (hoặc báo lỗi `R3D_REASON_POSITION_FINAL` nếu không đạt) trước khi tắt PWM sang `DONE`.
  - Bởi vì `3000 ms > 550 ms`, J1 luôn kết thúc `SETTLE -> DONE` trong lúc J2 vẫn giữ tải chủ động, không làm ngắt sớm `HOLDING`.

### 2.4. Phát hiện vật lý quan trọng khi đồng bộ J2 (+0.1 rad) theo J1 (+0.3 rad)
- Khi giãn thời gian J2 (`T2_min ≈ 556 ms`) khớp với J1 (`T1 = 1055 ms`), hệ số co giãn là `time_scale[1] ≈ 0.527`.
- Do gia tốc tỉ lệ `λ² ≈ 0.278` và jerk tỉ lệ `λ³ ≈ 0.146`, mô-men khởi phát ban đầu của J2 trong 150 ms đầu yếu hơn ~6.8 lần so với chạy J2 đơn lẻ:
  - Với tải trọng lực nhẹ / có đối trọng (`-0.015` PWM tương đương ~10% giới hạn 15% PWM): J2 bứt phá sớm trước 150 ms, bám đồng bộ với J1, giữ tại `q2 = 0.1004 rad` (`|err| < 0.001 rad`), `u = +0.0150` PWM.
  - Với tải trọng lực tĩnh chưa bù lớn (`-0.05` PWM tương đương ~33% giới hạn 15% PWM): J2 chưa tạo đủ mô-men để nhích 1 count encoder trong 150 ms đầu → guard **`NO_COUNTS` (150 ms)** kích hoạt trung thực `R3D_REASON_NO_COUNTS` và lập tức kích hoạt **coordinated stop** dừng cả J1, J2, J3.
- **Quyết định kỹ thuật:** Không nới lỏng guard `NO_COUNTS` (150 ms), không tăng PWM cap (> 15%), không tuning thêm FF trọng lực ở B3. Rủi ro breakaway này cần được đánh giá khi có dữ liệu thực nghiệm J2 đơn khớp ở B2 và cơ cấu đối trọng/chống rơi.

### 2.5. Kiểm tra va chạm khi J1 và J2 chuyển động đồng thời
- HostTools [robot3dof_bench.py](../../Firmware/Tests/HostTools/robot3dof_bench.py) bổ sung cờ bắt buộc `--clearance-verified` khi `joint_mask` kích hoạt đồng thời J1 và J2 (`mask & 0x03 == 0x03`), từ chối gửi lệnh nếu chưa xác nhận khoảng trống quét (swept volume) của cần J2+J3 khi J1 xoay `+0.3 rad` (~17.2°) đồng thời J2 nâng `+0.1 rad` (~5.7°).
- Đồng thời cấm mục tiêu J3 khác `0.0` khi J3 đang disabled (`mask & 0x04 == 0`), và giữ nguyên cổng kiểm tra `probe["lock_mask"]` để chặn tuyệt đối mọi lệnh kích hoạt J2/J3 trên phần cứng còn đang khóa.

---

## 3. Kết quả Kiểm thử, Build Keil AC6.24 và Đối soát Tài nguyên

### 3.1. Regression Tự động (100% PASS)

| Bộ kiểm thử | Lệnh thực thi | Kết quả | Phạm vi xác minh B3 |
| --- | --- | --- | --- |
| **3DOF Native Sync** | `test_robot3dof_sync.exe` | **PASS** | Parity S-curve 7 pha & time-scaling |
| **3DOF Native Control** | `test_robot3dof_control.exe` | **PASS** (8 nhóm test, gồm B3 Cases A–E) | Sync J1 `+0.3` / J2 `+0.1` / J3 `0` (`1055 ms`), `j2.desired.omega >= 0` & `j2.reference >= 0` mọi tick 1 ms, `reverse_pwm_inhibit == false`, J1 `SETTLE -> DONE` vs J2 `HOLDING -> DONE`, J3 `enable=0, write=0`, từ chối `0.08 < 0.10` (`R3D_REJECT_DIRECTION_FORBIDDEN`), nâng tiếp `0.10 -> 0.20`, J2 encoder treo (`NO_COUNTS` -> coordinated stop), J1 fault -> coordinated stop, tải nặng `-0.05` PWM chậm breakaway -> `NO_COUNTS` + coordinated stop |
| **3DOF Native Runtime** | `test_robot3dof_runtime.exe 0..8` | **9/9 PASS** | Scenario 8: phần cứng còn `lock_mask = 0x06` từ chối cả `(0.3, -0.1, 0)` lẫn `(0.3, +0.1, 0)` với `NACK_STATE (0x04)`, `R3D_REJECT_GRAVITY_LOCK`, `0` lần bật motor |
| **Production Native** | `run_tests.cmd` | **18/18 PASS** | Không ảnh hưởng đường dẫn Production |
| **J1 Bench Native** | `run_j1_tests.cmd` | **PASS** (gồm 77/77 `test_j1_runtime`) | Bảo toàn J1B15 baseline |
| **Python HostTools** | `unittest discover -s Firmware/Tests/HostTools` | **71/71 PASS** (gồm 10/10 `test_robot3dof_bench.py`, `-W error`) | Cổng `--clearance-verified`, `--current-q2`, cấm J3 ≠ 0, cổng `lock_mask = 0x06`, `telemetry_audit` |
| **Project Audits** | `check_uart_project.py`, `check_j1_project.py`, `check_3dof_project.py` | **3/3 PASS** | Cấu hình AC6.24, DMA, IRQ, TIM1/2/3/4/12/6, gravity lock |

### 3.2. Keil AC6.24 Build, Tài nguyên RAM / Stack / Heap / UART

Chi tiết lưu trong [build/3dof_b3_verification.json](../../build/3dof_b3_verification.json):

| Target | Kết quả build | Program Size | SHA256 `.hex` | Bảo toàn |
| --- | --- | --- | --- | --- |
| **Robot3DOF_Bench** | **0 Error(s), 0 Warning(s)** | `Code=85520 RO=664 RW=16 ZI=83736` | `8060CB7A19B8439F9700CE4D212E2860FA9C37C6A2D29E7EA575C5104D1C5424` | Target B3 mới |
| **Firmware (Production)** | **0 Error(s), 0 Warning(s)** | `Code=50334 RO=654 RW=16 ZI=44976` | `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B` | **Byte-identical** |
| **J1_Bench** | **0 Error(s), 0 Warning(s)** | `Code=86756 RO=696 RW=16 ZI=103064` | `4795F31B754CC35B0BFECE60B41C03DEDBD98F7689DE6E17168CF8D65A11F58F` | **Byte-identical** |

- **Bảo toàn file bảo vệ:** `70/70` tệp trong `build/3dof_b1_protected_before.json` (`Firmware.hex`, `J1_Bench.hex`, `Host/host_computer_spg30e/*`, `Firmware/HardwareTests/J1/*`, `build/j1b15_*.csv`) khớp SHA256 tuyệt đối (`0` mismatches).
- **Phân bổ SRAM (`Robot3DOF_Bench`):**
  - `RW_IRAM1 (SRAM1 0x20000000)`: `83,752 / 114,688 B` (`73.0%`).
  - `RW_IRAM2 (SRAM2)`: `0 / 16,384 B`, CCM: `0 B`.
  - DMA buffers & coordinator nằm an toàn trong SRAM1: `rx_dma @ 0x2000b480 (256 B)`, `tx_dma @ 0x2000b92c (256 B)`, `coord @ 0x20001098 (37,440 B)`.
- **Stack & Heap:**
  - Static callgraph `robot3dof_bench_run`: `Max Depth = 1632 + Unknown Stack Size` trên `ControlTask` stack `4,096 B` (dư địa lớn; đo thực tế STM32 ở B1: `stack_high_water_words = 650` ≈ `2,600 B` trống, `min_free_heap = 22,064 B`).
- **Timing 1 kHz & Băng thông UART:**
  - Chu kỳ thực đo STM32 khi chỉ J1 bám quỹ đạo: `total_max_cycles = 18,850` (~112.2 µs @ 168 MHz, 11.2% của chu kỳ 1 ms). Ước tính khi J1 + J2 cùng chạy kín: `~33,000–36,000` cycles (~200–215 µs, ~21% của 1 ms) — cần đo trực tiếp trên MCU khi mở khóa (không xem là WCET proof).
  - Telemetry 3 khớp nguyên tử (`0x94`): payload `124 B` (`132 B` trên đường dây) ở `25 Hz` (40 ms) = `3,300 B/s` (`28.6%` băng thông 115200 8N1).

---

## 4. Lệnh CLI Kiểm thử Đồng bộ J1/J2 (Lift-only)

> **Cảnh báo:** Ở firmware hiện tại (`lock_mask = 0x06`), lệnh chạy đồng bộ J1+J2 sẽ **bị chặn ở cả Host CLI lẫn STM32 firmware (`NACK_STATE / R3D_REJECT_GRAVITY_LOCK`)** cho đến khi hoàn thành đủ điều kiện mở khóa ở Mục 6.

### Bước 1 — Kiểm tra kết nối & trạng thái khóa (Zero-PWM)
```powershell
python Firmware/Tests/HostTools/robot3dof_bench.py COMx --ping-only
```

### Bước 2 — Chẩn đoán chân encoder TIM2/TIM3/TIM4 (Zero-PWM, bắt buộc làm trước nếu J2 chưa có counts)
```powershell
python Firmware/Tests/HostTools/robot3dof_bench.py COMx --encoder-diag --diag-samples 40 --diag-interval-ms 250 --csv build/3dof_b3_enc_diag.csv
```

### Bước 3 — Lệnh chạy đồng bộ J1 (+0.3 rad) + J2 (+0.1 rad lift-only), J3 disabled (chỉ dùng SAU KHI đạt đủ Hardware Safety Gate và cập nhật `<SIGN_J2>` đã xác nhận)
```powershell
python Firmware/Tests/HostTools/robot3dof_bench.py COMx `
  --multi-joint --allow-multi-joint --clearance-verified `
  --joint-mask 3 `
  --current-q2 0.0 `
  --targets 0.3 0.1 0.0 `
  --encoder-signs -1 <SIGN_J2> 0 `
  --travel-limits 500 220 256 `
  --position-limits 500 220 256 `
  --timeout-ms 8000 `
  --trace-window 1 `
  --csv build/3dof_b3_sync_j1p03_j2p01.csv
```
*(Xác nhận tay khi CLI hỏi: gõ chính xác `ARM START 3DOF SYNC`; nhấn `s` + Enter hoặc hạ `PB7` bất cứ lúc nào để dừng khẩn cấp toàn bộ 3 khớp.)*

---

## 5. Dữ liệu Telemetry và Trace cần Thu thập & Kiểm định

Sau mỗi lần chạy, kiểm tra 3 tệp xuất ra (`*.csv`, `*.trace.csv`, `*.session.json`, đặc biệt khối `summary["telemetry_audit"]`):

| Hạng mục | Trường telemetry / diagnostics | Tiêu chí kiểm định |
| --- | --- | --- |
| **Đồng bộ & vị trí cuối** | `j1_theta`, `j2_theta`, `j1_state`, `j2_state`, `sync_plan.duration_ms` | J1 đạt `0.30 ± 0.01 rad` (`SETTLE -> DONE`), J2 đạt `0.10 ± 0.01 rad` (`HOLDING -> DONE`), đồng bộ thời gian `1055 ms` |
| **Quỹ đạo J2 không giảm** | `j2_ref` (`telemetry_audit.j2_min_reference`) | `>= 0.0 rad/s` xuyên suốt toàn bộ `TRACKING`, `TERMINAL`, `HOLDING` |
| **Trạng thái HOLDING J2** | `j2_state == 10 (HOLDING)`, `j2_applied`, `fault_reason` | Có quan sát pha `HOLDING`, `|j2_applied| <= 0.15`, không có `HOLD_DROP (23)` hay `LOWER_LIMIT (21)` |
| **Cô lập J3** | `j3_state`, `j3_requested`, `j3_applied`, `telemetry_audit.j3_always_disabled` | J3 luôn `ENCODER_ONLY (1)`, `requested == 0`, `applied == 0` |
| **Real-time & hệ thống** | `total_max_cycles`, `max_jitter_cycles`, `missed_ticks`, `deadline_misses`, `stack_high_water_words`, `min_free_heap` | `missed_ticks == 0`, `deadline_misses == 0`, `total_max_cycles < 84,000` (< 50% chu kỳ 1 ms), `stack_high_water_words > 200`, `min_free_heap > 10,000 B` |
| **Tương tác breakaway J2** | `j2_count`, `j2_delta`, `first_pwm_ms`, `first_count_ms` (trong `*.trace.csv`) | Xác nhận `first_count_ms - first_pwm_ms < 150 ms`; nếu vượt 150 ms do tải tĩnh trọng lực chưa bù, ghi nhận trung thực fault `NO_COUNTS` + coordinated stop |

---

## 6. Điều kiện Bắt buộc trước khi Mở khóa Chạy Thật (Hardware Safety Gate)

Hiện tại **CHƯA ĐƯỢC PHÉP** chạy đồng bộ J1+J2 trên robot thật vì còn thiếu 4 điều kiện sau:

1. **Xác nhận Encoder J2 (`TIM3`, `PC6/PC7`) trên phần cứng thật:** Phải chạy `--encoder-diag` (và `--encoder-only` với nguồn 12 V cấp cho mạch encoder nếu rail encoder phụ thuộc 12 V) để xác minh mức chân `PC6/PC7` đổi trạng thái và `TIM3->CNT` tăng/giảm đúng khi di chuyển J2 bằng tay (loại trừ nguyên nhân zero counts trước đó).
2. **Xác nhận `encoder_sign` và cực tính motor J2 (`TIM1 CH3/4`, `PE13/PE14`):** Xác định chắc chắn dấu `+1` hay `-1` tương ứng với chiều **nâng lên** (`+q2`) và chiều PWM dương tạo mô-men **nâng lên**, sau đó hoàn thành thử nghiệm đơn khớp J2 lift-only `+0.1 rad` (3DOF-B2) trước khi ghép đồng bộ với J1.
3. **Bố trí cơ cấu chống rơi độc lập với nguồn điện cho J2:** Bắt buộc có chốt cơ khí / dây treo / đệm chắn / đối trọng giữ cánh tay không rơi tự do khi kết thúc `HOLDING`, khi nhấn `STOP`, khi xảy ra `FAULT` (`NO_COUNTS`, mất heartbeat, mất `PB7`) hoặc khi mất nguồn 12 V / 24 V.
4. **Xác nhận khoảng hở va chạm cho quỹ đạo đồng thời J1 `+0.3 rad` + J2 `+0.1 rad`:** Kiểm tra trực quan toàn bộ không gian quét (cáp điện, khung đế, khớp J3 đang khóa/đỡ cơ khí) trước khi truyền cờ `--clearance-verified`.

Chỉ sau khi 4 điều kiện trên được xác nhận bằng bằng chứng thực nghiệm mới được phép mở khóa J2 trong firmware; **J3 vẫn tiếp tục giữ disabled và gravity-locked**, và `hardware_validated` giữ `false`.
