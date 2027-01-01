# J1B11 — Cascade Position–Velocity Hardware Bench

- Ngày: 2026-11-30, Asia/Saigon.
- Root: `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`; branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Working tree có thay đổi kế thừa, chưa commit.
- Kế thừa: `Readme/Context/CONTEXT_CODEX_20261129_152728.md`, source hiện hành, `Readme/Experiments/J1_KALMAN_HARDWARE_PREPARATION.md`, `Readme/Experiments/J1B10_VELOCITY_PI_HARDWARE_TUNING.md` và yêu cầu J1B11 đính kèm.
- Hoàn thành triển khai và chuẩn bị hardware tuning; chưa flash/chạy motor. Không production cascade, active holding, commit/push/merge.

## 1. Baseline và audit

User bàn giao J1B10 đã khảo sát lambda120/80/60ms, chọn60ms, chạy±.6rad/s và validation+.4/+.7rad/s. User báo steady error<1%, tracking RMSE±.6 giảm khoảng43%, không missed tick/invalid trong các phép đã báo cáo; +.4 overshoot6.97% và settling5% không đạt. Đây là bằng chứng user cung cấp, không được tự diễn giải thành validation dưới tải hoặc nhận dạng độc lập inner closed-loop. Chưa có hardware position-control results trong phiên triển khai này.

Tái sử dụng PID, Kalman, raw encoder/wrap/sample cache, rate limiter và lifecycle/trace của bench. Không sửa `Algorithm/pid.c/.h`, `Algorithm/kalman.c/.h` hoặc `robot_config.h`.

Position mode cố định inner PI Kp=.18032, Ki=2.47229, Kd=0, Ts=.001; conditional integration, integral clamp và MDD3A inhibition rollback/deadtime giữ nguyên. Kalman CV position-only, CPR7445/sign-1, Sa=.1/R=5.93538762e-8/P00=R/P11=.01/Joseph, update1ms. Không reset Kalman khi reference đổi hoặc PWM-off, không ép position/velocity estimate về target/0. Legacy velocity mode vẫn giữ default cũ để không phá phép thử cũ; position mode dùng gain đã chọn và không cho tuning inner PI/KF đồng thời.

## 2. Cascade và scheduling

Nominal approximation, không phải identified inner closed-loop:

```text
T_velocity(s) ≈ 1/(.06*s+1)
G_position(s) ≈ 1/[s*(.06*s+1)]
C_position(s) = Kp_position
T_position(s) ≈ Kp_position/(.06*s²+s+Kp_position)
```

Outer P mỗi10 valid Control ticks, giữ output giữa các lần cập nhật:

```text
position_error = theta_target - theta_hat
omega_p = Kp_position * position_error
omega_limited = clamp(omega_p, -velocity_limit, velocity_limit)
```

Mỗi1ms: rate_limit(omega_limited, accel*Ts)→omega_ref; inner error=omega_ref-omega_hat→PI→cap±.15→actuator gating. Không I/D vị trí, feedforward, friction/gravity compensation hoặc kick. Không task mới hoặc Robot Task actuator owner. Tick/time bất thường fault, không chạy bù bằng sample cũ.

Defaults: target+.5rad, outerKp2s^-1, velocity limit.6rad/s, accel/decel2rad/s², tolerance.01rad, arrival velocity.05rad/s, movement timeout10000ms. Outer candidates2/3/4 chưa validated trên hardware.

Config được validate cả Host/MCU trước ARM:

- abs(target)<=1rad, bao gồm zero.
- outerKp.1..4s^-1; velocity limit>0.. .8rad/s; accel.1..2rad/s²; PWM>0..15%.
- tolerance.001.. .01rad; arrival speed>0.. .05rad/s. Không tự mở rộng tolerance/speed threshold.
- movement timeout1..10000ms; toàn session hard ceiling30500ms.
- travel/position độc lập1..976000count, default256. Target phải nằm bên trong cả hai budget theo CPR bench; CLI/MCU reject target vượt budget, không tự tăng giới hạn. +.5rad cần khoảng592.45count nên default256 không đủ.
- Inner Kp/Ki và Kalman chỉ nhận đúng cấu hình đã chọn cho mode này; target/gains cố định toàn phiên, không live tuning/re-arm.

## 3. Baseline, states và arrival policy

IDLE hiện hữu đóng vai trò POSITION_READY trước confirmation. States mới:

| State | ID | Hành vi |
|---|---:|---|
| POSITION_BASELINE |21| No PWM; KF initialized sau quiet150ms; baseline500ms sau ready/quiet |
| POSITION_MOVING |22| P10ms, limiter/PI1ms, kiểm arrival và movement timeout |
| POSITION_SETTLE |23| Disable PI/PWM0, reset integral, theo dõi coast/raw stability |
| POSITION_DONE |24| Chỉ sau final checks; không holding hoặc restart |

ARM có baseline provisional như bench cũ. Khi baseline đứng yên được xác nhận, commit software origin từ sample raw hiện có trước actuation. Translate KF position coordinates theo raw origin, **không reset velocity/covariance**. Đây là relative bench position trong quá trình ARM, không phải absolute/homed robot position. Metadata ghi baseline_raw_count tính từ raw và signed relative count; raw timer không bị ghi zero. Nếu encoder dịch chuyển trong baseline, timer quiet/baseline phải xác nhận lại; chưa ready trước3000ms→NOT_STOPPED.

Zero target đi trực tiếp từ baseline sang settle; **không gọi motor enable**, không outer updates. Final drift vẫn có thể gây lỗi.

Arrival candidate mỗi1ms, sau raw safety và KF validity:

- abs(target-theta_hat)<=tolerance;
- abs(target-raw_relative_theta)<=tolerance;
- abs(omega_hat)<=arrival speed;
- estimator initialized/valid và guards không fault.

Candidate→disable PI/PWM ngay, reset I, giữ KF chạy, settle tối thiểu1000ms và raw quiet>=150ms. Khi stable, kiểm lại cả raw position, KF position và speed; đạt mới POSITION_DONE. Final drift ngoài tolerance→`POSITION_FINAL` fault, không tự chạy lại. Quá3000ms chưa ổn định→NOT_STOPPED. Reference=0 đơn thuần không tạo DONE.

Movement timeout10s tính từ POSITION_MOVING. Emergency STOP, PB7, heartbeat500ms, raw fault/stall, timing, invalid estimator ưu tiên và cắt PWM ngay, không chờ ramp. PWM cap±.15, raw travel/position/path-overflow guards và150ms stall giữ nguyên. Nếu low-speed deadzone không tiến tiếp ngoài tolerance, phải báo fault; không kick hoặc nới guard để hoàn tất test.

Không active holding dưới gravity/load. Motor có thể coast sau disable và count vẫn được ghi. Controller không ép theta_hat về target/omega_hat về0.

## 4. Telemetry và bounded trace

Probe **J1B11**; production wire protocol không đổi. Online20ms:

- 0x92/112B: raw count/delta/relative/path, requested/applied, KF, state/reason/timing.
- 0x93/80B trong position mode: fields velocity PI cũ + target position/error, held outer P/limited output, outer update count, arrival candidate, outer execution cycles/current max.

Host ghép đúng timestamp, không nội suy frame thiếu. CSV có theta_raw/theta_rad, theta_hat, raw1ms derivative snapshot, actual telemetry-interval derivative, omega_hat; phân biệt1ms/20ms như trước. Mode cũ vẫn có packet lengths cũ; tests regression giữ.

Chung một buffer1000samples, record **56B**, tổng56000B; không cấp thêm buffer lớn đồng thời. Record48B PI cũ + outer held request(float32)/outer update counter(u32). Fixed target, tolerance, gains/limits lưu trong session metadata; Host tái dựng position error, limited output, inner P và unsaturated P+I khi phù hợp PI_VALID flag. Không tái dựng held outer P từ estimate mỗi1ms vì outer chỉ update10ms; giá trị held thực sự được lưu.

B1 position wire payload58B (66B/frame gồm overhead), serialize từng field, không memcpy native struct. Windows:

- startup:1000samples từ ARM; default bao gồm650ms baseline và350ms startup;
- approach: bắt đầu khi abs(error)<=max(.05rad, .2*abs(target)) trong moving/settle, capture1000samples; zero move capture settle;
- stop: từ chuyển MOVING→SETTLE; zero move từ BASELINE→SETTLE; capture1000samples.

Capacity/truncated diagnostics giữ, không overwrite. Cửa sổ không được coi là trace toàn phiên. Fault tail có invalid status; chỉ dùng samples phù hợp khi phân tích.

Live bandwidth:(120+88)*50=10400B/s,90.3% TX1152008N1. Vì nếu giữ toàn bộ telemetry trong dump thì headroom chỉ1120B/s, không giả định60s đủ. **Position transfer timeout180s**, no-progress2s, finite request retries như cũ. Sau khi an toàn DONE/fault và MCU chấp nhận metadata request, position mode tạm ngưng report online trong dump; Control/KF/raw monitoring, heartbeat/STOP và Comm owner vẫn hoạt động. Khi đó trace không phải cạnh tranh với stream20ms liên tục. Không thay scheduling/owner/task, không blocking dump trong Control.

Progress25/50/75/100, CRC/SEQ/index/CSV row verification, partial complete=false, auto close và exit codes giữ. Không END-frame wait.

Sau stall/timeout/final-position fault, position Host có thể đợi1.2s với heartbeat rồi thử diagnostic trace qua **MCU safe-dump gate**. Không restart, không bypass quiet/off checks. Nếu encoder/driver/NOT_STOPPED/PB7/link không cho phép hoặc window chưa capture thì trace có thể không lấy được; lỗi/partial vẫn được giữ. Motor/session vẫn FAILED ngay cả khi diagnostic transfer complete=true. Hủy trong giai đoạn chờ/dump cũng giữ incomplete JSON/header/partial. Legacy modes không đổi chính sách fault dump.

## 5. Analysis và metrics

Tool `Firmware/Tests/HostTools/j1_position.py` đọc telemetry và `.position.session.json`, tự tìm trace cùng stem hoặc `--trace`.

Output `.position.analysis.csv`, `.position.json`, `.position.png`.

Plots: target/raw/KF position; errors; outer P/limited/ramped velocity; KF/raw velocity; PWM; inner P/I; approach/settle zoom; timing/safety. Trace1ms thật bổ sung đúng cửa sổ, không upsample20ms để tuyên bố hardware1ms.

Metrics:

- final error=target-raw position tại first DONE/fault/stopped endpoint; signed rad/degree/physical-equivalent count và encoder-sign count error, abs error, KF final error;
- position RMSE/MAE chỉ POSITION_MOVING, không baseline/idle/dump;
- direction-aware raw position overshoot trong move+coast đến endpoint, không nhầm velocity overshoot;
- first observed entry vào tolerance và time đến confirmed DONE (bao gồm stop-confirm dwell, không phải pure plant settling time);
- arrival_success chỉ khi DONE và cả raw/KF/speed thỏa; zero target không có moving metrics giả;
- velocity tracking RMSE, max velocity/PWM, velocity/PWM saturation ratios, AW activity;
- residual net travel/path sau PWM-off từ online snapshots (biên thời gian có độ phân giải20ms);
- observed velocity sign changes, reverse episodes theo initial target direction và episodes ngược command; đây là estimate-based observations, không chứng minh đảo chiều vật lý bằng sensor độc lập;
- final stability observed20ms, thêm caveat MCU checks raw1ms; invalid/missed/snapshot diagnostics và trace completeness.

Feedback/raw encoder cùng nguồn, không phải independent absolute position ground truth hoặc repeatability validation. Không tự chọn gains từ output metrics. Lỗi controller có thể có trace đầy đủ về transfer nhưng vẫn là failed motor session.

## 6. Regression

-18groups native hiện hữu /W4 /WX PASS: `build/j1b11_full_native.log`.
- J1 core, KF, PI, **63runtime scenarios0..62** và position unit/synthetic PASS: `build/j1b11_native.log`.
-47Python tests PASS: `build/j1b11_python.log`; fake serial/temp files, không mở COM11.
- Project/UART audits và diff check PASS.

Coverage mới: positive/negative/zero targets, P output/velocity clamp, 1ms limiter reuse, exact10tick outer scheduling, encoder sign/wrap infrastructure, inner AW/inhibition regression, raw-only/KF-only arrival mismatch, arrival speed threshold, final drift fault/no restart, stall, movement timeout, STOP/PB7/encoder/timing faults, live tuning rejection, trace window/capacity/index0/999/dt999ms, full1000position records/progress/auto close, cancelled partial, diagnostic trace after stall, invalid CLI and target budget. Existing tests retain estimator-invalid, reset/rearm, overflow, original modes/Host timeout/Ctrl+C.

Synthetic ideal first-order motor + quantized encoder, no hardware execution:

| Model | K | tau(s) | Target | Final raw(rad) | Final KF(rad) | DONE(ms) |
|---|---:|---:|---:|---:|---:|---:|
| Nominal |6.741397|.07293653|+.5|.49202111|.49202117|3660|
| Forward identified |6.77722015|.07508465|+.5|.49202111|.49202105|3663|
| Reverse identified |6.70557444|.07078841|-.5|-.49202111|-.49202117|3659|
| Zero target |6.741397|.07293653|0|0|0|1650|

Zero target enables=0, outer_updates=0. Nonzero outer updates201/202; intervals10ms. Finishing around.492 rather than forcing.5 demonstrates tolerance-based disable, not assignment to target. These are synthetic results only, do not demonstrate deadzone/friction/gravity behavior or hardware position accuracy.

Commands:

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_uart_project.py
python Firmware/Tools/check_j1_project.py
```

## 7. Keil AC6.24 và resources

Both targets full rebuild:0errors/0warnings. Logs `Firmware/MDK-ARM/J1_Bench_j1b11_rebuild.log`, `Firmware/MDK-ARM/Firmware_j1b11_rebuild.log`.

| Target | Code | RO | RW | ZI | Flash Code+RO+RW | RAM RW+ZI |
|---|---:|---:|---:|---:|---:|---:|
| Bench |66908|696|16|102416|67620|102432|
| Production |50334|654|16|44976|51004|44992|

Bench LR_IROM1 allocated0x10828=67624B gồm alignment. RW_IRAM1 size0x18810=100368B; RW_IRAM2 size0x810=2064B. Tổng102432B trong128KiB SRAM thường. Không CCM. Linker đã đặt một số objects ở SRAM2; RXDMA0x2001C480/256B vẫn thuộc regular DMA-accessible SRAM2, ring0x2000F82C/512B ở SRAM1.

Estimator object0x20000ED8/56152B, trace offset152byte, array0x20000F70..trước0x2000EA30 (56000B). Velocity/position context0x2001C704/204B. Heap32768B tại0x2000FBB0, MSP1024B tại0x20018410. Không cộng task stacks lần hai vào static RAM vì cấp từ heap đã reserved.

Control stack giữ4096B bench-only từ J1B10. Static known callgraph2072B+unknown; chưa đo stack high-water/ISR/FPU context trên hardware. Không thay priorities/TIM6/RTOS tasks hoặc production stack2048B. DWT bổ sung current/max outer cycles (0 ở tick không update), giữ estimator/PI/control-stage profiling; không tuyên bố WCET. Control-stage definition như J1B10, không bao gồm toàn bộ report enqueue/snapshot overhead.

HEX:

- `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`: SHA256 `D761BBE9B5A7569855DB5E0840D569EBA7861ACD6CF2FECEB02EE038DD6C5327`.
- `Firmware/MDK-ARM/Firmware/Firmware.hex`: trước/sau cùng `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`.

Production HEX byte-identical;71bench sources/66production. No production Algorithm/config/protocol changes.

## 8. Exact hardware command đầu tiên

Motor J1 rời, gá chắc, trục tự do, có giám sát và cutoff. User tự nạp project `Firmware/MDK-ARM/J1_Bench.uvprojx` bằng Keil/ST-LinkSWD. CP2102 COM11, USART1DMA1152008N1. Reset MCU trước mỗi phiên, dùng Host/HEX cùng J1B11.

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --position-control --target-position 0.5 --position-kp 2.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-timeout-ms 10000 --position-trace --position-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1b11_p05_kp2_startup.csv
```

25000counts chỉ dùng nếu phù hợp bàn thử đã kiểm tra; code không tự tăng default256 hoặc bỏ guard. Target+.5 không hợp default256 nên phải chọn verified budgets phù hợp.

Confirmation riêng: **ARM START POSITION J1**. Không dùng START velocity. Sau arrival/settle/DONE đợi progress và verified đến SESSIONCompleted/Serialportclosed. STOP+Enter/Ctrl+C luôn là emergency stop, không chờ approach/rate limiter hoàn thành.

Phân tích:

```powershell
python Firmware/Tests/HostTools/j1_position.py build/j1b11_p05_kp2_startup.csv
```

Artifacts: `.csv`, `.position.session.json`, `.trace.csv/.trace.json`, `.position.analysis.csv/.position.json/.position.png`. Session phân biệt motor_complete/trace_complete/serial_closed/outcome/error; diagnostic transfer complete không đổi failed motor thành success.

Sau khi user đánh giá test đầu, reset và thu final approach hoặc stop riêng bằng cách thay `--position-trace-window approach` hoặc `stop` và đổi tên CSV. Không tự chạy chuỗi/tự đổi target chiều. Ví dụ final approach:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --position-control --target-position 0.5 --position-kp 2.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-trace --position-trace-window approach --travel-limit 25000 --position-limit 25000 --csv build/j1b11_p05_kp2_approach.csv
python Firmware/Tests/HostTools/j1_position.py build/j1b11_p05_kp2_approach.csv
```

Negative target khảo sát sau reset/giám sát riêng: đổi `--target-position -0.5` và stem mới. Outer candidates3/4 chỉ đổi trước ARM sau khi đã đọc dữ liệu2.0; không tuning inner PI/KF đồng thời. Không nới tolerance/arrival speed hoặc stall để che low-speed tracking failure.

## 9. Files và hạn chế

Mới: `Firmware/HardwareTests/J1/j1_position.c`, `Firmware/Tests/Unit/test_j1_position.c`, `Firmware/Tests/HostTools/j1_position.py`, `test_j1_position.py`, báo cáo này.

Sửa: `HardwareTests/J1/j1_smoke.c/.h` (states/terminal/common raw monitor), `j1_velocity.c/.h` (shared cascade lifecycle), `j1_estimator.c/.h` (56B/window), `j1_bench_runtime.c` (0x6C/80Bmetadata/dump pause); `Communication/command.c/.h` (bench config), `MDK-ARM/J1_Bench.uvprojx`, `Tools/check_j1_project.py`; native runner/estimator size assertion/runtime scenarios; Host `j1_smoke.py`, `j1_sysid.py`, `j1_kalman.py` và protocol fixture identifiers. Các đường dẫn rút gọn tương đối Firmware/. No changes Algorithm/robot_config.h/production controller. Logs/build artifacts sinh lại theo lệnh trên.

Chưa kiểm chứng position hardware, low-speed deadzone, drift/coast/overshoot, repeatability, absolute accuracy, actual stack/heap/timing/WCET hoặc behavior khi gắn robot/tải. Inner transfer1/(.06s+1) chỉ nominal approximation, chưa independently identified như user đã nêu. Dữ liệu tốc độ+.4 có overshoot/settling hạn chế cũng không bảo đảm behavior tốc độ rất thấp lúc approach. Giai đoạn này move-relative rồi disable, không active holding/production cascade.
