# J1B13 — Quintic Trajectory Tracking

Ngày 2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`; branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Working tree có nhiều thay đổi kế thừa chưa commit; không reset hoặc ghi đè. Kế thừa AGENTS người dùng cung cấp, context Codex mới nhất `CONTEXT_CODEX_20261129_152728.md`, báo cáo J1B11 cascade/UART/final approach và J1B12 minimum velocity/braking. Không có AGENTS.md/Skill.md riêng trong repository.

Đã triển khai mode bench độc lập, chạy regression và rebuild. **Chưa flash/chạy motor hoặc xác nhận J1B13 hardware PASS.** Có những synthetic cases cố ý xác nhận FAULT; không biến chúng thành tracking PASS bằng nới guard. Không tích hợp GUI/IK/FK/collision/ba khớp, không PID mới, không acceleration feedforward vào PWM, không commit/push/merge.

## 1. Đóng J1B12 bằng dữ liệu có thật

Đọc toàn bộ CSV, trace CSV và JSON hiện có của17sessions trong `build/j1b12*`. Tính lại endpoint raw error từ CSV và đối chiếu session/DONE, không tự tạo dữ liệu thực nghiệm thiếu. Danh sách từng session, số dòng, SHA256 và kết quả: [build/j1b13_j1b12_closeout.json](../../build/j1b13_j1b12_closeout.json).

| Nhóm thực nghiệm | Kết quả | Absolute endpoint error(rad) |
|---|---|---|
|Kp2, ±0.5,3lần/chiều|6/6 PASS|0.00375917..0.00460312|
|Kp3, ±0.5,3lần/chiều|6/6 PASS|0.00291523..0.00544707|
|Kp3 validation ±0.3 và±0.8|4/4 PASS|0.00162616..0.00668985|
|Kp4,+0.5|1 FAIL, POSITION_FINAL16|0.034985210980|

Tổng16PASS/17,1FAIL. Riêng `j1b12_reverse_p05_kp2_run3` **thiếu `.position.json`, `.position.analysis.csv`, `.position.png`**; CSV, session và trace vẫn tồn tại. Session complete=true, CSV có POSITION_DONE24 và endpoint error0.004603119501rad; xác nhận từ dữ liệu đó, không giả rằng analysis files đã có hoặc tự tạo lại chúng vào bộ dữ liệu gốc.

Kp4: braking10446ms, remaining0.105032802rad, threshold0.105615526rad, estimated speed0.569481075rad/s, count−468. PWM-off10678ms/count−550; cuối−551/theta0.465014789rad. Sau braking chỉ đi thêm83count≈0.070047600rad, thiếu≈0.034985rad; first fault11678ms/stateSETTLE/reason16, lifecycle invalid cause4. Bằng chứng phù hợp envelope hãm quá sớm ở vận tốc cao, không numerical Kalman failure.

**Baseline thực nghiệm J1B12 được chọn: position Kp3.0; Kp2.0 dự phòng.** Không đổi behavior/default của mode J1B12 đã phát hành: legacy CLI vẫn giữ default2 để tránh thay đổi âm thầm; khi chạy baseline đã chọn phải chỉ định `--position-kp 3.0`. Mode J1B13 mới default3.0. Floor/braking latch J1B12 chỉ nằm trong các state cũ, không chạy trong trajectory states.

## 2. Source Host tham khảo, chỉ đọc

Đã đọc trực tiếp `Host/host_computer_spg30e/`:

- `kinematics_spg30e.py:396`, `time_scaling_arrays()`: Quintic s/sd/sdd.
- `workspace_planner.py:280` trở đi: q=qa+s*dq, qd=sd*dq, qdd=sdd*dq; derivatives analytic, không lấy finite difference làm reference.
- `serial_stm32.py:541` trở đi: production UART V1.0 upload BEGIN0x22→POINT0x21(`<HHI3f`, rad, timestamp ms, tối đa128points)→START0x23. Chỉ tham khảo framing/SEQ/ACK/units; không dùng pipeline GUI upload để điều khiển mode bench này.
- README Host để xác định phạm vi chương trình và cấu hình cũ; **không sao chép tham số motor SPG30E, DH hoặc gains của GUI**.

Hash trước/sau và danh sách đủ38files giữ nguyên, kể cả không tạo thêm file/cache trong Host: [build/j1b13_host_source_hashes.json](../../build/j1b13_host_source_hashes.json). Golden tests tách AST của đúng function vào bộ nhớ, không import GUI/module Host hoặc ghi source.

## 3. Generator C portable và feasibility

`Firmware/HardwareTests/J1/j1_quintic.c/.h` chỉ dùng standard C, không HAL/RTOS/UART. Với T=duration_ms/1000, u=elapsed_ms/duration_ms:

```text
s   = 10u³ − 15u⁴ + 6u⁵
sd  = (30u² − 60u³ + 30u⁴)/T
sdd = (60u − 180u² + 120u³)/T²
theta_d = theta_start + (theta_target-theta_start)*s
omega_d = (theta_target-theta_start)*sd
alpha_d = (theta_target-theta_start)*sdd
```

Implement dạng factor hóa tương đương để giảm cancellation. u=0 trả start/0/0 chính xác; elapsed≥T trả target/0/0 chính xác, không tích phân Euler để tạo reference. Zero displacement giữ theta và derivatives0. Reject NaN/Inf, delta không hữu hạn, duration0 hoặc>10000ms. MCU tick wrap xử lý bằng unsigned `now-start_ms`; engine kiểm mỗi tick1ms và fault khi clock/tick không đúng, không chạy bù reference bằng dữ liệu cũ.

Bench commit relative origin khi baseline đứng yên, trước enable; theta_start=0rad trong tọa độ bench. Target≤1rad, không homing/absolute robot position. Start timestamp là MCU tick sau baseline, không phải PC gửi ARM. Profile u được clamp ở endpoint; telemetry `trajectory_elapsed_ms` là clock thực since start, vẫn tăng trong terminal/settle/fault; baseline chưa start ghi0.

Host và MCU đều kiểm trước ARM:

```text
omega_peak = 1.875*abs(delta)/T <= configured velocity_limit
alpha_peak = 5.773502692*abs(delta)/T² <= configured accel_limit
```

Không tự đổi duration hoặc clamp trajectory để vượt kiểm tra. Limits còn lại: gain0.1..4, velocity>0..0.6, accel0.1..2, PWM>0..15%, tolerance0.001..0.01, arrival speed>0..0.05. Target phải nằm trong cả hai raw budgets độc lập, default256, maximum976000counts; không tự tăng budget. Timeout≤10000ms và phải đủ duration + ceil(1000*velocity_limit/accel_limit) cho worst permitted reference ramp-down; full session30500ms giữ.

Default+0.5rad/2s: nominal omega_peak0.46875rad/s, alpha_peak0.7216878365rad/s², khả thi ở limits0.6/2. **Feasible reference không bảo đảm physical tracking/arrival**, nhất là dưới stiction hoặc khi integral/plant dynamics gây coast.

## 4. Cascade và state machine

Giữ CPR7445/sign−1, KF Sa0.1/R5.93538762e−8, inner velocity PI Kp0.18032/Ki2.47229. Outer position gain default3.0. Không sửa `Algorithm/pid`, `Algorithm/kalman` hoặc `robot_config.h`.

Thêm IDs độc lập, không đổi IDs J1B12:

| State | ID | Hành vi |
|---|---:|---|
|TRAJECTORY_BASELINE|26|Raw quiet150ms và baseline500ms sau ready; timeout3000ms như engine cũ|
|TRAJECTORY_TRACKING|27|Analytic references1ms, held position correction10ms, limiter/PI/KF1ms|
|TRAJECTORY_TERMINAL|28|T đã hết; latch terminal, command target0, reference ramp về0 hữu hạn|
|TRAJECTORY_SETTLE|29|PI/PWM disabled, raw/KF monitoring, min1000ms/quiet150ms|
|TRAJECTORY_DONE|30|Chỉ sau final predicate; không giữ vị trí hoặc restart|

```text
ARM START QUINTIC J1 → BASELINE → TRACKING → TERMINAL → SETTLE → DONE
                       ↓           ↓          ↓           ↓
                     STOP/PB7/HB/fault → disable ngay → ABORTED/FAULT latched
```

Không tạo task mới; Control Task vẫn owner actuator duy nhất. Dùng MCU start_ms, profile lấy giá trị analytic tại1ms. Mỗi10valid ticks, feedback held:

```text
position_error = theta_d(now) - theta_hat(now)
outer_feedback_held = Kp_position * position_error_at_outer_update
omega_cmd_raw(now) = omega_d(now) + outer_feedback_held
omega_limited = saturate omega_cmd_raw to allowed velocity range
omega_ref = existing_rate_limiter(omega_limited, accel_limit*0.001)
inner_PI(omega_ref - omega_hat) → PWM cap15% → existing actuator gating
```

`omega_cmd_raw` được log trước saturation/limiter. Phiên một chiều còn khóa directional range: target dương[0,+limit], target âm[−limit,0], không tự đảo reference để sửa lead/final error. Saturation flag bao gồm direction clamp này. PI vẫn có thể tạo counter-torque theo feedback trong lúc đang enabled; không có reverse corrective segment hoặc active holding sau T. Đây là conservative one-direction tracking policy, có thể làm final error lớn hơn khi plant đã đi trước reference.

**Không minimum floor0.2, không J1B12 braking distance/latch** trên trajectory samples. Khi elapsed≥T, theta_d=target và omega_d=alpha_d=0; bỏ feedback request, ramp omega_ref→0 rồi disable ngay. Không chuyển sang point-to-point, không giữ P correction sau T. Nếu reference đã0 ở tick endpoint, TERMINAL có thể chuyển SETTLE trong cùng tick; trace stop vẫn bắt đúng cạnh này.

Zero target vẫn đi qua thời gian profile/settle, **không enable hoặc write PWM điều khiển**. Final drift zero target cũng phải fail predicate nếu ngoài tolerance. Motion timeout bao gồm TRACKING+TERMINAL, không reset khi chuyển state. Final predicate raw/KF abs error≤0.01, initialized/valid và abs omega_hat≤0.05, raw quiet150ms; sai→POSITION_FINAL16, không ổn định trong3000ms→NOT_STOPPED12.

Emergency STOP/Ctrl+C/PB7/link/heartbeat500ms/timing/encoder/estimator/counter/raw limits disable ngay, không chờ terminal ramp. NO_COUNTS150ms giữ nguyên với applied PWM khác0. Không kick, không tạo count giả hoặc trì hoãn guard đến lúc reference đủ nhanh.

## 5. Low-speed conflict và synthetic validation

Các số dưới đây là **software synthetic**, first-order plant + quantized encoder; không phải motor chạy mới. Model params dùng JGB37-520 đã nhận dạng trước, không lấy SPG30E. Unit plant PWM lý tưởng và integration fixture real MDD3A adapter không hoàn toàn cùng actuator model; không xem sự khác nhau ở sát tolerance là physical validation.

| Model K/tau | Target/T | Stiction giả lập | Terminal outcome | Count/raw position |
|---|---|---|---|---|
|6.741397/0.07293653|+0.5/2s|0|POSITION_FINAL16,3650ms|−605 / +0.51058793rad|
|6.777220148/0.075084654|+0.5/2s|0|DONE30,3650ms|−604 / +0.50974399rad|
|6.705574444/0.070788410|−0.5/2s|0|DONE30,3650ms|+604 / −0.50974399rad|
|Nominal|0/2s|0|DONE30,3650ms; enables0|0|
|Nominal|+0.5/2s|PWM deadzone0.025|NO_COUNTS6,800ms|0|
|Nominal|−0.5/2s|PWM deadzone0.025|NO_COUNTS6,800ms|0|
|Nominal|±0.5/1.6s|0|POSITION_FINAL16,3250ms|±610 / magnitude0.51480764rad|

Deadzone0.025 là **giả định test**, không phải threshold đã đo của motor thật. Baseline hoàn tất650ms; stiction fixtures không tạo count mới, guard cắt ở800ms (150ms từ last_motion/enable). Quintic startup nhỏ và continuous, PI duty chưa đủ giả định breakaway; floor/kick sẽ đổi profile hoặc safety policy nên không tự thêm để đạt PASS.

Ở terminal, reference/PI cũng có thể tạo PWM nhỏ mà không phát count đủ150ms; state fixture xác nhận NO_COUNTS vẫn fault khi đã vàoTERMINAL. Fixtures khác xác nhận ramp finite, final drift fault và NOT restart. Mô hình không stiction vẫn có coast/lead do PI/inertia và directional clamp; nominal+0.5/2s lệch+0.01058793rad, vượt tolerance. Forward/reverse fitted models chỉ sát trong tolerance, margin nhỏ, chưa chứng minh repeatability.

Integration runtime case64 với real MDD3A software adapter và plant fixture kết thúc DONE; pure ideal-PWM unit model nominal phía trên fault. Cả hai kết quả được giữ nguyên, không tuning model/gains để ép đồng thuận. Chênh lệch sát ngưỡng quantized endpoint nhấn mạnh cần hardware validation.

**Kết luận milestone:** implementation/regression của policy PASS; không tuyên bố mọi synthetic trajectory tracking PASS hoặc J1B13 hardware PASS. Bài hardware+0.5/2s được chuẩn bị như diagnostic trial, có thể báo NO_COUNTS/POSITION_FINAL. Cần thống nhất low-speed/terminal policy ở milestone tiếp theo dựa trên dữ liệu mới, không nới guard trong phiên này.

## 6. Telemetry, trace và analysis

Bench probe J1B13. New Host vẫn hỗ trợ J1B12 cho modes cũ, nhưng trajectory yêu cầu J1B13; không ARM trajectory lên firmware cũ. Production V1.0 IDs/framing/CRC/SEQ/payload limit giữ nguyên.

- Bench-only ARM0x6E→ACK: token4 +7float(target,gain,vlimit,accel,pwm,tolerance,arrival velocity)+4uint(duration,timeout,travel,position)+window1 =49B. New command chỉ compile trong bench.
- 0x92 giữ112B. Trajectory0x93 là104B, thêm omega_d,alpha_d,omega_cmd_raw,elapsed_ms,trajectory current/max cycles vào layout80B position hiện có. theta_target của trajectory là theta_d; final target nằm trong config metadata. Host ghép đúng timestamp, buffer pending≤8, CSV streaming/flush, không tích lũy samples vô hạn trong RAM.
- Các mode cũ vẫn20ms. Trajectory riêng25ms: wire(120+112)*40=9280B/s≈80.6% của11520B/s UART1152008N1. Nếu giữ20ms sẽ11600B/s>capacity trước các reply khác. Không giảm Control1ms/outer10ms để giải quyết bandwidth.
- Flags64 rate limited,128 velocity/direction limited; floor/braking flags16/32 phải false trong trajectory. PI saturation/AW/inhibited/valid giữ bit0..3.
- Diagnostics query0x6D vẫn gated terminal/off; trajectory reply0xB3 mở rộng108→116B, append MCU start_ms và duration_ms, flag8=start committed. First reason/state/time/count/ref/PI/PWM, off count, final observed count và estimator failure/lifecycle cause/counters giữ như J1B12. Final observed stamp khớp sample count; không lấy PC time để reconstruct profile.
- Estimator invalid sauFAULT vẫn false/frozen thật, cause4/lifecycle counter riêng; không sửa Sa/R hoặc ép validity. Genuine timing/sample/numeric causes1/2/3 và failure counter giữ riêng.

CSV chứa MCU timestamp, clock elapsed, theta_d/raw/hat, omega_d/raw-law command/limited ref/hat, alpha_d, errors, requested/applied PWM, raw/accumulated count, state/reason/flags, missed ticks/snapshot pairing drops và execution cycles. Raw telemetry-interval velocity vẫn tính từ count+timestamp thực, không dùng delta1ms như delta25ms.

Giữ **1000×56B static trace**, không tăng capacity. Common position record lưu raw count/time/PWM/KF/delta/status, omega_ref/I/requested/flags, held outer feedback và outer update counter. Analytic theta_d/omega_d/alpha_d/cmd tái dựng offline từ MCU start stamp+duration và held feedback; float32 C vs Python double sai khác trong tolerance golden tests. Không gọi reconstruction là measurement mới.

Trace windows:

- `startup`:1000samples từ ARM, thường650ms baseline+350ms tracking; phù hợp bắt startup stall đầu tiên.
- `approach`: bắt từ max(0,T−500ms), lấy1000samples (last500ms profile và khoảng500ms terminal/settle tùy duration). Không phải full2s capture.
- `stop`: cạnh TRACKING→TERMINAL hoặc TRACKING→SETTLE tại endpoint,1000samples.

Short/fault windows có thể ít samples hoặc0; Host lưu partial/trace unavailable rõ ràng, không giả trace toàn phiên. Transfer safe gate, pause online sau metadata acceptance, STOP/HB/Control tiếp tục. Trace dùng chung56B position wire payload58B; không thêm buffer hoặc full2s upsampling. Total timeout180s như position, no-progress2s, request3×100ms giữ; không tăng timeout do mode mới.

`j1_trajectory.py` analysis xuất `.trajectory.json`, `.trajectory.png` và khi có trace+metadata: `.trajectory.trace.analysis.csv`. Position RMSE/MAE/peak chỉ valid TRACKING; velocity RMSE **omega_d−omega_hat** và **omega_ref−omega_hat** tách riêng. Có first terminal error, final observed error sau coast/dump, observed overshoot, nominal duration, confirmed DONE time theo MCU start, saturation/rate/AW và diagnostics. No data→metric null; failed session vẫn phân tích partial và không biến thành complete=true. Trace fault rows không có đủ actual analytic reference snapshot được để trống phần reconstruction, không giả reference tiếp tục chạy sau FAULT. Encoder/KF cùng nguồn, không independent ground truth.

## 7. Regression

- Native MSVC `/W4 /WX`:18groups hiện hữu PASS, log `build/j1b13_full_native.log`.
- J1 suite: **67 runtime scenarios0..66 PASS**; giữ63case cũ, thêm zero/success/fault trace+diagnostics/feasibility reject trajectory. Core/KF/PI/J1B12/address tests vẫnPASS, log `build/j1b13_native.log`.
- Portable generator:36golden rows từ đúng Host function; positive/negative/zero/start offsets/endpoints, NaN/Inf/invalid duration, UINT32 wrap, dense monotonicity và extrema/feasibility PASS. Fixture `Firmware/Tests/Fixtures/j1_quintic_golden.csv` là mathematical test vector, **không phải dữ liệu thực nghiệm được bổ sung**.
- Trajectory tests: nominal/forward/reverse/quantized/stiction outcomes;40state-fixture combinations cho10STOP/fault cases trong4pha baseline/tracking/terminal/settle, actual per-state guard reachability; HB/link/PB7 API path/raw/numeric/timing/limits/overflow; combined-feedback saturation và acceleration limiter flags; terminal low-speed NO_COUNTS, drift và no rearm/restart. Pad PB7 thật/ISR timing không được hardware-test ở đây.
- Python **54tests PASS**, gồm4trajectory tests cho Host parity, invalid CLI never opens serial, full1000trace transfer, STOP/Ctrl+C partial/auto-close, diagnostics, analysis metrics/plots/trace reconstruction; `build/j1b13_python.log`. Fake serial/temp artifacts, không COM thật.
- Project/UART audits PASS:72bench/66production sources; isolation,1ms timer/IRQ/RTOS và DMA SRAM bounds. Host exact tree/hash unchanged38files.

Manifest bàn giao gồm hashes source/HEX/logs và xác nhận dữ liệu J1B12/Host không đổi: [build/j1b13_verification.json](../../build/j1b13_verification.json).

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_j1_project.py
python Firmware/Tools/check_uart_project.py
```

## 8. Keil AC6.24, RAM/linker/stack

Full rebuild hai targets **0errors/0warnings**, toolchain AC6.24. Logs `Firmware/MDK-ARM/J1_Bench_j1b13_rebuild.log`, `Firmware_j1b13_rebuild.log`. Không đổi installed compiler/device pack, không download/debug MCU.

| Target | Code | RO | RW | ZI | RAM RW+ZI |
|---|---:|---:|---:|---:|---:|
|J1_Bench|76056|696|16|102708|102724|
|Production|50334|654|16|44976|44992|

Bench RAM+108B so với J1B12 102616B. Flash code+RO+RW76768B. RW_IRAM1 base0x20000000,size0x188A8=100520B; RW_IRAM2 base0x2001C000,size0x89C=2204B. Không CCM, không enlarged trace. Estimator56176B tại0x20000FC8, velocity context368B tại0x20018138. Heap32768B tại0x2000FAD4 giữ nguyên; không task/stack allocation mới hoặc dynamic trajectory buffers.

TX DMA256B0x2000F9D4 thuộcSRAM1; RX DMA256B0x2001C4FC thuộcSRAM2; cả hai trong guard[0x20000000,0x20020000), tránh lặp lỗi SRAM2 J1B11. Address/map audits PASS, các test CCM/Flash/peripheral/end/overflow giữ.

Control stack4096B bench, các task khác giữ cấu hình cũ. Static callgraph max **2360B+Unknown**, từ2272B J1B12; không xem là upper bound do function pointers/ISR/FPU/unknowns. Chưa đo stack high-water, minimum free heap hoặc WCET trên hardware. Telemetry có trajectory current/max DWT cycles cùng estimator/PI/control profiling; không suy hardware execution time từ native fixtures.

HEX:

- `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`: SHA256 `662B12FFF3CE5D17498AD756DA6A6DD7AD3739A75B2ACFE4A0DE4348D3907B44`.
- `Firmware/MDK-ARM/Firmware/Firmware.hex`: SHA256 `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`, **byte-identical** trước/sau.

## 9. File tạo/sửa trong milestone

Tạo:

- `Firmware/HardwareTests/J1/j1_quintic.c/.h`.
- `Firmware/Tests/HostTools/j1_trajectory.py`, `test_j1_trajectory.py`.
- `Firmware/Tests/Unit/test_j1_quintic.c`, `test_j1_trajectory.c`; `Firmware/Tests/Fixtures/j1_quintic_golden.csv`.
- Báo cáo này, ba audit/closeout/hash JSON trong build và regression/build logs.

Sửa:

- `Firmware/HardwareTests/J1/j1_position.c`, `j1_velocity.c/.h`: independent trajectory ARM/config/engine, reuse inner PI/safety, giữ nhánh J1B12.
- `j1_estimator.c/.h`, `j1_smoke.c/.h`: append states, trace windows, terminal/dump/monitoring support.
- `j1_bench_runtime.c`: new bench ARM, trajectory telemetry25ms/diagnostic extension/probe.
- `Firmware/Communication/command.c`: bench-only0x6E49B decode/config validation; production branch giữ.
- `Firmware/Tests/HostTools/j1_smoke.py`, `j1_sysid.py`, `j1_position.py`: mode/CLI/parser/lifecycle, diagnostics116B, không GUI integration.
- `Firmware/Tests/Integration/test_j1_runtime.c`, `Firmware/Tests/Unit/test_j1_position.c`, `run_j1_tests.cmd`, `Firmware/Tools/check_j1_project.py`, `Firmware/MDK-ARM/J1_Bench.uvprojx`: tests/new generator source list.

Không sửa Host directory, production project, production Algorithms/config/protocol, README/context hoặc dữ liệu hardware gốc. Legacy J1B12 default/logic/reference floor/braking policy không đổi; native outputs J1B12 giữ như trước.

## 10. Hardware diagnostic trial đầu tiên

User tự nạp `Firmware/MDK-ARM/J1_Bench.uvprojx` target J1_Bench bằng Keil/ST-Link SWD. Motor J1 rời được gá chắc, ngắt nguồn vật lý có thể thao tác, limits đã xác nhận an toàn; CP2102 COM11/USART1DMA1152008N1. Không GUI và không STM32CubeProgrammer. Reset MCU mỗi phiên; reconnect không tự ARM.

Kiểm tra giao tiếp không kích hoạt motor:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --ping-only
```

Sau reset, exact command từ root cho trial+0.5rad/2s/Kp3, chọn startup trace để chẩn đoán low-speed:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --quintic-trajectory --target-position 0.5 --trajectory-duration-ms 2000 --position-kp 3.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-timeout-ms 10000 --trajectory-trace --trajectory-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1b13_forward_p05_t2_startup.csv
python Firmware/Tests/HostTools/j1_trajectory.py build/j1b13_forward_p05_t2_startup.csv
```

25000counts chỉ dùng nếu bàn thử/motor rời đã xác nhận phù hợp; không phải default hoặc safety rating. Gõ **`ARM START QUINTIC J1`** mới ARM. STOP+Enter/Ctrl+C vẫn hoạt động; không chạy lại mù nếu fault. Đợi trace/diagnostics và COM close hoàn tất, không cắt chương trình sau motor DONE nếu đang dump.

Ở phiên riêng sau reset, dùng `--trajectory-trace-window approach` hoặc `stop`, đổi tên CSV tương ứng. Reverse đổi `--target-position -0.5` và tên file riêng; không auto loop hoặc corrective reverse. Không thay gain, floor, guard hoặc duration để che kết quả trial chưa đạt. Analysis không tạo kết quả nhận dạng hay hardware PASS khi chưa có CSV thật.

## 11. Phần còn cần kiểm chứng

Low-speed startup/terminal dưới stiction và nguồn thực; final error/overshoot/repeatability hai chiều; tác động directional clamp; covariance/velocity estimate gần zero; actual PWM/current/temperature/shaft reference; UART throughput/trace sau pause; stack/heap/WCET1ms. Không giả định có current/thermal protection mới. Các synthetic failures đã nêu là giới hạn đã biết, cần dữ liệu và quyết định policy tiếp theo; chưa đưa J1B13 vào production.

## 12. Addendum — hardware failure do người dùng cung cấp, audit trong J1B14

Ngày audit2026-11-30. Dữ liệu thật `build/j1b13_forward_p05_t2_startup*` được tạo sau triển khai ban đầu; các phát biểu chưa hardware-test ở phần trên mô tả thời điểm bàn giao J1B13. Codex không tự chạy phép này. CSV,1000trace rows và session/analysis/trace JSON đã được đọc; dữ liệu gốc không bị sửa. Hash inputs: `build/j1b14_j1b13_audit.json`.

MCU tracking start22963ms; first nonzero applied **software** PWM22964ms. Raw encoder luôn0 trong toàn trace và telemetry. Tick23112 còn TRACKING, reference0.040275409818rad/s, PWM0.012331580743. Tick23113 (=start+150ms), NO_COUNTS6 phát sinh trongTRACKING27: fault snapshot lưu reference0.041734248400, requested/applied0.012697817758 (**1.2697818%**), PI P0.007525519468/I0.005172297824, KF theta/omega0. Sau fault, trace/telemetry cùng tick đã ghiPWM/ref0 vì actuator và PI đã được disable/reset.

Estimator vẫn initialized/valid trong tick fault (status395011); tick23114 mới invalid do lifecycle (status395010), genuine failure_count0 và lifecycle_count1, missed_ticks0. Không phải lỗi Kalman số học. Final observed count tại35195ms vẫn0, position error0.5rad, residual0. Motor/session complete=false; trace complete1000/1000, transfer verified và serial_closed=true. Không nhầm trace thành công với motor test thành công. Metric tracking chỉ có6valid online rows nên là partial startup, không full2s tracking performance.

Nguyên nhân software trực tiếp: applied PWM khác0 nhưng không có count mới đủ150ms. Giả thuyết vật lý phù hợp là reference/PWM tăng quá chậm để vượt static friction trước guard; chưa đo current/voltage/shaft độc lập nên chưa chứng minh breakaway threshold hoặc loại trừ mọi vấn đề phần cứng. Không đổi NO_COUNTS, KF/PI hoặc Quintic behavior để xử lý kết quả này. J1B14 thử S-curve trong mode riêng; jerk40 chưa được hardware validation.
