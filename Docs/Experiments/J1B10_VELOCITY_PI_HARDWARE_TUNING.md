# J1B10 — Velocity PI và chuẩn bị hardware tuning

- Tạo: 2026-11-30 11:49 +07:00 (Asia/Saigon).
- Root: `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`.
- Branch `refactor`; HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`; working tree đã dirty từ trước, chưa commit.
- Nguồn: yêu cầu J1B10 đính kèm của user, `Readme/Context/CONTEXT_CODEX_20261129_152728.md`, `Readme/Experiments/J1_KALMAN_HARDWARE_PREPARATION.md`, source hiện hành, `build/j1_step_forward.sysid.json` và `build/j1_step_reverse.sysid.json`.
- Phạm vi hoàn thành: J1 velocity bench, Host, analysis, regression, build. **Chưa chạy/tuning PI trên motor thật.** Không flash/debug motor, commit/push/merge, vòng ngoài vị trí, cascade hoặc thay production controller/config.

## 1. Baseline và audit

User xác nhận J1B9 đã đo Kalman với Sa=.03/.1/.3, chọn Sa=.1; validation ±10% và trace1000samples đầy đủ sau bản sửa Host. User cung cấp mức giảm std velocity khoảng96–97% và max estimator55.125us. Đây là trạng thái thực nghiệm user bàn giao; phiên triển khai này không tự chạy lại phần cứng hoặc kết luận accuracy tuyệt đối/WCET.

### PID

Tái sử dụng `Firmware/Algorithm/pid.c/.h`, Kd=0. Module lưu `integral` dưới dạng **đóng góp PWM đã nhân Ki*Ts**, không phải tổng raw error. `pid_update` dùng:

```text
error = reference - measurement
P = Kp*error
increment = Ki*error*Ts
I_candidate = clamp(I_previous+increment, I_min, I_max)
if P+I_candidate exceeds output bound AND increment drives further into that bound:
    I_candidate = I_previous
I = I_candidate
output = clamp(P+I, output bounds)
```

Wrapper gọi `pid_update(pi, omega_ref, omega_hat, 0, &output)`; tên argument position của PID được dùng như scalar feedback velocity. Kd=0 nên không đưa angular acceleration hoặc encoder raw derivative vào điều khiển. Không nhân Ts lần hai. Không sửa Algorithm PID để tránh regression production.

### Kalman

Giữ nguyên `Algorithm/kalman.c/.h`, CV position-only measurement, Ts=.001, Sa=.1, R=5.93538762e-8, P00=R/P11=.01, Joseph form, CPR7445 và sign-1 riêng bench. Không reset estimator khi ref thay đổi, normal decel hoặc PWM=0; omega_hat tiếp tục mô tả quán tính. Initial omega=0 chỉ sau quiet150ms như J1B9. Capture được tách khỏi update để PI áp PWM xong mới chụp trace; thuật toán Kalman không thay đổi. Synthetic default Kalman gains/RMSE vẫn giống baseline.

### Driver inhibition

MDD3A hiện hữu trả BSP_BUSY và đặt hai leg về0 trong deadtime đổi dấu ít nhất1ms. Đây không phải lỗi driver vật lý. J1B10 rollback integral khi inhibited, giữ applied0, retry tick kế; BUSY quá2tick liên tiếp thành DRIVER fault. Không bỏ deadtime, không thêm blocking. Flags và requested sau rollback được ghi để phân biệt lệnh mong muốn với applied0. Lỗi khác hoặc applied mismatch/cap violation lập tức disable/reset controller.

## 2. PI configuration và reference

Mô hình nominal K=6.741397, tau=.07293653s chỉ là nguồn thiết kế/test; không có feedforward.

```text
C(s) = Kp + Ki/s
Kp = tau/(K*lambda), Ki = 1/(K*lambda)
lambda default .12s -> Kp=.09016, Ki=1.23614 (rounded as requested)
error = omega_ref - omega_hat
u_unsaturated = P + committed I
u_requested = clamp(u_unsaturated, -pwm_limit, pwm_limit)
```

Gain dùng normalized PWM (±.15), CLI `--pwm-limit` dùng percent (15). P và I đều là normalized PWM contributions. I bounds bằng±pwm_limit; conditional integration dùng đúng module PID. STOP/fault/inhibition có gating/reset/rollback riêng nên integral không tồn tại để tự khởi động lại motor.

`j1_velocity.c/.h` portable bench adapter, không phải PI algorithm trùng lặp; không HAL/RTOS/dynamic allocation. Rate limiter mỗi real1ms:

```text
ref_next = current + clamp(target-current, -accel_limit*Ts, +accel_limit*Ts)
```

Default target+.6rad/s, accel/decel2rad/s², hold2000ms. Gain/reference chỉ nhận một lần khi IDLE, trước ARM/START; không live tuning. Host/controller cùng validate:

| Tham số | Giới hạn bench |
|---|---|
| target | nonzero, abs<=.8rad/s |
| Kp | 0..0.2 |
| Ki | 0..3; không đồng thời Kp=Ki=0 |
| accel/decel | .1..2rad/s² |
| PWM cap | >0 đến15% |
| hold | 1..10000ms |
| travel/position | độc lập 1..976000counts; default256 |
| window | none/startup/steady/stop |
| Kalman | cố định Sa=.1/R default; không nhận tuning khác cho velocity |

Kiểm tra thêm planned budget `2*abs(target)/accel*1000 + hold_ms + 6500 < 30500`. Đây là giới hạn triển khai, không phải chứng minh ổn định. Các gain nhanh hơn chưa được xác nhận hardware.

## 3. State machine và thứ tự tick

States mới (numeric để đọc raw log):

| State | ID | Hành vi |
|---|---:|---|
| VEL_BASELINE | 15 | PWM0; đợi KF initialized và raw quiet150ms, sau đó baseline500ms liên tục |
| VEL_RAMP | 16 | enableJ1; ramp ref đến signed target |
| VEL_HOLD | 17 | giữ target đúng hold_ms tính từ lúc ref đạt target |
| VEL_DECEL | 18 | normal planned stop: ramp ref về0 |
| VEL_SETTLE | 19 | ref0, PWM disable0, reset PI; theo dõi coast ít nhất1000ms và quiet150ms |
| VEL_DONE | 20 | giữ PWM0/controller inhibited, tiếp tục raw/KF monitoring và phục vụ trace dump |

Default synthetic timeline khoảng: readyKF150ms, baseline hoàn tất650ms, ramp300ms, hold2000ms, decel300ms, coast-confirm1000ms; DONE khoảng4250ms. Tick float rounding có thể lệch1ms tại transition; giới hạn accel được test với tolerance float32.

STOP/PB7/link fault không dùng planned decel. STOP lập tức disable và ABORTED; fault lập tức disable/FAULT, reset ref/I. Mất estimator validity hoặc timing bất thường không tiếp tục bằng raw derivative/estimate cũ. Once-per-boot latch giữ nguyên; reconnect hoặc replay không tự chạy lại. Reset MCU để phiên mới.

Tick velocity:

1. runtime xử lý STOP/HB/PB7 như cũ;
2. kiểm tra link, heartbeat500ms, notificationn=1, timestamp đúng1ms, sessiontimeout30500ms;
3. một hardware encoder sample qua cache cùng tick; shared `j1_smoke_sample` kiểm wrap/delta32, signed count/path overflow;
4. raw travel/position checks;
5. Kalman update và validity;
6. reference ramp/state;
7. PI và conditional anti-windup;
8. actuator gating/MDD3A write, inhibition rollback;
9. raw no-new-count stall check150ms và trace snapshot.

Encoder vẫn là dữ liệu safety gốc. Default baseline là500ms **sau estimator ready**, không phải tính500ms ngay từ ARM. Quiet bị phá thì baseline timer khởi động lại; quá3000ms vẫn chưa có baseline thì NOT_STOPPED. Sau normal PWM-off, quá3000ms chưa ổn định thì NOT_STOPPED.

Nếu initial ramp/PWM thấp không thắng deadzone, raw stall guard150ms có thể dừng phép thử. **Không bypass guard, không minimum kick, deadzone compensation, feedforward hoặc gravity compensation.** Trường hợp này phải đọc log và kiểm tra bench trước khi yêu cầu thay đổi chính sách.

Không tự đảo target giữa các phép thử. PI có thể yêu cầu PWM ngược dấu trong giảm tốc để braking, vẫn qua deadtime/cap hiện hữu; khác với tự phát target đảo chiều. Sau ref đạt0, PI không tiếp tục zero-speed holding vô hạn.

PB7 là chân output được đọc lại như baseline, chưa chứng minh interlock điện độc lập. Không có tích hợp đo dòng/nhiệt độ mới; driver status là software. Không suy đoán cảm biến hoặc overcurrent/thermal protection phần cứng đã verified.

## 4. Telemetry, trace và transfer

Probe version **J1B10** (magic5byte, B0payload31byte, token4byte). Host mới yêu cầu đúng version. Production protocol unchanged.

Velocity online gồm hai frame mỗi20ms, cùng timestamp:

- 0x92:112byte, giữ raw count/delta/accumulated/path/PWM/state/reason và Kalman fields.
- 0x93:48byte, target/ref/error/P/I/u_unsaturated/flags/PIcycles/maxPIcycles/controlstagecycles/maxcontrolstagecycles.

Comm owner gửi0x93 như bench event trong `#if J1_BENCH_ENABLED`. Host ghép **đúng timestamp**, kể cả frame fragmented/out-of-order; pending map bounded8. Frame thiếu được bỏ và đếm `host_pair_drops`, không nội suy. Tính raw20ms velocity từ accumulated count và chênh timestamp thật; không dùng delta1ms làm delta20ms.

Flags:

- bit0: `abs(P+I)>pwm_limit`, tức final sum bị clamp (strict clipping).
- bit1: anti-windup activity (conditional rejection/integral clamp/reset/inhibition).
- bit2: actuator inhibited (baseline/settle/done/STOP hoặc deadtime).
- bit3: PI computation valid trong tick đang điều khiển.

Candidate có thể bị anti-windup giữ lại trước khi final output bị clamp, nên AW=true/SAT=false là hợp lệ. Khi BUSY, requested/unsaturated/I được báo sau rollback; applied=0, PI_VALID+INHIBITED cho biết desired command không được áp trong tick đó.

### RAM trace

Dùng chung một buffer, không cấp đồng thời hai buffer32KB+48KB. Capacity1000, record **48byte**: legacy core32byte (int64 count, timestamp, applied, theta_hat, omega_hat, delta, status) + ref/I/requested/flags16byte. On-wire B1velocity50byte gồm index2byte và serialized fields, không memcpy native struct. Legacy Kalman mode vẫn serialize34byte/B1 như trước; Host chọn format theo mode.

P và unsaturated trace được tái lập trên Host từ fixed Kp, ref, omega_hat, stored committed I. Khi PI_VALID=false, P=0 do controller inhibited. Gain không được thay giữa phiên nên tái lập có cơ sở rõ ràng. Timing fields được ghi online; không tăng record để nhét toàn bộ fields vào RAM.

Cửa sổ:

- startup:1000sample từ ARM (bao gồm khoảng650ms baseline và350ms startup ở default).
- steady: từ VEL_HOLD+1000ms, tối đa1000sample; dùng hold>=2000ms để thu đủ cửa sổ này.
- stop: từ vào VEL_DECEL, tối đa1000sample; default gồm300ms planned decel và khoảng700ms coast. Online vẫn thu đến DONE.

Capacity bound/truncated flag và không overwrite giữ nguyên. `truncated=1` là chạm giới hạn cửa sổ, không phải stream toàn phiên. Muốn ba cửa sổ cần ba lần reset/chạy/giám sát riêng.

Dump chỉ sau PWM0>=1000ms và raw quiet>=150ms qua MCU gate; controller đã disabled. Host giữ nguyên metadata/count/index/CRC verification, progress25/50/75/100%, timeouttotal60s/no-progress2s, finite retries, Ctrl+C/STOP cancellation, partial CSV/JSON và auto close. Không có/chờ END frame. Motor complete, trace complete, serial closed vẫn phân biệt trong session metadata. Nếu motor fault trước DONE thì không tự dump; giữ telemetry và incomplete metadata/header trace, không bypass dump safety để lấy đủ1000mẫu.

Bandwidth velocity online:(120+56)*50=8800B/s,76.4% TX1152008N1. Trace reply58B và request tuần tự sau dừng; theoretical TX headroom2720B/s cho khoảng21.3s/1000reply, chưa tính overhead/latency. Đây là budget, không phải đo transfer hardware J1B10. Heartbeat vẫn đi RX và được xử lý suốt transfer.

## 5. Analysis

Tool: `Firmware/Tests/HostTools/j1_velocity.py`.

Input telemetry CSV, `.velocity.session.json`, tự tìm `.trace.csv/.trace.json` cùng stem hoặc `--trace` chỉ định. Output:

- `.velocity.analysis.csv`: elapsed time, state, target/ref/hat, error đối với ref/final target, moving mask, PWM/flags;
- `.velocity.json`: metrics/quality/controller config;
- `.velocity.png`:9panels target/ref/velocity, errors, P/I, PWM, saturation/AW/inhibition, startup/stop zoom, timing, position.

Moving mask chỉ VEL_RAMP/HOLD/DECEL. Baseline, coast, DONE và thời gian trace dump không được đưa vào denominator RMSE/MAE/saturation/PWM mean/std để làm đẹp số liệu.

Metrics phân biệt:

- `tracking_ramped_reference`: ref-omega_hat trong moving;
- `tracking_final_target_hold_only`: target-omega_hat chỉ trong HOLD;
- steady error target-mean(omega_hat), rad/s, signed percent và absolute percent; last500msHOLD, không xuất steady metric khi HOLD quan sát<500ms;
- ripple std/peak-to-peak, overshoot quy về dấu target;
- settling tính từ khi ref đạt target/HOLD, yêu cầu đủ300msHOLD còn lại và tất cả estimate tiếp theo trong band max(.02,.05*abs(target)); **không phải ideal-step rise/settling time**;
- PWM moving stats, maxabsPWM, strict-clipping ratio, anti-windup/inhibition ratios;
- planned-decel→DONE, PWM-off→DONE và velocity estimate lúc PWM-off;
- estimator invalid/missed ticks, snapshot gaps/pair drops, max cycles.

Trace được kiểm row/index/count/dt1ms; raw1ms không hợp lệ tại timing/fault sample được mask. Reference error/P/unsaturated tái lập theo field/flags đã nêu. Data-quality flag không phải chứng minh ổn định hoặc accuracy. Kalman feedback/cùng encoder không phải independent ground truth; `hardware_accuracy_validated=false`.

## 6. Regression

### Native /W4 /WX

18groups hiện hữu PASS: `build/j1b10_native_regression.log`.

J1 core +52runtime scenarios0..51 + estimator + velocity tests PASS: `build/j1b10_j1_regression.log`.

PI tests: zero/positive/negative error, integral Ki*Ts một lần, saturation±, conditional AW/thoát saturation, actuator inhibition rollback/reset, gain limits, reference ramp, raw safety, STOP/fault/no rearm, numerical invalid, timestamp wrap/missed tick, unknown state, hard timeout, encoder polarity.

Runtime với actual command/parser/cache/MDD3A + peripheral mocks: config+normal forward/reverse, trace startup/steady/stop index0/999 và timestamps999ms, STOP/rearm rejection, HB/PB7/timing/raw/stall/travel/position/NOT_STOPPED, reject live tuning/dump khi chuyển động, raw hardware read tối đa một lần/tick. Không activate J2/J3/servo.

### Synthetic plant (không phải kết quả motor PI thật)

Plantfirst-order, encoder quantizedCPR7445, sign-1, Ts1ms. Nominal source user; direction models đọc từ SysID JSON có sẵn, không fitting lại:

| Plant | K | tau(s) | Target | Steady truth mean | Steady truth error RMSE |
|---|---:|---:|---:|---:|---:|
| Nominal | 6.741397 | .072936530 | +.6 | .60000415 | .00023142rad/s |
| Forward identified | 6.777220148 | .075084654 | +.6 | .60000257 | .00022729rad/s |
| Reverse identified | 6.705574444 | .070788410 | -.6 | -.59999607 | .00023759rad/s |

n=1000steady ticks, DONE4250ms ở cả ba test. Plant lý tưởng không đại diện đầy đủ friction/deadzone/tải/nhiễu hardware. Không dùng các số này để tuyên bố PI đã tuned hoặc absolute speed accuracy.

Kalman regression default gain Ltheta=.24912678/Lomega=35.56795120; existing synthetic200000ticks RMSEKalman.01313366 vs raw1ms.22090159rad/s, giữ nguyên baseline.

### Python

44tests PASS: `build/j1b10_python_regression.log` (38tests cũ+6velocity). Có full1000samples/SEQwrap50B transfer và auto close, partial khi Ctrl+C/timeout, optional no-trace, reject invalid config trước mở COM, exact timestamp pairing/bounded pending, analysis không dùng idle/dump duration làm giảm RMSE/saturation ratio. Fixtures fake/synthetic trong thư mục tạm; không mở COM11.

Project/UART audits và git diff --check PASS.

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_uart_project.py
python Firmware/Tools/check_j1_project.py
```

## 7. Keil, Flash/RAM, stack và timing

Full rebuild AC6.24: **0errors/0warnings**, cả hai targets. Logs:

- `Firmware/MDK-ARM/J1_Bench_j1b10_rebuild.log`
- `Firmware/MDK-ARM/Firmware_j1b10_rebuild.log`

| Target | Code | RO | RW | ZI | Flash Code+RO+RW | RAM RW+ZI |
|---|---:|---:|---:|---:|---:|---:|
| J1_Bench |64820|664|16|93976|65500|93992|
| Production |50334|654|16|44976|51004|44992|

Bench load region0xFFE0=65504B gồm alignment. RW_IRAM1 size0x16F28=93992B trong112KiB, còn20696B region; RW_IRAM2 không dùng. Estimator object0x20000EC8/48136B, sample array0x20000F50..trước0x2000CAD0 gồm48000B. Velocity object0x20016864/128B. RXDMA0x2000DBFC/256, ring0x2000DCFC/512, nằm SRAM thường. Không CCM hoặc dynamic trace allocation.

Heap32768B (0x2000E1A8) và MSP1024B (0x20016B28) đã tính trong ZI. Task stacks cấp từ heap, không cộng lại vào RAM static. Linker callgraph:1984B+unknown qua Control→velocity→estimator→Kalman/math. Đã tăng **riêng ControlTask của bench lên4096B** trong conditionalJ1_BENCH_ENABLED của main.c; production vẫn2048B. Heap reservation/priorities/timer/scheduler/architecture không đổi. Control stack tăng tiêu thụ heap runtime2048B; chưa đo actual heap free/high-water/ISR/FPU overhead trên hardware.

DWT:

- estimator cycles trong velocity mode bao quanh filter update, **không gồm deferred trace copy**; không so trực tiếp với số55.125us J1B9 nếu định nghĩa vùng đo khác;
- PI cycles bao quanh PI adapter/update; inhibited/no-compute tick báo0;
- control-stage cycles từ loop begin đến sau velocity/sample/trace, không gồm report enqueue/snapshot publish sau đó; gồm preemption nếu có;
- current/max online. Native mock DWT=0 không tạo timing evidence. Whole-control guard hiện hữu giữ nguyên. Chưa tuyên bố WCET, jitter hoặc real-time validation phần cứng.

HEX:

- `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`, SHA256 `9EA6CD310C5CDE5D8E995282DE53F718984DE835E8867F936401064DF0AD7549`.
- `Firmware/MDK-ARM/Firmware/Firmware.hex`, SHA256 **trước/sau đều** `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`.

Production HEX byte-identical; no Algorithm PID/Kalman edits, no robot_config.h changes. Main stack setting và extra Comm event được conditionally compiled riêng bench. J1_Bench70sources/production66sources.

## 8. Hardware test đầu tiên — user tự nạp và chạy

Chỉ J1 motor rời, gá chắc, trục tự do, có giám sát và nguồn cutoff. User tự nạp `Firmware/MDK-ARM/J1_Bench.uvprojx` qua Keil/ST-LinkSWD. CP2102 COM11, USART1DMA1152008N1. Dùng Host hiện tại J1B10; không dùng Host/HEXJ1B9 lẫn nhau.

Reset MCU trước mỗi phiên để token/SEQ0/once-per-boot latch hợp lệ. Lệnh đầu tiên giữ nguyên default gain đã yêu cầu:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --velocity-control --target-omega 0.6 --kp 0.09016 --ki 1.23614 --hold-ms 2000 --accel-limit 2.0 --pwm-limit 15 --velocity-trace --velocity-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1b10_v06_default_startup.csv
```

Giới hạn25000 trong ví dụ phải phù hợp phạm vi bàn thử đã xác nhận; tool vẫn default256 khi không chỉ định. Không tăng/bỏ giới hạn chỉ để hoàn tất phép thử.

Gõ **`ARM START VELOCITY J1`** sau khi đọc configuration. MCU tự thực hiện baseline→ramp→hold→planned ramp-down→off/settle→DONE. STOP+Enter/Ctrl+C là emergency stop, không chờ ramp. Không auto repeat hoặc đổi target chiều khác.

Sau DONE, đợi traceprogress25/50/75/100% và verified, FILEsaved, SESSIONCompleted/Serialportclosed. Không cần Ctrl+C để kết thúc bình thường. Nếu fault hoặc transfer fail, sessioncomplete=false và giữ error/partial data, không tự re-arm.

Artifacts cùng stem:

- `.csv`: paired20ms raw/KF/PI/timing log;
- `.velocity.session.json`: serialized float32 controller configuration, motor/trace/serial completion, errors;
- `.trace.csv/.trace.json`: actual1ms window, count/index/format/transfer diagnostics;
- `.velocity.analysis.csv/.velocity.json/.velocity.png`: phân tích offline.

Phân tích:

```powershell
python Firmware/Tests/HostTools/j1_velocity.py build/j1b10_v06_default_startup.csv
```

Dependency nếu thiếu:

```powershell
python -m pip install pyserial numpy scipy matplotlib
```

## 9. Hardware tuning tiếp theo

Đọc kết quả default trước. Kiểm tra raw polarity, applied/requested, estimator validity, missed ticks, clipping/AW/inhibition, travel/position và session completion; không chỉ nhìn error plot. Khi stall ở ramp/PWM thấp, báo đúng NO_COUNTS và phân tích deadzone, không thêm kick/feedforward hoặc tăng timer để che lỗi.

Sau khi user xác nhận default chạy phù hợp, reset/chạy riêng các cửa sổ steady và stop (giữ gain/ref default):

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --velocity-control --target-omega 0.6 --kp 0.09016 --ki 1.23614 --hold-ms 2000 --accel-limit 2.0 --pwm-limit 15 --velocity-trace --velocity-trace-window steady --travel-limit 25000 --position-limit 25000 --csv build/j1b10_v06_default_steady.csv
# Reset MCU trước phép tiếp theo
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --velocity-control --target-omega 0.6 --kp 0.09016 --ki 1.23614 --hold-ms 2000 --accel-limit 2.0 --pwm-limit 15 --velocity-trace --velocity-trace-window stop --travel-limit 25000 --position-limit 25000 --csv build/j1b10_v06_default_stop.csv
python Firmware/Tests/HostTools/j1_velocity.py build/j1b10_v06_default_steady.csv
python Firmware/Tests/HostTools/j1_velocity.py build/j1b10_v06_default_stop.csv
```

Sau đó reverse riêng, reset trước khi chạy; không dùng loop tự đổi chiều:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --velocity-control --target-omega -0.6 --kp 0.09016 --ki 1.23614 --hold-ms 2000 --accel-limit 2.0 --pwm-limit 15 --velocity-trace --velocity-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1b10_reverse_v06_default.csv
python Firmware/Tests/HostTools/j1_velocity.py build/j1b10_reverse_v06_default.csv
```

Gain candidates user cung cấp, chỉ đổi trước ARM, mỗi phiên riêng. Đây là thiết kế nominal, **không phải cấu hình hardware đã xác nhận**:

| Lambda(s) | Kp | Ki |
|---|---:|---:|
| .15 | .07213 | .98891 |
| .12 default | .09016 | 1.23614 |
| .10 | .10819 | 1.48337 |
| .08 | .13524 | 1.85421 |
| .06 | .18032 | 2.47229 |

Ưu tiên hoàn tất default và hai chiều trước khi cân nhắc nhanh hơn. Giữ PWM cap15%, accel2, target magnitude<=.8 và raw guards; không live tuning, không tự chọn gain từ synthetic results. Tool hiện chỉ ramp-to-target; chưa thêm optional same-direction ideal-step0.4→0.6 trong giai đoạn đầu này.

## 10. File tạo/sửa và giới hạn còn lại

Mới:

- `Firmware/HardwareTests/J1/j1_velocity.c/.h`.
- `Firmware/Tests/Unit/test_j1_velocity.c`.
- `Firmware/Tests/HostTools/j1_velocity.py`, `test_j1_velocity.py`.
- `Readme/Experiments/J1B10_VELOCITY_PI_HARDWARE_TUNING.md`.

Sửa:

- `HardwareTests/J1/j1_smoke.c/.h`: share encoder sample/prepare, thêm states/reasonPI, preserveDONE khi cleanupSTOP.
- `HardwareTests/J1/j1_estimator.c/.h`: deferred capture, chung48Bbuffer, thêmPItrace fields, keep old34Bwire mode.
- `HardwareTests/J1/j1_bench_runtime.c`: velocity owner integration, command0x6B, probeJ1B10, timestamp-paired telemetry, trace serialization/profiling.
- `Communication/command.c/.h`: validate config bench-only.
- `Tasks/communication_task.c`: bench-only event0x93.
- `Core/Src/main.c`: bench-only Control stack4096B.
- `MDK-ARM/J1_Bench.uvprojx`, `Tools/check_j1_project.py`: new source/isolation/stack audit.
- `Tests/Unit/run_j1_tests.cmd`, `test_j1_estimator.c`, `Tests/Integration/test_j1_runtime.c`.
- `Tests/HostTools/j1_smoke.py`, `j1_sysid.py`, `j1_kalman.py`: CLI/pairing/velocity session/schema, tái sử dụng transfer/cleanup đã sửa.
- Existing Host test fixtures `test_j1_host.py`, `test_j1_trace_transfer.py`: versionJ1B10; regression tiếp tục kiểm legacy modes/transfer.

Các đường dẫn ở phần Sửa tương đối từ Firmware/. Build cập nhật artifact/logs trong MDK-ARM và build; không thay source Algorithm, production project settings, robot_config.h hoặc production wire format.

Chưa có PI hardware CSV mới trong phiên này; chưa biết default có thắng deadzone trước stall150ms không, overshoot/ripple/settling/PWM thực, timing/headroom/IRQ/stack high-water, driver protection vật lý hoặc độ chính xác tốc độ độc lập. Không áp gain J1motor rời cho robot có tải/J2/J3. Vòng vị trí/Cascade chưa triển khai.
