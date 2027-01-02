# J1B14 — Jerk-Limited S-Curve Trajectory Tracking

Ngày 2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`; branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Đọc hướng dẫn AGENTS người dùng cung cấp, context Codex mới nhất `CONTEXT_CODEX_20261129_152728.md`, git status/diff, source hiện hành và báo cáo J1B12/J1B13. Working tree có các thay đổi kế thừa, không reset/ghi đè. Không tìm thấy AGENTS.md/Skill.md riêng trong repository.

Đã triển khai S-curve7pha độc lập, regression và rebuild hai targets. **Chưa flash/chạy J1B14 hoặc tuyên bố hardware PASS.** Các ca synthetic nonzero hiện vẫn báo POSITION_FINAL; giữ kết quả đó thay vì sửa gains/safety để làm đẹp báo cáo.

Không có mode Trapezoidal bench hiện hữu trong source đã tìm kiếm; không triển khai Trapezoidal và không xóa code. Không sửa Host GUI/source tham khảo, production controller/protocol hoặc robot_config.h. Không commit/push/merge. J1B12 và Quintic J1B13 giữ nguyên logic/default/reference policy; addendum J1B13 chỉ cập nhật bằng chứng hardware do người dùng cung cấp.

## 1. Audit hardware J1B13 thực tế

Đọc toàn bộ `build/j1b13_forward_p05_t2_startup.csv`, `.trace.csv`, `.trace.json`, `.trajectory.session.json`, `.trajectory.json`, `.trajectory.trace.analysis.csv`. Hash inputs tại [build/j1b14_j1b13_audit.json](../../build/j1b14_j1b13_audit.json). Không sửa các dữ liệu này. Báo cáo J1B13 đã thêm mục12 với kết quả audit; ghi rõ phép chạy do người dùng thực hiện sau thời điểm bàn giao J1B13.

| MCU timestamp | Bằng chứng |
|---|---|
|22313ms|Trace startup bắt đầu,1000samples đến23312ms|
|22963ms|Tracking start được MCU latch sau baseline|
|22964ms|First nonzero applied **software** PWM trong trace|
|23088ms|Snapshot cuối trước fault: count0, omega_hat0, omega_ref0.0287046041, PWM0.0081821289|
|23112ms|Trace cònTRACKING27, count0, ref0.0402754098, PWM0.0123315807|
|**23113ms**|**NO_COUNTS6**, đúngstart+150ms; snapshot first fault state27, count0, ref0.0417342484, applied0.0126978178=**1.2697818%**|
|23114ms|Estimator mới invalid do lifecycle, status395010; genuine failure0, lifecycle1|
|35195ms|Final observed count vẫn0, residual0; error0.5rad|

PI ngay trước disable: P0.007525519468, I0.005172297824; theta_hat/omega_hat0. Tick fault có estimator status395011 (vẫn initialized/valid) vì estimator update trước stall check. Trace/telemetry tại fault đã ghi PWM/ref0 do reset/disable sau check; diagnostics giữ PWM/ref trước reset. Đây không phải mâu thuẫn hoặc numerical Kalman failure.

Missed ticks0, snapshot drops/gaps0, driver status0, no saturation. Motor/session complete=false, trace complete1000/1000 verified, serial_closed=true. Chỉ6valid online TRACKING samples: metrics là **partial startup**, không phải đánh giá full2s profile. Không nhầm transfer thành công với motor thành công.

Nguyên nhân software trực tiếp: không có count mới đủ150ms khi applied PWM khác0. Giả thuyết ma sát tĩnh/deadzone phù hợp vì PWM/reference còn thấp, nhưng chưa có đo dòng/điện áp/shaft độc lập để xác nhận ngưỡng breakaway hoặc loại trừ mọi vấn đề phần cứng. Không tăng NO_COUNTS hoặc chỉnh KF/PI. S-curve là phép thử mới với nominal startup nhanh hơn, không phải bảo đảm thắng friction.

## 2. Generator analytic và phase planning

`Firmware/HardwareTests/J1/j1_scurve.c/.h` portable, standard C, không HAL/FreeRTOS. Inputs rad, rad/s, rad/s², rad/s³; D=abs(target−start), V>0,A>0,J>0. Generator giới hạn technical J≤1000 và total≤10s; đây không phải safety rating hoặc hardware-validated range. Bench còn yêu cầu cruise≤configured velocity≤0.6, profile A≤reference accel≤2, abs target≤1rad và raw budgets hiện hữu.

Jerk magnitude sequence `[+J,0,−J,0,−J,0,+J]`. Dùng direction=sign(target−start) cho position displacement, velocity, acceleration và jerk. Boundary states tính trước bằng analytic propagation; đánh giá mỗi sample từ initial state của phase:

```text
a(tau) = a0 + j*tau
v(tau) = v0 + a0*tau + 0.5*j*tau²
q(tau) = q0 + v0*tau + 0.5*a0*tau² + j*tau³/6
```

Không tích phân Euler liên tiếp ở1ms. Planning dùng double và kiểm tra consistency; phase durations/boundaries lưu float để giữ RAM, evaluation float tại Control1ms. Q/V/A liên tục trong sai số float đã kiểm thử; jerk đổi bậc tại phase boundaries là chủ ý. Endpoint trả target/velocity0/acceleration0/jerk0 chính xác; phase8 là finished, phase0 là chưa start. Trạng thái plan có configured flag; invalid/nonfinite inputs bị reject trước ARM, không chạy profile cũ thay thế.

### Đạt cruise

Nếu V≥A²/J:

```text
tj=A/J
th=V/A−tj
ta=2*tj+th
tc=D/V−ta
```

Nếu V<A²/J: acceleration tam giác, `tj=sqrt(V/J), th=0`, vẫn tính `ta=2tj`, `tc=D/V−ta`. Khi tc≥0, durations là `[tj,th,tj,tc,tj,th,tj]`.

### Không đủ displacement để đạt V

Khi D<V*ta, giải lại peak thay vì clamp tc âm và làm sai displacement:

- Nếu `D<2*A³/J²`: không đạt A, `tj=cbrt(D/(2J)), th=tc=0, Vpeak=J*tj², Apeak=J*tj`.
- Nếu đạt A: `tj=A/J`, giải `Vpeak²/A+tj*Vpeak−D=0` bằng dạng ổn định `Vpeak=2*A*D/(sqrt(A²*tj²+4*A*D)+A*tj)`; `th=Vpeak/A−tj`, tc0.
- D0: all durations/peak0, endpoint ngay sau baseline, **không enable motor**.

Zero-duration phases được skip; không duration âm. Chỉ normalize negative hold cỡ roundoff<1e−12s, sau đó kiểm độc lập displacement, final velocity/acceleration và peak≤requested V. Endpoint consistency tolerance max(1e−8rad,2e−6*D), nhỏ hơn độ phân giải encoder trong phạm vi bench. Unsupported/nonfinite/total>10s hoặc timeout budget không đủ→reject rõ ràng, không thay D/V/A/J để chạy.

MCU execution end tick dùng ceil(total_float*1000) với allowance roundoff1e−5ms, min1tick cho nonzero displacement; zero duration0. Fractional final phase có thể kết thúc giữa hai Control ticks, endpoint được lấy ở tick cuối tương ứng. `now−start_ms` unsigned xử lý wrap; timing guard của engine vẫn yêu cầu1ms, không catch-up/replay bằng sample cũ.

## 3. Golden trial và numeric validation

Target+0.5,V0.4,A2,J40:

| Phase | Jerk(rad/s³) | Duration(ms) |
|---|---:|---:|
|1|+40|50|
|2|0|150|
|3|−40|50|
|4|0|1000|
|5|−40|50|
|6|0|150|
|7|+40|50|

Total1500ms, omega_d(150ms)=0.25rad/s, endpoint0.5rad. Reverse áp dấu ngược. J40 là thông số thử nghiệm ban đầu, chưa hardware validation.

Regression dùng46golden rows C/Python tại phase interiors/endpoints, thêm dense1ms và continuity checks ở tất cả boundaries. Jerk không liên tục tại boundary nên so sánh jerk trong interiors, còn endpoint được so với actual C planned endpoint trong tolerance float≈1us; không diễn giải sai khác rounding của timestamp Python/float C thành discontinuity Q/V/A. API evaluate_at cho phép kiểm trước/sau boundary với fractional times; MCU vẫn1ms.

Các reduced cases được hỗ trợ và kiểm: D0.05 không cruise nhưng đạt A, D0.001 không đạt A/V, D0.02/V0.05 với acceleration tam giác và cruise. Zero,negative,invalid/NaN/Inf, dense monotonicity, nominal velocity/accel/jerk bounds, timestamp wrap đều có tests. Golden fixture là mathematical test vector, không phải dữ liệu hardware bù vào phần còn thiếu.

## 4. Cascade và safety giữ nguyên

CPR7445/sign−1, KF Sa0.1/R5.93538762e−8, inner velocity PI0.18032/2.47229, position Kp3.0. Analytic reference/KF/rate limiter/PI1ms; outer correction10ms:

```text
outer_feedback_held = Kp * (theta_d−theta_hat) at outer tick
omega_cmd_raw = omega_d + outer_feedback_held
omega_limited = existing velocity/direction saturation
omega_ref = existing acceleration limiter, max2rad/s²
PI(omega_ref−omega_hat) → PWM≤15% → actuator gate
```

Không acceleration feedforward vào PWM, không friction compensation/kick/floor0.2, không áp J1B12 braking latch. Directional clamp và terminal policy giữ như J1B13: không reverse corrective segment. **Jerk bound chỉ đúng với nominal profile**; outer feedback held10ms có thể làm omega_cmd nhảy, acceleration limiter không phải jerk limiter, inner plant/encoder estimate càng không có guaranteed jerk bound. Không thêm jerk limiter vào feedback path.

Dùng các trajectory states26BASELINE→27TRACKING→28TERMINAL→29SETTLE→30DONE. BASELINE quiet150ms+baseline500ms; MCU latch profile start khi baseline commit. At endpoint terminal latch, bỏ feedback correction, ramp ref→0 rồi disable PI/PWM. SETTLE min1000ms/quiet150ms; raw/KF final error≤0.01rad và abs omega_hat≤0.05 mớiDONE; sai→POSITION_FINAL16, không ổn định→NOT_STOPPED12. Không tự restart/terminal correction.

Emergency STOP/Ctrl+C/PB7/link/heartbeat500ms/encoder/estimator/timing/raw limits/overflow override ngay, không chờ phase xong. NO_COUNTS150ms với applied khác0 giữ nguyên trong startup/terminal. Motion timeout≤10000ms bao gồm profile+terminal ramp; trước ARM phải đủ planned duration+ceil(1000*velocity_limit/reference_accel). Full session30500ms giữ. Control Task duy nhất ghi actuator, không RTOS task mới.

Communication decoder chỉ kiểm wire length/finiteness/scalar limits. Host kiểm full plan trước mở COM; Control kiểm lại full phase feasibility/time budget **trước** prepare/enable. Profile unsupported nhưng scalar-valid sẽ NACK_STATE khi ARM, không motor motion. Không chạy sqrt/cbrt planner trong decoder callback: stack audit đã phát hiện cách này quá gần2KiB Comm stack. Không tăng stack/heap hoặc thay production để né lỗi; full Control planning chỉ1lần, không lặp lại2plan khi ARM.

## 5. Diagnostics, bandwidth và bounded trace

Probe J1B14; Host vẫn hỗ trợ J1B12/J1B13 cho modes cũ. S-curve yêu cầu J1B14. Bench-only ARM0x6F payload57B: token+7common floats+timeout/travel/position+window+cruise/profileA/profileJ. Không dùng GUI upload commands hoặc đổi production V1.0.

Trajectory online25ms như J1B13. Base0x92 giữ112B; S-curve0x93 mở rộng104→116B với nominal jerk, phase ID, profile type2. Wire(120+124)*40=9760B/s≈84.7% của11520B/s1152008N1. Chưa chứng minh scheduling/UART worst case trên hardware; không chạy telemetry20ms vì vượt capacity. Các mode cũ giữ lengths và periods.

CSV streaming gồm timestamp/elapsed/type/phase, theta_d/raw/hat, omega_d/cmd/ref/hat, alpha_d/jerk_d, tracking errors, raw/accumulated count, requested/applied software PWM, state/reason, saturation/rate/AW, missed ticks, paired snapshot drops và execution cycles. Bounded pending pairs≤8, live rows chỉlatest; không data accumulation vô hạn.

0x6D→B3/116B giữ first fault/off/final observed và estimator lifecycle diagnostics. S-curve query0x70→B4/64B chỉ terminal/off, bổ sung actual MCU phase durations,total,J,Apeak,Vpeak,firstPWM/firstcount flags/timestamps/count. First nonzero PWM được latch tại tick applied software khác0, first encoder delta tại tick sample; timestamp0 hợp lệ nếu flag=true. Startup delay dùng signed wrap-safe difference firstcount−firstPWM; no count→null, không giả0delay.

Host đối chiếu sum phase durations/total và B3 duration; mismatch hoặc missing diagnostics→session complete=false, giữ CSV/trace đã nhận, không auto retry motor. MCU duration là authoritative trong session, host planned duration giữ riêng khi ghi metadata. Software PWM timestamp không chứng minh chân PWM/điện áp/dòng thực đã khác0; count sau external disturbance/coast không tự được diễn giải là motor breakaway.

Giữ1000×56B trace, không thêm buffer/full1.5s capture. Dùng startup/approach/stop windows như J1B13. S-curve phase ID nằm ởflags bits8..11, profile type2 ởbits12..15, nên trace1ms có phase thật từ MCU không tăng record. Phase/jerk là last generated nominal reference khi fault/disabled, không phải motor jerk. Online có jerk trực tiếp; trace nominal jerk tái dựng từ phase/sign/J, Q/V/A từ analytic plan+MCU stamp, không fake reference tiếp tục chạy sauFAULT.

Capture windows: startup1000samples từARM (thường650baseline+350tracking); approach last500ms nominal+next500ms; stop từTRACKING→TERMINAL/SETTLE. Phases ngắn có thể không xuất hiện trong25ms snapshots nhưng vẫn có1ms trace nếu trong window. Transfer safe gate/pause online, CRC/SEQ/index verification, timeout180s/no-progress2s/request3×100ms giữ; STOP/HB/Control luôn hoạt động. Partial trace lưu complete=false, không cần Ctrl+C để kết thúc bình thường.

## 6. Analysis outputs và metric scope

`j1_scurve.py` xuất `.scurve.json`, `.scurve.png` (position/velocity/acceleration/PWM/errors/diagnostics), `.scurve.jerk.png` và `.scurve.trace.analysis.csv` khi có trace. Trace analysis giữ `phase_id_mcu/profile_type_mcu/nominal_jerk_from_phase`, phân biệt analytic reconstruction với measured fields.

RMSE/MAE/peak position và hai velocity errors (`omega_d−omega_hat`, `omega_ref−omega_hat`) chỉ valid TRACKING samples. Scope `partial_tracking_window` khi chưa bao phủ profile; `full_nominal_tracking_window` chỉ khi start/end được bracket trong25ms, có terminal và không gaps/drops/missed ticks. Đây là full observed snapshot window, không có nghĩa mọi1ms mẫu đã lưu hoặc motor/session thành công. Final endpoint/final observed error sau coast/dump, residual net count, observed overshoot, duration/DONE time và startup delay tách riêng.

Jerk plot chứa nominal jerk và derivative acceleration/jerk của omega_cmd/ref/omega_hat dùng **actual snapshot intervals**. Lưu thống kê RMS/MAE/peak của snapshot-derived jerk; đây không phải proof bound1ms, dễ nhiễu do quantization/outer updates. Không lọc/Kalman mới hoặc tự gắn jerk40 làm giới hạn đạt của motor thật. Encoder/KF cùng nguồn không là independent ground truth.

## 7. Software regression và synthetic outcomes

Native MSVC `/W4 /WX`:18groups hiện hữu PASS, `build/j1b14_full_native.log`; **72runtime scenarios0..71 PASS**, core/KF/PI/J1B12/Quintic/address và S-curve tests PASS, `build/j1b14_native.log`.

S-curve tests:46golden vectors,7/reduced phases/zero/invalid/endpoints/continuity/limits/wrap;100STOP/fault fixtures (10cases ở7phases+baseline/terminal/settle), heartbeat/link/PB7 API path/encoder/numerical/timing/limits/overflow, no restart. Runtime actual bench loop/real MDD3A adapter thêm zero,POSITION_FINAL,NO_COUNTS,invalid jerk và unsupported long plan rejection, diagnostics/trace phase tags/startup flags. Native tests không thay thế kiểm tra pad/IRQ/UART thật.

Python **58tests PASS**, `build/j1b14_python.log`;4S-curve groups chạy riêng PASS tại `build/j1b14_scurve_python.log`: golden parity/continuity, invalid CLI không mởserial, full/partial trace/STOP/Ctrl+C/timeouts/mismatched plan/auto-close, partial/full metrics/startup timestamp wrap/jerk/phase reconstruction plots. Fake serial và temporary fixtures, không COM11. J1B12/J1B13 tests giữ outputs như trước. Project/UART audits PASS,73bench/66production sources.

Synthetic first-order plant+quantized encoder, timestamps từ start của fixture (650ms baseline):

| K/tau | Target | Deadzone PWM giả lập | FirstPWM/firstcount(ms) | Outcome | Final count / raw error magnitude |
|---|---:|---:|---|---|---|
|6.741397/0.07293653|+0.5|0|651/713|POSITION_FINAL3150ms|−619 /0.022403184rad|
|6.777220148/0.075084654|+0.5|0|651/713|POSITION_FINAL3150ms|−619 /0.022403184rad|
|6.705574444/0.070788410|−0.5|0|651/712|POSITION_FINAL3150ms|+618 /0.021559237rad|
|Nominal|+0.5|0.025|651/744|POSITION_FINAL3150ms|−613 /0.017339502rad|
|Nominal|−0.5|0.025|651/744|POSITION_FINAL3150ms|+613 /0.017339502rad|
|Nominal|0|0|none/none|DONE1650ms, enables0|0 /0|
|Nominal|+0.5|0.1|651/none|NO_COUNTS800ms|0 /0.5rad|

Deadzone0.025/0.1 là giả định test, không measured friction thresholds. S-curve ở giả định2.5% tạo count sau93ms từ first software PWM, cải thiện startup so với Quintic không count trong150ms; **terminal error vẫn FAIL**. J1B14 không giải quyết mọi vấn đề arrival/physical plant bằng thay profile. Startup dưới stiction lớn hơn vẫn NO_COUNTS; guard không bị bypass. Các assertions xác nhận đúng safe fault, vì vậy regression PASS không phải all motor trajectories PASS.

## 8. Build, RAM, DMA và stack

Cả J1_Bench và Production full rebuild **Keil AC6.24,0errors/0warnings**. Logs `Firmware/MDK-ARM/J1_Bench_j1b14_rebuild.log`, `Firmware_j1b14_rebuild.log`. Không flash/debug hoặc đổi compiler/device pack.

| Target | Code | RO | RW | ZI | RAM RW+ZI |
|---|---:|---:|---:|---:|---:|
|J1_Bench|86476|696|16|103004|103020|
|Production|50334|654|16|44976|44992|

Bench RAM tăng296B so với J1B13. RW_IRAM1 base0x20000000,size0x18938=100664B; RW_IRAM2 base0x2001C000,size0x934=2356B. Trace vẫn56000B, estimator56176B tại0x20000FA8, velocity context576B tại0x200180F8. Heap32768B tại0x2000FC98 giữ nguyên, không dynamic profile/trace allocation hoặc task mới.

Linker lần này đặt **RX DMA256B ởSRAM1 0x2000F914**, **TX DMA256B ởSRAM2 0x2001C598**. Cả hai trong guard[0x20000000,0x20020000), không CCM. Map/address tests/audits PASS; không giả RX luônSRAM2 hoặc TX luônSRAM1 sau link.

Control stack4096B, Comm2048B và các task khác không đổi. Static global callgraph max2440B+Unknown, từ2360B J1B13. Initial decoder full planner tạo manually reconstructed Comm path≈2016B+Unknown (128task+176parser+1712receive), quá sát2048. Final decoder chỉ scalar: receive max840B+Unknown, command_decode472B+Unknown; kết nối indirect callback cho tổng≈1144B+Unknown. Default static report của communication_task_run472B không tự bao phủ callback; đã audit bổ sung đường indirect, không dùng con số472 như complete bound.

Planner init stack600B, static depth792B+Unknown; chạy đầy đủ trongControl lúc off/pre-ARM. Chưa hardware-measure high-water/minimum heap/WCET hoặc runtime của sqrt/cbrt trên MCU. DWT profiling và timing fault1ms giữ, không coi native tests hoặc callgraph là WCET/upper stack bound.

HEX:

- `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`: SHA256 `607ED5935E2C75B5D46959AB4FA2D151858AF1824EEAA37C594621BF2F88F0D2`.
- `Firmware/MDK-ARM/Firmware/Firmware.hex`: SHA256 `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`, **byte-identical trước/sau**.

Host exact tree38files và hashes giữ nguyên: `build/j1b14_host_hashes.json`. Manifest kiểm chứng/log/source/HEX tại `build/j1b14_verification.json`.

## 9. File tạo/sửa

Tạo: `Firmware/HardwareTests/J1/j1_scurve.c/.h`; `Firmware/Tests/HostTools/j1_scurve.py`, `test_j1_scurve.py`; `Firmware/Tests/Unit/test_j1_scurve.c`; `Firmware/Tests/Fixtures/j1_scurve_golden.csv`; báo cáo này, audit/hash/verification JSON và build/regression logs.

Sửa:

- `j1_velocity.c/.h`, `j1_position.c`: mode/config/phase evaluation/startup stamps/tags, shared safety/PI/terminal giữ; portable Quintic source không đổi.
- `j1_bench_runtime.c`: J1B14 probe,0x6F/0x70,116Btelemetry/B4metadata; same1msowner/25msreport.
- `Firmware/Communication/command.c`: bench-only opcode/length/scalar decode; production branch không đổi.
- `j1_smoke.py`, `j1_sysid.py`, `j1_trajectory.py`: CLI/parser/lifecycle/shared analysis S-curve extension; các nhánh J1B12/J1B13 giữ behavior.
- `Firmware/Tests/Integration/test_j1_runtime.c`, `run_j1_tests.cmd`, `check_j1_project.py`, `J1_Bench.uvprojx`: tests/source isolation.
- Unit aggregate initializers `test_j1_position.c`, `test_j1_trajectory.c`: append zeros cho new unused S-curve config fields.
- `Readme/Experiments/J1B13_QUINTIC_TRAJECTORY_TRACKING.md`: hardware failure addendum theo yêu cầu, không chỉnh dữ liệu gốc hoặc kết quả cũ.

Không sửa production project/robot_config.h/Algorithm PID/Kalman hoặc bất kỳ file trong `Host/host_computer_spg30e/`. Không source/asset từ SPG30E được copy vào MCU. Không xóa Trapezoidal.

## 10. Exact commands và giới hạn hardware

Người dùng tự nạp J1_Bench bằng Keil/ST-Link SWD; CP2102 COM11,USART1DMA1152008N1. Motor J1 rời gá chắc, có ngắt nguồn vật lý và limits đã xác nhận. Reset mỗi phiên, Host/firmware khớp version. Không STM32CubeProgrammer hoặc GUI integration.

PING không kích hoạt motor:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --ping-only
```

Sau reset, trial đầu từ root; nominal duration được planner tính1500ms, không truyền Quintic `--trajectory-duration-ms`:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --s-curve-trajectory --target-position 0.5 --cruise-velocity 0.4 --profile-accel 2.0 --profile-jerk 40.0 --position-kp 3.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-timeout-ms 10000 --trajectory-trace --trajectory-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1b14_forward_p05_v04_a2_j40_startup.csv
python Firmware/Tests/HostTools/j1_scurve.py build/j1b14_forward_p05_v04_a2_j40_startup.csv
```

Chỉ dùng budgets25000 khi đã kiểm tra phù hợp bàn thử; default vẫn256, không tự tăng. Gõ **`ARM START SCURVE J1`** để ARM chủ động. STOP+Enter/Ctrl+C giữ; chờ trace/diagnostics/COMclose, không restart mù sauFAULT. Analysis vẫn chạy được với partial/fault CSV và báo scope/error thực tế.

Ở phiên riêng sau reset, đổi trace window`approach`/`stop` và tên CSV để khảo sát cuối profile; Reverse đổi target−0.5, tên file riêng. Không auto loop hoặc terminal correction. Không đổi J/gains/tolerance/guard để che fault trong trial đầu.

Commands software regression:

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_j1_project.py
python Firmware/Tools/check_uart_project.py
```

Chưa kiểm chứng J1B14 startup/final arrival trênhardware, jerk40/peakresponse/overshoot/repeatability dưới ma sát/nguồn/nhiệt/tải thực, PWM vật lý, current/thermal protection, UART throughput/stack/heap/WCET. Không giả cảm biến hoặc bảo vệ chưa có. Mô hình đã cảnh báo terminal error; J1B14 mới là implementation+diagnostic trial preparation, không hardware PASS.
