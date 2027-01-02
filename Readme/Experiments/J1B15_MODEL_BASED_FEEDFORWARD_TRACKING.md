# J1B15 — Model-based Feedforward S-curve Tracking

Ngày2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`; branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Kế thừa AGENTS người dùng cung cấp, context Codex mới nhất `CONTEXT_CODEX_20261129_152728.md`, source thực tế và báo cáo Kalman/J1B10–J1B14. Không tìm thấy báo cáo tách riêng mang tên J1B8 trong Readme; dùng nominal K/tau người dùng đã chỉ định cùng source System Identification hiện có, không tự tạo tài liệu/thực nghiệm còn thiếu.

Đã audit dữ liệu trước khi sửa code, triển khai FF tùy chọn bench-only, regression và rebuild. **Chưa flash/chạy motor hoặc xác nhận J1B15 hardware PASS.** Không thay planner7pha, gains/Kalman, limits/safety, production PID/config/protocol hoặc source Host. Không commit/push/merge. J1B12/J1B13 và baseline S-curve vẫn tái lập được khi không bật FF.

## 1. Audit hardware J1B14 và approach trace J1B14.1

Đọc toàn bộ CSV,1000-row trace, derived trace CSV, session/analysis/trace JSON của:

- `build/j1b14_forward_p05_v04_a2_j40_startup*` — TrialA.
- `build/j1b14_1_forward_p05_v04_a15_j40*` — TrialB/J1B14.1.

Hash inputs trước/sau: [build/j1b15_input_audit.json](../../build/j1b15_input_audit.json). Không regenerate/sửa dữ liệu gốc. Software PWM là giá trị controller/driver báo cáo, không đo điện áp/dòng thực.

| Chỉ số | TrialA | TrialB |
|---|---:|---:|
|Profile V/A/J|0.4/2/40|0.4/1.5/40|
|MCU start(ms)|57233|99007|
|Planned/MCU duration(ms)|1500|1554.1667/1555|
|First software PWM(ms)|57234|99008|
|First encoder count(ms)|57337|99110|
|Startup delay(ms)|103|102|
|Rate-limited ratio online|26.67%|19.05%|
|Max abs(omega_ref−omega_d)|0.06508246|0.06096160rad/s|
|PWM-off(ms)/count|58733/−608|100562/−609|
|First fault(ms)/reason|59733/16|101562/16|
|Final count|−608|−609|
|Final signed error(rad)|−0.013119767|−0.013963714|
|Estimator failures/missed ticks/PWM saturation|0/0/0|0/0/0|

Hai phiên đều POSITION_FINAL16, lifecycle invalidation1, motor/session complete=false, trace1000/1000complete, COM đã đóng. PWM-off/first-fault/final count bằng nhau: error đã có trước PWM-off, không phải thêm coast encoder count sau disable. Encoder stable vẫn có thể ngoài position tolerance; final check hoạt động đúng policy.

TrialA chỉ có startup trace56583..57582ms, không dùng để suy terminal1ms. TrialB approach trace100062..101061ms chứa transition off:

| MCU ms | State | Count | theta_hat | omega_hat | omega_ref | I | PWM requested/applied |
|---|---|---:|---:|---:|---:|---:|---:|
|100062|TRACKING27|−423|0.357103705|0.387400836|0.411960721|0.086711951|+0.091140591|
|**100561**|TRACKING27|**−609**|0.514136970|0.055300381|**0**|**+0.038134981**|**+0.028163217**|
|100562|SETTLE29|−609|0.514135361|0.047170125|0|0|0|
|101061|SETTLE29|−609|0.513963580|≈0|0|0|0|
|101562|FAULT7/reason16|−609|0.513963580|≈0|0|0|0|

Fault cuối nằm ngoài trace; timestamp101562 lấy MCU latched diagnostics, telemetry fault đầu101582ms. Tại100561, P=−0.009971764≈Kp*(0−omega_hat); I còn+0.038134981 nên output vẫn+2.8163% dù reference0 và vị trí đã vượt target. Outer held correction−0.042130440 bị directional velocity clamp về0. Giảm profile A làm giảm rate-limit hoạt động, nhưng chưa loại bỏ positive integral contribution ở cuối giảm tốc.

Đây **không phải bằng chứng saturation windup**: không PWM saturation và AW ratio0. I-term còn mang phần steady input/ma sát và đáp ứng quá độ bình thường của PI. Không tự reset I sớm/tuning gains để xử lý. KF valid ở phaseoff, failure_count0; invalid saufault là lifecycle cause4. Final estimated error TrialA có giá trị, TrialB null do snapshot fault lệch tick so với invalidation, không chứng minh hai numerical behaviors khác nhau.

Mô hình tuyến tính nominal không mô tả mọi friction/deadzone ở vùng0.4rad/s: đầu approach TrialB duty≈0.091/omega≈0.387 khác inverse steady0.4/6.741397≈0.0593. FF là nominal input estimate, PI vẫn phải sửa model residual; không coi K/tau là ground truth dưới mọi tốc độ/tải.

## 2. Feedforward và lựa chọn reference

Bench constants readonly, không thêm tuning knobs hoặc ghi robot_config.h:

```text
K = 6.741397 (rad/s per normalized PWM)
tau = 0.07293653 s
u_ff_velocity = omega_d/K
u_ff_acceleration = tau*alpha_d/K
u_ff = u_ff_velocity + u_ff_acceleration
e_omega = omega_ref - omega_hat
P = 0.18032*e_omega
I_next = conditional_integrate(I, 2.47229*e_omega*0.001)
u_unsaturated = u_ff + P + I_next
```

I đã là PWM contribution cóKi bên trong `Algorithm/pid`, không nhânKi lần nữa. Position Kp3.0; Sa0.1/R hiện hành; Ts1ms và outer correction10ms giữ. FF chỉ chạy cho S-curve TRACKING khi tùy chọn được bật; mặc địnhfalse. Không acceleration FF hoặc model inverse cho J1B12/Quintic/legacy velocity/production.

**Chọn nominal analytic omega_d/alpha_d**, đúng formula yêu cầu; velocity feedback luôn dùng actual limited omega_ref. Không lấy derivative của omega_hat hoặc held position correction để tạo acceleration FF. Cách này tránh đưa các cạnh10ms của feedback và chattering limiter vào input inverse, giữ nominal FF liên tục theo reference V/A. Không tự chuyển FF sang limited-reference inverse hoặc trộn/tuning hệ số.

Hệ quả cần audit: u_ff không phải inverse của omega_ref. Khi rate limiter hoặc direction clamp hoạt động, PI phải xử lý phần mismatch. FF có thể vẫn khác0 khi omega_ref bị giữ0 nhưng nominal profile còn chạy. Nó không được xem là đảm bảo physical acceleration≤2; limiter vẫn giới hạn omega_ref1ms, actual plant acceleration/jerk không có bảo đảm như vậy. DataB đã có max nominal/limited discrepancy≈0.061rad/s nên đây không phải chi tiết có thể bỏ qua. Synthetic tests giữ cùng limiter và assert mỗi reference step≤0.002001rad/s; real metrics lưu riêng tracking theo omega_d và omega_ref.

## 3. Reverse PWM và total-output anti-windup

Raw inverse có thể âm khi forward decel: omega_d<tau*abs(alpha_d). Tự áp negative total PWM sẽ thêm reverse torque, không được mặc định triển khai theo yêu cầu. Vì vậy **FF-enabled mode có opposite-direction PWM inhibition**:

- Target dương: allowed total output[0,+0.15]. Target âm:[−0.15,0].
- Giữ u_ff raw, P/I và total unsaturated để audit, clamp total output về0 khi sai direction.
- Flag `DIRECTION_INHIBITED=1<<17` và `INHIBITED` phân biệt với PWM magnitude saturation. `MODEL_FF=1<<16` chỉ feature enable, không khẳng định FF đang áp dụng khi đãSTOP/FAULT.
- Không thêm reverse-braking state, corrective motion, minimum PWM/floor/kick/friction compensation. Không đổi planner, position/velocity reference generator hoặc terminal policy.

**Baseline FF-off giữ output range/logic PI cũ**, kể cả các signed PWM PI có thể tự sinh. Vì vậy paired comparison là “baseline PI” so với “PI+nominal FF+reverse-output safety policy”, không phải phép đo thuần unconstrained inverse chỉ thêm một số. Raw u_unsaturated và direction-gated ticks cho phép nhận biết ảnh hưởng này. Không bỏ guard để ép kết quả tốt hơn.

Tái sử dụng `pid_update()` nguyên bản, không sửa production Algorithm. Trước một FF call, tạm dịch **output window của PI**:

```text
PID.out_min = total_allowed_min - u_ff
PID.out_max = total_allowed_max - u_ff
PID.i_min/i_max giữ [-0.15,+0.15]
pid_update(...): conditional integration theo shifted window
restore original PID output bounds ngay sau call, kể cả failure
u_unsaturated = u_ff + P + stored I
requested = clamp(u_unsaturated, total_allowed_min, total_allowed_max)
```

Do đó AW quyết định theo tổng PI+FF, bao gồm direction gate. Candidate integral bị chặn nếu đẩy xa hơn ra ngoài allowed total, nhưng được unwind trở lại. Không có tracking back-calculation gain mới. Native test đặc biệt đặt **P alone<15% nhưng P+FF>15%**, xác nhận I không tiếp tục tăng; test symmetric saturation, recovery và đúng1lầnKi*Ts.

Driver BUSY/inhibition giữ applied0 và rollback I theo lifecycle hiện hữu; requested/unsaturated được recompute có FF, không vô tình bỏ FF trong diagnostic sum. STOP/FAULT/HB/PB7/encoder/timing disable ngay, resetI/reference và **zero cả3 FF fields**; không có deferred FF write ngoài Control owner. NoCounts guard/last_motion không thay đổi. Gating PWM0 không tạo count giả hoặc reset stall timer; nếu output trở lại khác0 mà last_motion đã quá150ms, guard vẫn fault ngay.

## 4. Startup và terminal transition

Start nominal v=a=0 nên FF0 tại t0; tăng theo analytic S-curve, không step/kick. FF không active trongbaseline hoặc zero-displacement. Khi profile finished, omega_d=alpha_d=0 và FF deactivated; terminal reference vẫn ramp→0 theo limiter cũ, rồi disable PI/PWM. SETTLEmin1000ms/quiet150ms và raw/KF/error/speed final predicate giữ; không terminal P correction hoặc restart.

Conditional AW không tự xóa I ở mỗi pha; I reset ở các disable/stop/fault như baseline. Direction gating có thể giữI theo total-range policy trong decel; đây là bounded feedback state, không active holding. First-fault diagnostics lưu FF snapshot trước reset; online/trace fault rows đã zero do actuator shutdown. Không nhầm hai thời điểm như baseline J1B13 audit.

## 5. Protocol, diagnostics và data tools

Bench probe J1B15. `--model-feedforward` chỉ hợp lệ với `--s-curve-trajectory`, yêu cầu firmwareJ1B15 và positionKp3.0. Confirmation riêng **`ARM START SCURVE FF J1`**. FF-off vẫn dùng confirmation cũ và ARM0x6F; FF-on dùng bench-only0x71 với cùng57B profile/config payload, opcode là opt-in rõ ràng. Production V1.0 không đổi.

- FF0x93 payload128B: S-curve116B + FFvelocity/FFacceleration/total3float. P/I, total unsaturated, requested/applied, saturation/AW/inhibition vẫn có trong fields cũ.
- FF first-fault query0x6D/B3 payload128B: trajectory116B + last FFcomponents3float. NgoàiFF, các mode giữ lengths/schema cũ.
- Không tăng max protocol payload128 hoặc trace record56B/capacity1000. Trace giữ I/ref/hat/requested/flags; nominal FF/P/total tái dựng offline từ MCU start, profile và held data, tên fields ghi rõ reconstructed. FF chỉ nonzero khi valid tracking phase, không giả nguồn vẫn chạy saufault.
- Same25ms telemetry. Wire(120+136)*40=10240B/s≈88.9% củaUART1152008N1; headroom11.1%, chưa hardware throughput validation. Safe trace metadata acceptance vẫn pause online;180s total/no-progress2s/request3×100ms giữ. Không tăng timeout để giấu queue pressure.

`j1_scurve.py`/shared analysis bổ sung FF summary, component-consistency peak, direction gate ratio, nominal-vs-limited reference discrepancy và `.scurve.feedforward.png`: inverse components, PI terms, total/requested/applied và inhibition/AW. Existing `.scurve.json/.png/.jerk.png` vẫn có. Trace analysis thêm reconstructed FFv/FFa/total/P/total-unsaturated/direction gate. Actual online CSV fields từ MCU là authoritative; reconstructed float32-vs-Python sai khác nhỏ không dùng như voltage/current measurement.

`j1_feedforward.py` so sánh2CSV, kiểm matched profile/gains/limits/KF/CPR/sign, align theo MCU start, xuất overlay/JSON. Nếu một phía partial, `full_tracking_metrics_comparable=false`; không tính improvement từ các window khác nhau. Tool không chứng minh supply/temperature/load/gear backlash/shaft reference ban đầu giống nhau, cảnh báo rõ thêm reverse-PWM guard trongFF.

## 6. Validation với cùng profile và plant

Profile so sánh: |target|0.5,V0.4,profileA1.5,J40,Kp3,innerPI/KF cố định, referenceVmax0.6/accel2,PWM15%,rawbudgets800. Cả hai mode khởi đầu theta/w/I0, cùng quantized encoder/plant/update1ms. Motor model first-order, deadzone là giả định test; không fit lại hoặc thay model giữa cặp. Baseline ideal-IO có thể có signed PI PWM gần cuối, FF policy chặn opposite torque; real MDD3A deadtime được test riêng qua runtime/Busy tests, không coi ideal plant là mô tả đầy đủ driver thật.

[Paired synthetic CSV](../../build/j1b15_synthetic_comparison.csv), [summary JSON](../../build/j1b15_synthetic_summary.json), [đồ thị synthetic](../../build/j1b15_synthetic_comparison.png). 28runs=7plants×2directions×2modes. Bảng dưới là positive direction; reverse paired có error signs đối xứng trong model này, không suy thành symmetry của motor thật:

| Plant/giả định | PI abs final error(rad) | FF abs final error(rad) | FF outcome | PI/FF position RMSE(rad) |
|---|---:|---:|---|---|
|Nominal K6.741397/tau0.07293653|0.01733951|0.00214846|DONE|0.00742045/0.00085890|
|Identified forward|0.01733951|0.00299241|DONE|0.00741712/0.00087299|
|Identified reverse|0.01733951|0.00214846|DONE|0.00742164/0.00084531|
|Hypothetical K×0.8,tau×1.2|0.02409109|0.00890004|DONE, margin nhỏ|0.00979569/0.00165670|
|Hypothetical K×1.2,tau×0.8|0.01311977|0.00207127|DONE|0.00583395/0.00243895|
|Nominal+deadzone0.025|0.01227583|0.00375917|DONE|0.00702264/0.00181612|
|Nominal+deadzone0.1|NO_COUNTS, error0.5|**0.01304258**|**POSITION_FINAL**|Không so partial PI với full FF|

Nominal velocity RMSE theoomega_ref:0.05202511→0.01357017rad/s, theoomega_d:0.04254998→0.01383942. Startup delay nominal firstsoftwarePWM→firstcount62→37ms. Deadzone0.025:98→54ms. Deadzone0.1:baseline không count trong150ms, FF firstcount139ms sau firstPWM nhưng **dừng thiếu** target577counts so với khoảng592.454, ngoài tolerance≈0.01304rad. Tất cảnonzero full trajectories kết thúc policy check3205ms của fixture, trong đó650baseline+1555profile+1000settle.

Tổng baseline0/14DONE (12POSITION_FINAL,2NO_COUNTS); guardedFF12/14DONE, **2POSITION_FINAL**. Không che các thất bại. Với K thấp/tau lớn, error0.00890 chỉ còn≈1.3count margin dưới0.01; không đủ chứng minh robust arrival. Overshoot nominal physical synthetic0.01746987→0.00224626rad; raw count final và after1000ms thêm được lưu riêng, không gộp physical truth với encoder/KF metrics.

Nominal FF direction gate94ticks; ideal baseline có54reverse-PWM ticks trong model, trong khi hardwareTrialB approach trace không có negativePWM. Điều này và startup model62ms so với real102ms chứng minh model/actuator/friction chưa khớp hoàn toàn thực tế. Improvements thuộc toàn policy FF+AW+direction-inhibition; không khẳng định pure inverse là nguyên nhân duy nhất hoặc hardware sẽPASS.

Stiction0.025/0.1 và uncertainty±20% là giả định, không phải new identification. No friction term trong model inverse. Trường hợp stiction lớn còn undertracking/final error, có thể do missing nonlinear dynamics và finite terminal policy; không thêm compensation, kick, reverse braking hoặc corrective motion để đạtPASS.

## 7. Regression

- Native MSVC `/W4 /WX`:18groups production/portable hiện hữu PASS, `build/j1b15_full_native.log`.
- J1 core/KF/PI/J1B12/Quintic/S-curve/address giữPASS; **77runtime scenarios0..76 PASS**, thêm FFpositive/reverse, locked encoder fault, wrong gain rejection,STOP và max128Btelemetry/diagnostics/trace flags. `build/j1b15_native.log`.
- FF unit: total-outputAW khiP alone<limit nhưngPI+FF vượt, clamp/unwind, config-window restore, no doubleKi, driver inhibition/I rollback, zero target không enable, terminal NoCounts, reset/no restart và100safety fixtures(7phases+baseline/terminal/settle×10causes). 28paired synthetic runs kiểm count/tracking/overshoot/full-vs-partial, ref step≤0.002001,PWM≤15%,I bounds và no reverse PWM khiFF.
- **61Python tests PASS**, `build/j1b15_python.log`;3new groups gồm FFversion/opt-in/gain guards, full1000/partial trace/STOP/Ctrl+C/auto-close, 128Bdecoder/first-faultFF, component analysis/plots, matched comparison và mismatch rejection. Fake serial/temp files, không mởCOM11. `build/j1b15_ff_python.log` là nhóm riêng.
- Project/UART isolation audits PASS:73bench/66production sources. Hash plannerC/.h và exact38-file Host tree không đổi. Input hardware CSV/JSON không đổi.

Regression PASS nghĩa implementation xử lý đúng cả fault cases, không nghĩa mọitrajectory/plant PASS. Các plots synthetic đã được kiểm tra trực quan; RMSE của baseline bịstartupfault được gắnpartial và không vẽ như full-profile comparator.

## 8. Build, RAM, stack và cycles

Cả hai full rebuild **Keil AC6.24,0errors/0warnings**. Logs `Firmware/MDK-ARM/J1_Bench_j1b15_rebuild.log`, `Firmware_j1b15_rebuild.log`. Không nạp/debug hoặc đổi toolchain.

| Target | Code | RO | RW | ZI | RAM RW+ZI |
|---|---:|---:|---:|---:|---:|
|J1_Bench|86756|696|16|103064|103080|
|Production|50334|654|16|44976|44992|

RAM+60B so với J1B14. RW_IRAM1 base0x20000000,size0x18958=100696B; RW_IRAM2 base0x2001C000,size0x950=2384B. Estimator56176B tại0x20000FE0, trace56000B không tăng; velocity context600B tại0x20018100. Heap32768B0x2000FC9C, không task/stack allocations mới hoặc dynamic trace.

TX DMA256B0x2000FB9C(SRAM1), RX DMA256B0x2001C408(SRAM2), đều nằm trong guard[0x20000000,0x20020000), không CCM. Map/DMA address audits PASS.

Control stack4096B/Comm2048B giữ. Static max2240B+Unknown (compiler layout khácJ1B14), receive848B+Unknown, command_decode472B+Unknown; nối task128+parser176+receive848≈1152B+Unknown cho Comm callback. Không dùng các số này làm upper bound hoặc thay đo high-water/ISR/FPU. Chưa đo minimum heap/high-water/WCET J1B15 trên MCU.

DWT hooks giữ: `pi_cycles/pi_max_cycles` ởFF bao gồm model components, shifted-windowPID và total clamp; trajectory cycles vẫn chỉ reference/outer stage, control cycles stage rộng hơn. Baseline hardwareTrialB ghi maxcontrol56214cycles≈334.6us tại168MHz, maxtrajectory3057≈18.2us; **đây là J1B14.1 trướcFF**, không là execution time mới. Native mocks không chứng minh timing hardware; guard1ms/missed ticks vẫn override nếu FF mất deadline. Cần đọc actual J1B15 profiling sau trial, không tự tăng timeout.

HEX:

- `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`: SHA256 `4795F31B754CC35B0BFECE60B41C03DEDBD98F7689DE6E17168CF8D65A11F58F`.
- `Firmware/MDK-ARM/Firmware/Firmware.hex`: SHA256 `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`, **byte-identical trước/sau**.

## 9. File tạo/sửa

Tạo: `Firmware/Tests/Unit/test_j1_feedforward.c`; `Firmware/Tests/HostTools/j1_feedforward.py`, `test_j1_feedforward.py`; báo cáo này, protected/input/verification JSON, synthetic CSV/summary/PNG và regression/build logs.

Sửa:

- `Firmware/HardwareTests/J1/j1_velocity.c/.h`: bench constants/optional fields, FFcompute viaPIDreuse, totalAW/inhibition/reset, first-faultFFdata/flags.
- `j1_position.c`: FFopt-in trongS-curveARM, gain3 validation; planner/source `.c/.h` không đổi.
- `j1_bench_runtime.c`: J1B15probe, opcode0x71, FF128Btelemetry/diagnostics.
- `Firmware/Communication/command.c`: bench-only0x71/scalar parse; production branch giữ.
- `j1_smoke.py`, `j1_sysid.py`, `j1_scurve.py`, `j1_position.py`, `j1_trajectory.py`: CLI/version/lifecycle/decoding/analysis extensions, baseline branches giữ.
- `Firmware/Tests/Integration/test_j1_runtime.c`, `Firmware/Tests/Unit/run_j1_tests.cmd`: tests/source coverage mới.

Không sửa Algorithm PID/Kalman, robot_config.h, production project/protocol/HEX, S-curveplanner, hoặc `Host/host_computer_spg30e/`. Không J2/J3/GUI integration. Protected/source/log/HEX verification: `build/j1b15_verification.json`; protected40hashes=38Hostfiles+2plannerfiles.

## 10. Exact CLI — fair baseline và FF trial

Chỉ J1 motor rời gá chắc, output tự do, có ngắt nguồn vật lý và raw budgets xác nhận an toàn. **800counts ở đây kế thừa trialB motor rời; không là default hoặc safety rating cho robot đã lắp ráp.** Global defaults vẫn256 và không auto-increase. User tự flash đúng J1_Bench từKeil/ST-LinkSWD, CP2102COM11/USART1DMA1152008N1; Codex không flash/chạy motor.

Reset MCU trước mỗi phiên. Giữ cùng supply/temperature/load/shaft setup có thể thực hiện, không auto-run hai trial; relative baseline không chứng minh absolute mechanical initial state giống nhau.

Baseline PI, profile giốngTrialB (không `--model-feedforward`):

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --s-curve-trajectory --target-position 0.5 --cruise-velocity 0.4 --profile-accel 1.5 --profile-jerk 40 --position-kp 3.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-timeout-ms 10000 --trajectory-trace --trajectory-trace-window approach --travel-limit 800 --position-limit 800 --csv build/j1b15_baseline_a15_approach.csv
```

Gõ `ARM START SCURVE J1`. Sau khi session/trace/COM đã đóng và user resetMCU, FFtrial:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --s-curve-trajectory --model-feedforward --target-position 0.5 --cruise-velocity 0.4 --profile-accel 1.5 --profile-jerk 40 --position-kp 3.0 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-timeout-ms 10000 --trajectory-trace --trajectory-trace-window approach --travel-limit 800 --position-limit 800 --csv build/j1b15_ff_a15_approach.csv
```

Gõ **`ARM START SCURVE FF J1`**. Actual duration auto-plan1555control ticks, không truyền Quintic duration override. STOP+Enter/Ctrl+C/HB giữ; không auto-reconnect/restart. Nếu startup fault làm approach window0samples, vẫn giữ partial/first-fault diagnostics; không retry motor mù. Startup window có thể khảo sát ở phiên riêng sau khi đánh giá lỗi.

Analysis và comparison (chỉ thực hiện khi các CSV có thật):

```powershell
python Firmware/Tests/HostTools/j1_scurve.py build/j1b15_baseline_a15_approach.csv
python Firmware/Tests/HostTools/j1_scurve.py build/j1b15_ff_a15_approach.csv
python Firmware/Tests/HostTools/j1_feedforward.py build/j1b15_baseline_a15_approach.csv build/j1b15_ff_a15_approach.csv --out build/j1b15_baseline_vs_ff
```

`j1_feedforward.py` cũng tạo/refresh individual analysis nên không trỏ vào bản gốc muốn giữ bất biến nếu chưa sao lưu. Phần triển khai này không chạy analysis lên hardware inputs gốc.

Software commands:

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_j1_project.py
python Firmware/Tools/check_uart_project.py
```

## 11. Giới hạn còn lại

Chưa có J1B15 hardware data. Model first-order motor rời bỏ qua Coulomb/static friction, deadzone, gearbox/backlash, supply/thermal/load dependence và driver nonlinearities; nominal inverse không bảo đảm tracking, final tolerance hoặc dừng. Paired model chỉ khảo sát các uncertainty cases đã liệt kê, không exhaustive robust proof. Reverse inhibition có thể hạn chế deceleration, rate limiter có thể làm nominal-vs-limited mismatch, còn stiction lớn đã gây POSITION_FINAL trong simulation.

Giữ nguyên policy và báo lỗi nếu không đạt. Cần actual CSV/approach/startup traces, component/gating metrics, stack/heap/profiling và PWM/current/shaft reference độc lập trước khi kết luận hardware. Không giả có current/thermal sensors hoặc thêm bảo vệ phần cứng chưa hỗ trợ. Chưa mở rộng sang robot lắp ráp/J2/J3/production.
