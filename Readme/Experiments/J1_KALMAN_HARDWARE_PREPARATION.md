# J1 Kalman — Estimator và chuẩn bị kiểm thử phần cứng

- Thời điểm: 2026-11-30 10:47 +07:00 (Asia/Saigon).
- Root: `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`.
- Branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`; working tree có thay đổi từ trước, chưa commit.
- Kế thừa `Readme/Context/CONTEXT_CODEX_20261129_152728.md`, source hiện hành, yêu cầu Kalman đính kèm và các quyết định bench trong phiên chat. Context cũ không mô tả đầy đủ các chế độ Continuous/Active Calibration/Step Response đã bổ sung trong phiên; source hiện tại được dùng để kiểm chứng.
- Phạm vi hoàn thành: estimator và hardware-test preparation. Chưa flash, chạy motor, PI/PID/cascade, commit/push/merge. Không áp dụng CPR/sign vào `robot_config.h`.

## 1. Audit và quyết định

Source hiện có dùng `Firmware/Algorithm/kalman.c/.h`, không có `filter.c/.h` riêng. Chưa có Kalman bench từ trước. Module portable này đã có predict/correct, kiểm tra tham số/dt/finite/S/covariance, update atomic, Q tính từ dt/Sa và Joseph form. Covariance lưu p00/p01/p11 nên hai phần tử off-diagonal dùng chung, symmetry được bảo toàn theo biểu diễn. Không cần tạo thuật toán Kalman trùng lặp; **không sửa Algorithm hoặc production controller/config**.

Audit source/tài liệu hiện hữu chưa thấy báo cáo Independent Validation ±10% riêng. Chuẩn bị lệnh ±10% bên dưới; không coi validation này đã được thực hiện. Không thực hiện lại calibration hay system identification.

Keil bench ban đầu dùng floating-point options cho phép giả định không có NaN/Inf. Lần build đầu phát cảnh báo khi biểu diễn NaN. Đã bật `-fno-fast-math -ffp-contract=off` riêng target **J1_Bench**, để các kiểm tra finite giữ đúng ý nghĩa. Production options không đổi; HEX production rebuild giữ nguyên hash.

## 2. Mô hình và cấu hình

- x=[theta, omega]ᵀ; A=[[1,Ts],[0,1]], H=[1,0], Ts=0.001 s.
- z = -2*pi*relative_count/7445; CPR 7445, encoder sign -1 chỉ dành bench.
- Không đưa PWM hoặc vận tốc sai phân vào measurement/prediction. PWM chỉ vận hành bài test.
- Q = Sa * [[Ts³/3,Ts²/2],[Ts²/2,Ts]]. Default Sa=.1: Q00=3.333333333e-11, Q01=Q10=5e-8, Q11=1e-4.
- R default=5.93538762e-8 rad². P00=R, P01=0, P11=.01; initial theta=z, omega=0.
- Predict x=A*x, P=A*P*Aᵀ+Q; innovation=z-theta_pred, S=P00_pred+R, L=P_pred*Hᵀ/S; correct x=x_pred+L*innovation.
- Covariance correction: Joseph `(I-LH)P_pred(I-LH)ᵀ + LRLᵀ`.
- Không hardcode gain. Test gain mặc định tính ra Ltheta=.24912678, Lomega=35.56795120, phù hợp giá trị lý thuyết.
- Sa .03, .1, .3, 1.0 đã qua test; R/Sa nhận float32 finite, R>0, Sa>=0. Chỉ cấu hình một lần khi IDLE, trước ARM; reset MCU để đổi phiên.

## 3. Lifecycle, sample và safety

Estimator chạy trong sole-owner Control Task sau state/safety step, dùng chính raw/count/delta của tick đó. Adapter encoder cache một lần đọc hardware mỗi tick; ARM preparation và core stepping dùng cùng sample, không tạo hai sample encoder khác nhau trong một tick.

Trong baseline estimator được gọi mỗi 1 ms nhưng **chưa khởi tạo vận tốc** cho đến khi raw encoder đứng yên liên tục 150 ms. Status đánh dấu giai đoạn chưa initialized. Baseline vẫn tối thiểu 500 ms; step default ±15%/2000 ms, stop tối thiểu 1000 ms với ổn định 150 ms và timeout NOT_STOPPED 3000 ms, theo core hiện hành.

Core bench hiện commit relative origin ở thời điểm bắt đầu step. Wrapper chỉ dịch tọa độ position estimate theo thay đổi origin, giữ velocity và covariance; đây không phải reset giữa chuyển động. Không reset ở PWM-off, không ép omega_hat về 0 khi PWM=0. Tiếp tục update trong giảm tốc và trạng thái DONE.

Tick thực tế phải có notification n=1 và chênh timestamp đúng 1 ms (unsigned subtraction hỗ trợ wrap). Duplicate/missed/discontinuous timestamp gây TIMING fault, invalid estimator, không dùng sample lỗi như 1 ms. Numerical failure gây ESTIMATOR fault, sticky invalid; không tự reset filter hoặc chạy lại. Numeric safety vẫn dùng count/delta gốc; không dùng estimate để che lỗi encoder.

Giữ STOP/Ctrl+C, heartbeat500ms, PB7, startup guard, encoder/stall, travel/position, timeout, cap ±15%, J2/J3/servo không được kích hoạt. Continuous/Calibration/Open-loop/Step Response cũ vẫn có test regression. Kalman chỉ được cấu hình cho step-response. Phiên step tối đa 60000 ms, phiên calibration nền 180 s như hiện hữu.

PB7 vẫn là output được đọc lại, chưa phải xác nhận một interlock phần cứng độc lập. Source bench chưa có đo dòng/nhiệt độ; không giả định driver protections đã được kiểm chứng.

## 4. Telemetry và trace

Bench version **J1B9**; production protocol không đổi. Không bật Kalman: sample0x92 vẫn68B. Bật Kalman: sample112B mỗi20ms, gồm base sample và các field:

`theta_raw`, `omega_raw_1ms`, `theta_hat`, `omega_hat`, `estimator_status`, `missed_ticks`, `estimator_invalid_count`, `estimator_cycles`, `estimator_max_cycles`, `innovation`, `trace_truncated`.

Host StepWriter vẫn tính `omega_rad_s`/RPM từ chênh accumulated count giữa timestamp telemetry thực tế. `omega_raw_1ms` là derivative của đúng tick snapshot; không phải derivative của cả khoảng20ms. Không lọc/upsample hai loại này. Dữ liệu count/raw gốc được giữ.

Status bit0=numerically valid, bit1=initialized, bit2=timing discontinuity; state ở bits8..15, reason ở bits16..23. Phải có bit0 và bit1 trước khi dùng estimate. Placeholder zero khi chưa initialized không phải measurement/estimate hợp lệ.

Trace static1000samples x32B=32000B, không dynamic allocation, không UART1kHz. Mỗi sample gồm int64 relative_count, uint32 timestamp, applied PWM, theta_hat, omega_hat, int32 delta1ms, uint32 status. Serialize từng field little-endian, không memcpy struct lên UART.

Chọn một cửa sổ mỗi phiên:

- `startup`: từ ARM, tối đa1000ms; bao gồm baseline và khoảng500ms tăng tốc mặc định. Khoảng đầu150ms chưa initialized được đánh dấu.
- `steady`: từ PWM-on+1000ms, tối đa1000ms.
- `stop`: từ tick PWM-off, tối đa1000ms.

Capture tự freeze sau capacity, không ghi đè. `truncated=1` báo chạm giới hạn cửa sổ khi có sample tiếp theo; không có buffer overwrite, không có nghĩa trace là toàn phiên. Nên chọn các cửa sổ trong các lần chạy riêng, không ghép chúng thành một lần đo liên tục.

Command bench-only: 0x68 cấu hình token/Sa/R/window trước ARM; 0x6A đọc metadata; 0x69 đọc một sample theo index. B2/B1 reply qua shared_response_push và Comm owner hiện có. Không blocking/dump loop trong Control. Host request từng index, retry giữ exact frame/SEQ và kiểm tra index/CRC.

Dump chỉ được chấp nhận khi CAL_DONE hoặc fault an toàn, PWM requested/applied0, đã off>=1000ms và encoder quiet>=150ms. Không dump nếu reason là ENCODER/DRIVER/NOT_STOPPED; lỗi đọc raw làm mất quiet confirmation. Python tự dump sau CAL_DONE; nếu fault trước DONE thì không tự dump trace, vẫn lưu telemetry và metadata phiên incomplete. Reset/reconnect không tự re-arm.

Online Kalman frame120B gồm wire overhead, ở50Hz ~6000B/s (52.1% TX1152008N1), chưa tính reply. Trace dump diễn ra sau dừng, request/reply tuần tự; snapshot20ms vẫn có thể được ghi thêm trong lúc dump. STOP/HB vẫn có đường ưu tiên riêng. Không phải stream1kHz.

## 5. Analysis và giới hạn diễn giải

`Firmware/Tests/HostTools/j1_kalman.py` đọc telemetry CSV và tự tìm `.trace.csv/.trace.json` cùng stem, hoặc nhận `--trace` chỉ định. Xuất `.kalman.json/.kalman.png`.

Đồ thị: PWM, position raw/hat, raw velocity1ms và hat, window10ms/20ms cùng encoder, residual/innovation, zoom tăng tốc/giảm tốc, DWT/missed ticks. Trace và online được căn theo timestamp MCU với signed modular offset; trace bắt đầu trước snapshot đầu vẫn căn đúng. Không upsample20ms thành trace1ms.

Metrics: steady mean/std/peak-to-peak, RMSE so với reference cùng encoder, residual, missing snapshots/control ticks, trace missing/index/validity diagnostics, cửa sổ truncation, delay khảo sát ±50ms so với window10ms, stop threshold transient. Steady region là500ms cuối step, đồng thời ít nhất1s sau PWM-on. Nếu cửa sổ không chứa steady/transient phù hợp thì metrics tương ứng null/không xuất, không tự suy diễn. Delay này bao gồm ảnh hưởng averaging của reference10ms, không phải độ trễ so với ground truth. Noisy raw1ms chỉ có đầy đủ khi trace thật được thu.

`hardware_accuracy_validated` luôn false: window velocity từ cùng encoder và nominal model không phải independent ground truth. Giá trị K=6.741397, tau=.07293653 chỉ dùng synthetic test và tham chiếu, không dùng prediction của filter. Không có kết quả motor thật trong báo cáo.

## 6. Kết quả test

- Native hiện hữu:18 groups MSVC /W4 /WX PASS (`build/kalman_native_regression.log`).
- J1 core +37runtime scenarios0..36 + estimator test mới PASS (`build/kalman_j1_regression.log`).
- Runtime Kalman: startup/steady/stop trace, positive/negative PWM, STOP, HB, PB7, missed timestamp, encoder error, stall; reject dump/tuning giữa chuyển động, đọc encoder hardware đúng một lần/tick. Các assert chỉ kích hoạt J1.
- Algorithm hiện có so sánh với reference double/Joseph độc lập. Test estimator mới bổ sung default gain, stationary, NaN/parameters/dt, covariance, timestamp wrap, quantized plant +/-/acceleration/coast, sticky invalid, reset/session, trace capacity/truncation và no-force-zero tại PWM-off.
- Synthetic plant200000ticks: gain6.741397, tau.07293653, quantizationCPR7445, Ts1ms. Sau warmup: n199500, Kalman velocity RMSE0.01313366rad/s, raw derivative1ms RMSE0.22090159rad/s. Đây là số liệu tổng hợp, không phải motor thực.
- Python:32 tests (22J1 Host +2SysID +3UART +5Kalman) PASS. Fixtures synthetic/fake serial, temp CSV/PNG/JSON; không mở COM. Có test actual interval/wrap, trace timestamp trước snapshot đầu, config/start/dump order/index/stream closure, reject invalid CLI, analysis không có trace không nhận là high-rate validated.
- UART/project isolation audits và git diff --check PASS. Bench69sources, production66sources.

Lệnh regression từ root:

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_uart_project.py
python Firmware/Tools/check_j1_project.py
```

## 7. Keil build, memory, stack và timing

AC6.24 full rebuild cả hai target:0errors/0warnings.

| Target | Code | RO | RW | ZI | RAM RW+ZI | Flash Code+RO+RW |
|---|---:|---:|---:|---:|---:|---:|
| J1_Bench | 56756 | 664 | 16 | 77544 | 77560 | 57436 |
| Firmware | 50334 | 654 | 16 | 44976 | 44992 | 51004 |

Bench allocated flash LR_IROM1 size0xE060=57440B, gồm alignment. SRAM RW_IRAM1 base0x20000000 size0x12EF8=77560B, limit0x1C000=112KiB. RW_IRAM2 dùng0B. Estimator object0x20000DA8 size32120B, gồm metadata120B+trace32000B; sample array bắt đầu0x20000E20 và kết thúc trước0x20008B20. RX DMA0x20009C4C/256B, RX ring0x20009D4C/512B nằm SRAM thường, không CCM.

FreeRTOS heap32768B và MSP1024B đã nằm trong ZI; không cộng lại task stacks cấp từ heap. Control stack2048B hiện hữu. Linker static callgraph biết1304B ở chuỗi Control→bench→estimator→kalman→math library; còn unknown indirect calls, interrupt/RTOS/FPU context. Không coi744B chênh lệch là margin đã chứng minh. Cần đo stack high-water trong hardware session an toàn; INCLUDE_uxTaskGetStackHighWaterMark đã bật, chưa đo thực tế.

DWT CYCCNT quanh estimator step (gồm trace copy và stop handling nếu lỗi), xuất current/max cycles. Host thêm quy đổi nominal168MHz. Whole-Control budget guard hiện hữu giữ nguyên. Chưa có cycle số thực/hardware WCET/jitter/overrun/high-water; native mocks DWT không tạo timing evidence.

Build logs:

- `Firmware/MDK-ARM/J1_Bench_kalman_rebuild.log`
- `Firmware/MDK-ARM/Firmware_kalman_rebuild.log`

HEX:

- Bench: `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`, SHA256 `0B6FD426C34587D40D9A20684B67303609DFBF1E6248434D9A0D9374E0FB10C9`.
- Production: `Firmware/MDK-ARM/Firmware/Firmware.hex`, SHA256 trước/sau đều `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`.

Approval review ban đầu hiểu nhầm build production là ngoài scope; đã đối chiếu lại mục11 trong yêu cầu đính kèm có chỉ dẫn build cả hai target, và build đã được xét duyệt lại thành công. Không còn bước build nào bị chặn.

## 8. Exact hardware commands (người dùng tự thao tác)

Chỉ motor rời, gá chắc, trục quay tự do. User tự nạp J1_Bench.uvprojx bằng Keil/ST-Link SWD; CP2102 COM11, USART1 DMA1152008N1. Không cần CubeProgrammer. **Reset MCU trước mỗi lệnh đo** để once-per-boot guard/SEQ0 hợp lệ; mỗi lệnh đợi user nhập `START STEP J1`, không tự chạy test theo lịch.

Các giới hạn25000count dưới đây là cấu hình ví dụ cho bàn thử đã được xác nhận; không phải travel envelope cơ khí đã đo trong phiên này. Nếu chưa xác nhận, giữ mức giới hạn phù hợp do user quyết định. Không vô hiệu travel/position bằng0.

Cài dependency nếu thiếu:

```powershell
python -m pip install pyserial numpy scipy matplotlib
```

1. Forward15%, Sa.1, startup trace:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 15 --step-ms 2000 --kalman --kalman-sa 0.1 --kalman-r 5.93538762e-8 --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_f15_sa01_startup.csv
```

2. Reverse15%, Sa.1 (reset trước):

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm -15 --step-ms 2000 --kalman --kalman-sa 0.1 --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_r15_sa01_startup.csv
```

3. Forward15%, Sa.03 (R giữ mặc định):

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 15 --step-ms 2000 --kalman --kalman-sa 0.03 --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_f15_sa003_startup.csv
```

4. Forward15%, Sa.3:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 15 --step-ms 2000 --kalman --kalman-sa 0.3 --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_f15_sa03_startup.csv
```

Sa1.0 tùy chọn: thay `--kalman-sa 1.0` và dùng tên CSV riêng. Đo thêm cửa sổ steady và stop trong các lần reset/chạy riêng:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 15 --step-ms 2000 --kalman --kalman-sa 0.1 --kalman-trace --kalman-trace-window steady --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_f15_sa01_steady.csv
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 15 --step-ms 2000 --kalman --kalman-sa 0.1 --kalman-trace --kalman-trace-window stop --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_f15_sa01_stop.csv
```

Không copy chạy hai lệnh liên tiếp mà bỏ qua reset/giám sát. STOP+Enter hoặc Ctrl+C dừng PWM; phần mềm tiếp tục thu coast/stop confirmation. Nếu lỗi link/fault thì phiên không được coi là complete. Không tự restart.

5. Phân tích và user chọn Sa từ kết quả thật:

```powershell
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_f15_sa01_startup.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_r15_sa01_startup.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_f15_sa003_startup.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_f15_sa03_startup.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_f15_sa01_steady.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_f15_sa01_stop.csv
```

6. Independent test input ±10% sau khi đã chọn cấu hình (reference vẫn không phải independent speed ground truth):

```powershell
$ChosenSa = Read-Host 'Sa đã chọn từ kết quả thực nghiệm'
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 10 --step-ms 2000 --kalman --kalman-sa $ChosenSa --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_validation_f10.csv
# Reset MCU trước phép đo tiếp theo
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm -10 --step-ms 2000 --kalman --kalman-sa $ChosenSa --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_validation_r10.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_validation_f10.csv
python Firmware/Tests/HostTools/j1_kalman.py build/j1_kf_validation_r10.csv
```

Artifacts theo stem CSV: `.csv` telemetry, `.step.json` session config/status, `.trace.csv` actual1ms, `.trace.json` dump status/capacity/tuning, `.kalman.json`, `.kalman.png`. Chưa có các artifact measurement thật này nếu user chưa chạy hardware. Report này không ghi đè dữ liệu thí nghiệm.

## 9. File tạo/sửa trong hạng mục này

Mới:

- `Firmware/HardwareTests/J1/j1_estimator.c/.h`: wrapper dùng Algorithm Kalman, validity, timing, static trace.
- `Firmware/Tests/Unit/test_j1_estimator.c`: synthetic/numeric/trace tests.
- `Firmware/Tests/HostTools/j1_kalman.py`: safe trace dump và analysis.
- `Firmware/Tests/HostTools/test_j1_kalman.py`: offline protocol/analysis tests.
- `Readme/Experiments/J1_KALMAN_HARDWARE_PREPARATION.md`: báo cáo này.

Sửa:

- `Firmware/HardwareTests/J1/j1_bench_runtime.c`: sample cache, config/trace commands, estimator1ms, telemetry20ms/DWT.
- `Firmware/HardwareTests/J1/j1_smoke.h`: bench ESTIMATOR reason.
- `Firmware/Communication/command.c`: decode/validate command bench-only trong `#if J1_BENCH_ENABLED`.
- `Firmware/MDK-ARM/J1_Bench.uvprojx`: thêm wrapper source, strict floating point riêng bench.
- `Firmware/Tools/check_j1_project.py`: audit source isolation và floating-point flags.
- `Firmware/Tests/Unit/run_j1_tests.cmd`: link wrapper, strict native estimator tests, thêm scenarios.
- `Firmware/Tests/Integration/test_j1_runtime.c`: integration safety/trace/config gates, assert single hardware read.
- `Firmware/Tests/HostTools/j1_smoke.py`: CLI, version, extended snapshot.
- `Firmware/Tests/HostTools/j1_sysid.py`: mở rộng acquisition step hiện có, config/dump trước/sau chạy, giữ raw20ms semantics.
- `Firmware/Tests/HostTools/test_j1_host.py`: cập nhật magic version cho fixture tương ứng.

Build sinh/cập nhật artifact ở `Firmware/MDK-ARM/J1_Bench/`, `Firmware/MDK-ARM/Firmware/` và log/test binaries dưới build; production HEX byte-identical. Không thay đổi Algorithm, production project settings, `robot_config.h`, RTOS architecture hoặc production UART wire format.

## 10. Việc chưa được kiểm chứng

Chưa có hardware CSV/trace; chưa thể chọn Sa, đo ripple/delay motor thật, so sánh absolute velocity accuracy, chứng minh PWM duty/fault driver thực, electrical PB7 interlock hoặc stack/timing/IRQ latency/WCET/overrun thực tế. Cần người dùng tự nạp, thực hiện từng phép đo, giữ nguồn motor cutoff và giám sát. Chỉ sau kết quả hardware mới chọn tuning hoặc chuyển sang PI/cascade theo yêu cầu riêng.

## 11. Bổ sung audit Host trace lifecycle — 2026-11-30

### Bằng chứng thực tế mới và giới hạn kết luận

User báo terminal đạt CAL_DONE nhưng phải Ctrl+C để thoát. Audit read-only dữ liệu hiện có:

- `build/j1_kf_forward.trace.json`: declared1000, received616, complete=false; CSV616rows,index0..615.
- `build/j1_kf_reverse.trace.json`: declared1000, received96, complete=false; CSV96rows,index0..95.
- Cả hai `.step.json` cũ có complete=true/aborted=false. Trong Host cũ, complete chỉ phản ánh motor CAL_DONE, không phản ánh trace hoặc serial close.
- Trace metadata cũ không lưu exception/phase/elapsed, nên không thể phân biệt chắc Ctrl+C, timeout, NACK hoặc lỗi transport chỉ từ các file này. Không sửa/ghi đè các dữ liệu thực tế này.

Source J1B9 đã gọi dump ngay sau CAL_DONE. Host không chờ END frame; protocol đọc metadata0x6A và từng sample0x69 theo declared count. Nhận616/96 mẫu chứng minh dump đã bắt đầu và có tiến độ; chưa đủ chứng minh driver COM bị treo. 1000request/reply qua UART115200 chia sẻ bandwidth với telemetry cần thời gian sau khi motor đã dừng. Host cũ không báo tiến độ và không có deadline toàn transfer. Khi Ctrl+C trong dump, finally ghi partial trace, run_step vẫn ghi motor complete=true, sau đó main finally in Next SEQ trước khi outer except in STOP requested by Ctrl+C. Thứ tự này phù hợp với unwind do interrupt; không chứng minh trace đã hoàn tất hoặc serial đã đóng trước đó.

### Thay đổi Host, không sửa MCU/Kalman

- `j1_smoke.py`: request có optional absolute deadline/poll để giữ retry cùng bytes/SEQ trong khoảng hữu hạn; main không return sớm bên trong serial context ở nhánh step. In closing trước khi thoát context; chỉ in Completed/Serial port closed sau khi context đã đóng thành công. CLI exit0 khi hoàn tất, exit1 khi failed/cancelled. Nếu close ném lỗi thì không báo đóng COM thành công.
- `j1_kalman.py`: dump báo metadata, declared count, tiến độ25/50/75/100%, verification; tổng transfer tối đa60s, no-progress2s. Telemetry không được tính là tiến độ trace. Mỗi request vẫn tối đa3attempt x100ms; serial read10ms/write100ms như hiện hữu. Không bổ sung/chờ END frame.
- Nhận đúng payload34B, index mong đợi, finite payload values. Frame CRC/SEQ được kiểm tra qua parser/request hiện có. Sau khi đóng trace CSV, đọc lại xác minh số dòng/index0..N-1; chỉ sau đó đặt complete=true. Cửa sổ bounded1000samples và truncated flag của MCU không thay đổi.
- Ctrl+C hoặc STOP+Enter trong transfer hủy transfer, giữ partial CSV/JSON, lưu error/phase/received/requested_index/elapsed/timeout, rồi STOP cleanup. Heartbeat vẫn chạy trong request; STOP/motor safety giữ nguyên.
- `j1_sysid.py`: phân biệt motor_complete, trace_requested, trace_complete, outcome, phase, error, cleanup_error. `.step.json complete` mới biểu thị session tổng thể, không chỉ motor; main bổ sung serial_closed sau khi thoát context. Motor hoàn tất nhưng transfer fail => motor_complete=true, trace_complete=false, complete=false. Fail trước dump vẫn có header-only trace CSV và JSON not_started nếu đã yêu cầu trace. Motor loop có deadline failure rõ ràng, cleanup không che mất nguyên nhân lỗi ban đầu.
- Chỉ tuyên bố `[FILE] CSV and JSON saved.` cho đường thành công; đường lỗi báo dữ liệu khả dụng/partial và complete=false.
- Thêm `Firmware/Tests/HostTools/test_j1_trace_transfer.py`.

Output đường thành công (mong đợi, không phải log motor thật của bản sửa):

```text
[STEP] Motor test completed successfully.
[TRACE] Reading metadata...
[TRACE] Receiving 1000 samples...
[TRACE] Received 250/1000 (25%)
[TRACE] Received 500/1000 (50%)
[TRACE] Received 750/1000 (75%)
[TRACE] Received 1000/1000 (100%)
[TRACE] Transfer verified.
[FILE] CSV and JSON saved.
Next normal SEQ=...; reconnect never starts a test. Reset MCU to re-arm after a test.
[SESSION] Closing serial port...
[SESSION] Completed. Serial port closed.
```

Không thay thuật toán, Sa/R, firmware, versionJ1B9, trace capacity, safety hoặc wire format để giải quyết lỗi này. Không cần nạp lại MCU cho bản sửa Host này. Hash HEX tại mục7 giữ nguyên.

### Kiểm thử bản sửa

38Python tests PASS, log `build/trace_transfer_host_regression.log`. Test mới: full1000samples/SEQwrap không END và tự exit/close, progress đúng, partial khi Ctrl+C/silent/index mismatch/disconnect/metadata lỗi, STOP trong transfer, total/no-progress timeout, close failure không được báo completed. Fake serial và file tạm, không mở COM11. Firmware/native không đổi trong bản sửa này nên không rebuild hoặc chạy motor. Chưa xác nhận đường full1000samples trên CP2102 thật sau sửa; OS/driver close bị block không được tái hiện. Deadline bảo vệ protocol waits; vẫn phụ thuộc serial driver thực thi read/write timeout của pyserial.

### Chạy lại

Giữ nguyên lệnh đo Kalman ở mục8, reset MCU trước phiên mới và dùng stem CSV mới để giữ nguyên các partial log cũ, ví dụ:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --step-response --pwm 15 --step-ms 2000 --kalman --kalman-sa 0.1 --kalman-trace --kalman-trace-window startup --travel-limit 25000 --position-limit 25000 --csv build/j1_kf_forward_retry.csv
```

Chỉ dùng count limits đã xác nhận phù hợp motor rời. Sau CAL_DONE, theo dõi `[TRACE]` đến verified rồi `[SESSION] Completed. Serial port closed.`; không cần Ctrl+C trên đường thành công. Nếu user hủy hoặc có lỗi, dùng JSON mới để phân biệt phase, motor_complete, trace_complete, serial_closed và error. Không đổi complete=false thành true bằng tay hoặc coi partial trace là full window.
