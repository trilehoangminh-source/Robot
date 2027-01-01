# J1B12 — Minimum Moving Velocity và Position Braking

Ngày 2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`, branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Kế thừa context `CONTEXT_CODEX_20261129_152728.md`, hướng dẫn AGENTS người dùng cung cấp, ba báo cáo J1B11 cascade/UART/final-approach và yêu cầu J1B12 đính kèm. Không tìm thấy AGENTS.md/Skill.md riêng trong repository.

Đã triển khai bench, regression và rebuild hai targets. **Chưa flash hoặc chạy J1B12 trên phần cứng.** Không commit/push/merge, không sửa production control, robot_config.h, Algorithm/pid hoặc Algorithm/kalman. Các kết quả tổng hợp bên dưới không phải thực nghiệm J1B12.

## 1. Bằng chứng kế thừa

Đã đọc toàn bộ CSV/JSON thuộc sáu bộ `build/j1b11_low_speed_{forward,reverse}_{015,020}*`, `build/j1b11_{forward,reverse}_020_stop*`. Hash và tóm tắt từng input tại [build/j1b12_input_audit.json](../../build/j1b12_input_audit.json). Dữ liệu gốc giữ nguyên.

- Forward0.15: motor_complete=true, không motor fault, nhưng session/trace incomplete; timeout request0x69 tại index837, SEQ73, sau33.672s. Đây không phải total timeout60s hoặc NO_COUNTS. Chưa đủ byte UART capture để kết luận duy nhất nguyên nhân mất reply.
- Reverse0.15: session và1000trace complete; velocity settling chưa đạt theo analysis.
- Hai phép±0.2: motor/session complete, không fault. Forward settling=null; Reverse settling1.56s theo metric hiện hành. Không diễn giải thành cả hai chiều đã đạt đầy đủ low-speed settling criteria.
- Stop Forward: trace count−474→PWM-off−487→cuối−487; Reverse+475→PWM-off+488→cuối+487. Mỗi chiều13count từ đầu giảm reference đến off; net13/12count, tương ứng0.010971310812/0.010127363826rad.
- Trace stop bắt đầu ở tick giảm reference đầu tiên, magnitude0.198rad/s, không phải trước ramp tại đúng0.2. Chỉ một session mỗi chiều; không dùng làm stopping-distance bound thống kê. Không chạy khảo sát thêm dưới0.15.

## 2. State machine và reference generator

Giữ IDs cũ; thêm `J1_POSITION_BRAKING=25`. Trình tự:

```text
ARM chủ động → BASELINE(21) → MOVING(22) → BRAKING(25) → SETTLE(23) → DONE(24)
                               ↓             ↓             ↓
                          STOP / fault → disable ngay, không restart
zero target: BASELINE → SETTLE → DONE, không motor enable
```

CPR7445/sign−1, outer P2.0 mặc định mỗi10ms, inner PI0.18032/2.47229, KF Sa0.1/R5.93538762e−8, reference limiter/KF/PI mỗi1ms giữ nguyên. PWM≤15%, velocity reference≤0.6, acceleration reference≤2rad/s², final tolerance0.01, arrival speed≤0.05, stall150ms. Không floor estimate hoặc vận tốc thực.

Trong MOVING:

```text
direction = sign(target)                         # cố định trong phiên
omega_p = Kp_position * (target - theta_hat)      # update10ms, giữ giữa các tick
omega_move = direction * clamp(abs(omega_p), omega_min, omega_max)
omega_command = rate_limit(omega_move, accel * 0.001)
```

Default omega_min0.2, omega_max0.6. Minimum áp dụng cho requested moving reference, nên omega_command vẫn có thể nhỏ hơn0.2 lúc ramp-up; điều này cần thiết để giữ acceleration limit. Không áp dụng floor trong baseline/zero/BRAKING/SETTLE/STOP/FAULT. Nếu vượt target, điều kiện braking bắt ngay, không đổi direction để sửa vị trí.

BRAKING latch không quay về MOVING; mỗi1ms ramp omega_command→0 bằng limiter hiện có, không floor. Khi reference đúng0, disable PI/PWM và reset integral/reference như lifecycle cũ. `arrival_candidate` tại off chỉ true nếu raw/KF/speed đang thỏa predicate; không được dùng flag này để bỏ final check. SETTLE ít nhất1000ms và raw quiet150ms; kiểm lại initialized/valid KF, raw/KF position và speed. Không đạt→POSITION_FINAL16; chưa ổn định sau3000ms→NOT_STOPPED12. Không tự corrective move/active holding.

Motion timeout tính từ bắt đầu MOVING và bao gồm BRAKING, không reset khi đổi pha. Session ceiling30500ms, heartbeat500ms, STOP/Ctrl+C/PB7/link/timing/raw/estimator/stall/overflow/travel/position guards giữ. Emergency stop disable ngay, không ramp. PI có thể tạo counter-torque theo feedback trong braking; direction/reference không được tự đảo để sửa sai số. Không tuyên bố có thể ngăn mọi dịch chuyển cơ khí ngược một count.

## 3. Braking envelope và giả định

Kiểm tra mỗi Control tick1ms, trước khi tạo moving command tiếp theo:

```text
s = max(abs(omega_command_previous), abs(omega_hat))
d_brake = d_anchor
        + max(0, s²/(2*accel_reference) - 0.01)
        + (0.060 + 0.001) * max(0, s - 0.2)
remaining = min(direction*(target-theta_hat), direction*(target-theta_raw))
if remaining <= d_brake: latch BRAKING
```

`d_anchor` mặc định0.012rad. 0.01rad là reference-ramp distance0.2²/(2×2) tại điều kiện đo cũ. Phần tăng theo s² mô tả quãng đường reference ramp; phần0.060s dùng nominal inner closed-loop lag, thêm1ms scheduling trên phần tốc độ vượt anchor. Baseline empiric đã bao gồm first deceleration tick và residual quan sát được; không cộng chồng toàn bộ nominal lag vào anchor tại0.2.

Với accel2: s≤0.2→0.012rad; s0.4→0.0542; s0.6→0.1164. Dùng max cả reference/estimate để không áp dụng cố định0.012 ở tốc độ cao. Nếu giảm accel xuống0.1, s0.2→0.202rad, thay vì giữ anchor không tương thích ramp chậm. Khi reference sắp tăng ở tick kế tiếp, scheduling allowance chỉ là mô hình danh định; không phải chứng minh bound của tick/động cơ.

**Đây là heuristic thử nghiệm có thể sai theo cả hai hướng**, không phải proof physical deceleration. Acceleration reference không bảo đảm khả năng hãm vật lý. Nominal60ms chưa phải identification của inner closed-loop tại mọi tốc độ/tải; stopping traces chỉ ở±0.2, không bao phủ nguồn/nhiệt/tải/ma sát/covariance/latency worst case. Envelope lớn có thể dừng thiếu, nhỏ có thể vượt; final tolerance và mọi guards vẫn quyết định thành công.

Config Host và MCU cùng reject: min velocity<0.2 hoặc>max, max>0.6; anchor ngoài[0.012,0.1]rad; nonfinite; target nonzero magnitude≤anchor+1count. Zero được chấp nhận và không enable. Target ngắn hơn threshold động do vận tốc/accel vẫn có thể latch braking sớm và final fault an toàn; không tự tăng target/budget hoặc chạy thêm. Các bound target≤1rad, timeout≤10000ms và hai raw budgets độc lập giữ nguyên.

## 4. Diagnostics và dữ liệu

Không tăng kích thước1000-record trace56B hoặc hai online frames112/80B. Production protocol giữ nguyên. Bench probe đổi thành **J1B12** để Host/firmware khác version không ARM nhầm.

- Position ARM0x6C payload tăng45→53B: giữ layout cũ, append min_velocity(float), brake_distance(float), đều validate MCU. Host khớp version trước START.
- Control flags thêm16=minimum active,32=BRAKING; record1ms cũ lưu được hai flag này. Online CSV thêm `minimum_velocity_active`, `braking_active`, `braking_threshold_reconstructed_rad`.
- Threshold online là Host reconstruction từ snapshot post-step, có thể lệch threshold pre-ramp của MCU trong cùng tick. **Giá trị threshold tại entry chính xác được latch trên MCU**, không dùng reconstruction làm bằng chứng timestamp1ms.
- Command bench0x6D(token)→0xB3/108B chỉ khi position terminal và PWM/requested0. Lưu flags, first fault reason/state/ms/count, KF storage/ref/requested/applied/P/I lúc fault, braking entry ms/count/remaining/threshold/estimated velocity, PWM-off ms/count, final observed ms/count, invalid cause và hai counters. First fault được latch, không bị fault thứ cấp ghi đè.
- External STOP/PB7 có PWM đã bị disable trước bước controller; field requested/applied của fault snapshot có thể là0, không phải tái dựng PWM trước ISR/STOP. Count được cập nhật từ sample của tick phát hiện, nếu sample hợp lệ; khi encoder failure, count là giá trị tin cậy cuối còn lưu, không giả thành raw sample mới.
- First fault position, PWM-off count và final observed count tách riêng. Analysis/session JSON lưu diagnostics; analysis thêm first fault, residual net counts/rad, braking duration, final observed error, giữ endpoint metric cũ có định nghĩa tại first terminal frame. Final observed snapshot là sau cleanup/trace, không phải ground truth tuyệt đối hoặc bảo đảm đứng yên mãi.

Estimator validity vẫn false/frozen khi FAULT; không ép true hoặc reset filter để làm đẹp số liệu. `estimator_invalid_count` từ J1B12 đếm genuine timing/sample/numerical failure; lifecycle FAULT invalidation chuyển sang counter riêng, cùng `invalid_cause`:0none,1timing,2sample,3numerical,4fault inhibition. Numerical/sample failure không bị lifecycle ghi đè cause. Do đó dữ liệu J1B11 và J1B12 phải đọc theo version. STOP/ABORT giữ lifecycle estimator hiện có.

Trace `approach` tiếp tục capture quanh final approach, bao gồm BRAKING; `stop` bắt đúng MOVING→BRAKING thay vì chờ reference0. Các trace bounded, không tự mở rộng heap/buffer. Ở tốc độ cao, approach window có thể bắt sau braking entry; diagnostics riêng giữ entry, còn stop window dành để bắt từ entry.

## 5. Trace transfer audit

1152008N1≈11520B/s. Velocity live frames120+56B mỗi20ms≈8800B/s, còn2720B/s cho trace50B payload/58B frame;1000replies tối thiểu≈21.3s nếu chia bandwidth lý tưởng, thực tế các file cũ≈39.7s. Position live120+88=10400B/s, còn1120B/s; trace58B payload/66B frame có lower bound≈58.9s chưa overhead. Cả hai stream cùng trace có thể gây chậm reply/queue pressure; đây là rủi ro từ source/bandwidth, không chứng minh duy nhất nguyên nhân timeout index837.

Trước đây chỉ position pause online khi safe metadata request được chấp nhận. J1B12 **tất cả trace modes** pause online từ thời điểm đó đến reset; motor đã terminal/off và MCU vẫn chạy Control/KF/raw/STOP/heartbeat/Comm. Không pause trong motion hoặc trước safe acceptance. Trace sequence/CRC/index verification, finite3×100ms requests, no-progress2s và total limits **60s Kalman/velocity,180s position giữ nguyên**. Không thêm retry START hoặc timeout để che lỗi.

Regression runtime kiểm tra không phát snapshot timestamp mới sau metadata acceptance, kể cả velocity/Kalman; các frame đã queue trước acceptance vẫn hợp lệ. Host vẫn lưu partial trace complete=false và đóng COM khi timeout/STOP/Ctrl+C. Sau terminal, Host đọc diagnostics hữu hạn; diagnostics thất bại cũng không báo session complete giả. Nếu user cancel sớm hoặc link lỗi, metadata có thể ghi diagnostics_error và dữ liệu khả dụng vẫn được giữ.

## 6. File sửa/tạo

Source MCU sửa:

- `Firmware/HardwareTests/J1/j1_position.c`: floor/config/envelope/predicate reuse.
- `j1_velocity.c/.h`: state machine/braking, diagnostics, flags/config; `j1_smoke.h/.c`: append state và monitoring range.
- `j1_estimator.c/.h`: lifecycle cause/counter, approach/stop capture criteria; trace record array giữ nguyên.
- `Firmware/HardwareTests/J1/j1_bench_runtime.c`: J1B12 probe, diagnostic reply, safe trace pause mọi mode.
- `Firmware/Communication/command.c`: **bench-only** lengths/decode cho53B ARM và diagnostic query; production preprocessor branch không đổi.

Host/tests sửa:

- `Firmware/Tests/HostTools/j1_smoke.py`, `j1_sysid.py`, `j1_position.py`: CLI/config/version/state, streaming derived columns, collect diagnostics/session/analysis.
- `Firmware/Tests/Unit/test_j1_position.c`: policy/models/guards.
- `Firmware/Tests/Integration/test_j1_runtime.c`: J1B12 frames, diagnostic query và trace pause checks.
- `Firmware/Tests/HostTools/test_j1_position.py`, `test_j1_host.py`, `test_j1_trace_transfer.py`: config/diagnostics/analysis/fake probe fixtures.

Tạo báo cáo này, `build/j1b12_input_audit.json`, các logs `build/j1b12_full_native.log`, `j1b12_native.log`, `j1b12_python.log`, `j1b12_position_python.log` và hai Keil build logs. Không sửa các CSV/JSON thực nghiệm đã cung cấp hoặc tài liệu quản lý/context/README.

## 7. Regression và mô hình tổng hợp

- Native hiện hữu **18groups PASS**, MSVC `/W4 /WX`: `build/j1b12_full_native.log`.
- J1 core/KF/PI/address tests + **63 runtime scenarios PASS**, cùng position tests mở rộng: `build/j1b12_native.log`.
- Position tests gồm40 tổ hợp10 fault/STOP cases trong4 pha thật của plant: baseline/moving/braking/settle. PB7 qua same stop API ở unit, cộng runtime PB7 scenario hiện có; không coi đây là test pad điện thật. Có timing, encoder, numerical covariance failure, heartbeat/link, travel/position/overflow; latched reason, no restart; NO_COUNTS trong moving/braking; timeout cả braking; noisy settle NOT_STOPPED; final drift; reject short config; valid short/zero targets; max/floor/acceleration checks; braking high speed/estimated overspeed/slow-accel; không floor hoặc reference reversal trong braking.
- Python **50tests PASS**: `build/j1b12_python.log`, gồm6 position tests với first-fault/final-observed analysis và lỗi diagnostic reply sau khi trace hoàn tất. `build/j1b12_position_python.log` là lượt kiểm tra riêng5tests trước khi thêm case diagnostic failure cuối. Fake serial/temp artifacts, không mở COM thật.
- Project/UART audits PASS:71bench/66production sources, timer/IRQ/RTOS/isolation và DMA address checks.

Synthetic first-order plant + quantized encoder, không ma sát/deadzone/load:

| K | tau(s) | Target(rad) | Final raw(rad) | Final KF(rad) | DONE(ms) |
|---:|---:|---:|---:|---:|---:|
|6.741397|0.07293653|+0.5|0.50721216|0.50721228|3186|
|6.777220148|0.075084654|+0.5|0.50890005|0.50889993|3194|
|6.705574444|0.070788410|−0.5|−0.50805610|−0.50805622|3190|
|6.741397|0.07293653|0|0|0|1650|
|6.741397|0.07293653|+0.02|0.02785025|0.02785025|1878|
|6.741397|0.07293653|−0.02|−0.02785025|−0.02785025|1878|

Zero enables0; other cases enable once, no rearm/restart. Các case đạt final tolerance nhưng có overshoot, một case sai số gần0.009rad; **không có cơ sở tuyên bố margin rộng hoặc hiệu năng hardware được cải thiện** từ mô hình này. Không tự gán kết quả hardware mới.

Commands kiểm tra:

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python -m unittest discover -s Firmware/Tests/HostTools -p 'test_*.py' -v
python Firmware/Tools/check_uart_project.py
python Firmware/Tools/check_j1_project.py
```

## 8. Keil AC6.24, RAM/linker/stack

Cả hai full rebuild **0errors/0warnings**. Logs `Firmware/MDK-ARM/J1_Bench_j1b12_rebuild.log`, `Firmware_j1b12_rebuild.log`. Trong sandbox lần đầu Keil không truy cập được installed device pack; chạy build ngoài sandbox bằng toolchain đã cài thành công, không sửa project/device/compiler hoặc flash settings để né lỗi.

| Target | Code | RO | RW | ZI | RAM RW+ZI |
|---|---:|---:|---:|---:|---:|
|J1_Bench|70188|696|16|102600|102616|
|Production|50334|654|16|44976|44992|

Bench RAM tăng184B so với J1B11 102432B. RW_IRAM1 base0x20000000,size0x18870=100464B; RW_IRAM2 base0x2001C000,size0x868=2152B. Tổng102616B regular SRAM, không CCM. Trace1000×56=56000B, estimator object56160B tại0x20000ED8, velocity context312B tại0x200180F8.

TX DMA256B tại0x2000F998 (SRAM1); RX DMA256B tại0x2001C484 (SRAM2), cả hai trong[0x20000000,0x20020000). Existing DMA guard cho phép SRAM1/SRAM2 và từ chối CCM/Flash/peripheral/end/overflow; audit map và native address test PASS.

FreeRTOS heap32768B tại0x2000FA98 giữ nguyên. Không task mới, không tăng heap/task stacks, không dynamic trace allocation. Control stack4096B bench-only; Comm/Robot/Telemetry giữ2048B. Static linker callgraph maximum **2272B+Unknown**, tăng so với2072B trước đây; không phải upper bound do ISR/FPU/function pointers/unknowns. Chưa đo task high-water, heap minimum remaining hoặc WCET trên hardware, không suy stack safety chỉ từ callgraph.

HEX paths/hash:

- `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`: SHA256 `D8C9483CCF0E1DD5AB558623DA9F94D0FA92ADE27DBADE6BB53EC2C55A4DAC22`.
- `Firmware/MDK-ARM/Firmware/Firmware.hex`: SHA256 `9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B`, **byte-identical trước/sau**.

## 9. CLI phần cứng — người dùng chủ động thực hiện

Chỉ motor rời được gá chắc, trục tự do, có giám sát/cutoff. User tự nạp đúng J1_Bench qua Keil/ST-Link SWD, CP2102 COM11 USART1 DMA1152008N1. Không STM32CubeProgrammer/HEX manual flow. Reset MCU mỗi phiên, Host/firmware cùng J1B12. Có thể kiểm tra không motion trước bằng:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --ping-only
```

Lệnh từ root, +0.5rad/Kp2/min0.2/anchor0.012, approach trace:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --position-control --target-position 0.5 --position-kp 2.0 --min-moving-velocity 0.2 --braking-distance 0.012 --kp 0.18032 --ki 2.47229 --velocity-limit 0.6 --accel-limit 2.0 --pwm-limit 15 --position-tolerance 0.01 --arrival-velocity 0.05 --position-timeout-ms 10000 --position-trace --position-trace-window approach --travel-limit 25000 --position-limit 25000 --csv build/j1b12_forward_p05_kp2_approach.csv
python Firmware/Tests/HostTools/j1_position.py build/j1b12_forward_p05_kp2_approach.csv
```

Chỉ sau khi người dùng xác nhận motor rời và raw budgets25000counts phù hợp bàn thử; các limits không tự tăng/default vẫn256. Gõ đúng `ARM START POSITION J1` để bắt đầu; STOP+Enter/Ctrl+C vẫn hoạt động. Reconnect không ARM lại. Đợi terminal/session complete và COM đóng, kể cả sau motor DONE còn trace/diagnostics; fault session có thể có trace complete nhưng motor complete=false.

Để thu stop window ở phiên riêng sau reset, đổi `--position-trace-window stop` và output `build/j1b12_forward_p05_kp2_stop.csv`. Reverse đổi target thành−0.5 và dùng tên file riêng; không tự loop hai chiều. Analysis xuất `.position.json`, `.position.analysis.csv`, `.position.png`, session có thêm `.position.session.json` chứa MCU diagnostics.

Tuning anchor bằng `--braking-distance`, ví dụ tăng0.012→0.014 để bắt đầu braking sớm hơn, **không đổi tolerance/gains/floor**. Đây chỉ là cách chỉnh, không phải giá trị được chọn từ hardware J1B12. Đổi từng tham số, đối chiếu entry speed/remaining, PWM-off/final raw counts, residual và fault; giữ riêng hai chiều và nhiều lần lặp. Không tự giảm anchor dưới0.012 trong version này; không coi khoảng[0.012,0.1] là vùng bảo đảm đạt vị trí. Dừng thiếu/vượt sẽ final fault và không tự sửa.

## 10. Còn cần hardware validation

Chưa kiểm chứng J1B12 final approach/arrival repeatability, high-speed envelope, response dưới ma sát/nguồn/nhiệt/tải khác, mức tối thiểu0.2 ở mọi điều kiện, độ tin cậy trace sau pause trong UART thật, task stack/heap/WCET và residual mechanical motion bằng reference độc lập. Không có cảm biến dòng/nhiệt mới hoặc suy luận bảo vệ từ software PWM. Giữ các giới hạn và giám sát hiện hành; chưa đưa bench policy vào production.
