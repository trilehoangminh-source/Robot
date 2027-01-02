# J1B11 — Audit final approach và arrival trên phần cứng

Ngày 2026-11-30, Asia/Saigon. Root `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`, branch `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Audit source hiện hành và dữ liệu người dùng cung cấp; không flash, mở COM, chạy motor hoặc sửa controller. Working tree có nhiều thay đổi kế thừa chưa commit.

## 1. Kết luận riêng từng phép đo

| Phép đo | Fault đầu tiên | Kết luận từ dữ liệu và source |
|---|---|---|
| Forward +0.5, Kp=2 | Không, POSITION_DONE=24 | Đạt policy hiện hành; sai số tại DONE 0.008822854429 rad. |
| Reverse −0.5, Kp=2 | **J1_NO_COUNTS=6**, state J1_FAULT=7 | Final approach dừng phát count trong khi PWM vẫn khác 0 và chưa vào tolerance; guard 150 ms cắt motor. Không phải lỗi estimator ban đầu. |
| Forward +0.5, Kp=3 | **J1_POSITION_FINAL=16**, state J1_FAULT=7 | Candidate hợp lệ tại 10597 ms, disable đúng policy. Một count lùi sau PWM-off làm vị trí ra ngoài tolerance; final check sau 1000 ms từ chối DONE đúng policy. |

`estimator_invalid_count=1` của cả hai phép thất bại là hệ quả của lifecycle FAULT trong source hiện hành. Không có bằng chứng cần đổi Kalman Sa/R. Nguyên nhân vật lý khiến Reverse không phát thêm count (ma sát/deadzone, cơ khí hoặc tín hiệu encoder) chưa thể phân biệt hoàn toàn bằng các file này.

## 2. Nguồn và mức độ kiểm chứng

Đã đọc hướng dẫn AGENTS do người dùng gửi; không có file AGENTS.md hoặc Skill.md trong cây dự án hiện tại. Context Codex mới nhất: `Readme/Context/CONTEXT_CODEX_20261129_152728.md`. Đối chiếu báo cáo `J1B11_CASCADE_POSITION_HARDWARE_BENCH.md`, source cascade, estimator, sampling/stop, runtime và Host analysis.

Đã đọc toàn bộ ba bộ dữ liệu sau trong `build/`, mỗi bộ gồm telemetry `.csv`, `.position.analysis.csv`, `.position.json`, `.position.session.json`, `.trace.csv`, `.trace.json`:

- `j1b11_p05_kp2_startup*`: 196 telemetry rows, 1000 trace rows, trace 24625–25624 ms.
- `j1b11_reverse_p05_kp2*`: 205 telemetry rows, 1000 trace rows, trace 14287–15286 ms.
- `j1b11_forward_p05_kp3*`: 225 telemetry rows, 1000 trace rows, trace 9893–10892 ms.

Không tìm thấy terminal log `.log`/`.txt` mang các tên session trên trong repository. Session JSON ghi fault, transfer verified và `serial_closed=true`; không có log terminal độc lập để kiểm tra thêm. Không giả định nội dung terminal.

Kiểm tra offline PASS cho cả ba bộ: telemetry liên tục 20 ms, trace liên tục 1 ms với index 0..999, tính lại raw position/error trên tất cả analysis rows, khớp final-error metric tại endpoint, không invalid trước fault, không missed ticks/pair drops và các estimate/innovation khi valid đều hữu hạn. Trace transfer complete=true là kết quả Host lưu trong metadata; audit offline xác nhận số dòng/index, không tái kiểm CRC frame UART gốc vì không có byte capture.

Artifacts audit mới:

- [Timeline CSV](../../build/j1b11_arrival_audit.timeline.csv): 38 hàng sự kiện, giữ các field telemetry và các sự kiện trace quan trọng; P tái dựng từ trace được gắn provenance, không suy P đang hoạt động khi PI bị inhibited.
- [Audit JSON](../../build/j1b11_arrival_audit.json): SHA256 inputs/source, phạm vi trace, endpoint, cuối CSV và kết quả kiểm tra.

Các dữ liệu gốc không bị sửa. Session không lưu firmware hash nên không thể chứng minh byte-for-byte firmware đã chạy giống source hiện hành; kết luận source dựa trên phiên J1B11 người dùng mô tả và sự phù hợp rất cụ thể giữa state/reason/timing thực nghiệm với source.

Quy ước: mọi timestamp dưới đây là MCU ms, không phải wall clock; PWM chuẩn hóa 1=100%. `c` là signed accumulated encoder count. `theta_raw=−2πc/7445`; một count tương đương **0.000843946986 rad**, tolerance 0.01 rad tương đương 11.8491 counts. Raw timer uint32 wrap trong Forward (`4294966715` tại c=−581) là biểu diễn hợp lệ; không phải counter fault.

## 3. Reverse −0.5 rad, Kp=2

### Timeline quan sát được

| MCU ms | State/reason | c | Raw theta (rad) | KF theta (rad) | KF omega (rad/s) | PWM requested=applied | Sự kiện |
|---|---|---:|---:|---:|---:|---:|---|
| 14937 | MOVING/0 | 0 | 0 | 0 | 0 | −0.000365585 | Bắt đầu moving, trace 1 ms |
| 16987 | MOVING/0 | 578 | −0.487801358 | −0.487801611 | −0.000029872 | −0.026538663 | Count chưa đổi tại snapshot |
| 17007 | MOVING/0 | 579 | −0.488645305 | −0.488796741 | −0.043004703 | −0.017790452 | Snapshot đầu ghi count tiến cuối cùng trước fault |
| 17027 | MOVING/0 | 579 | −0.488645305 | −0.488639057 | +0.002455844 | −0.026874259 | Estimate vận tốc hội tụ về gần 0 |
| 17127 | MOVING/0 | 579 | −0.488645305 | −0.488645375 | −0.000010794 | **−0.032062970** | Snapshot cuối trước fault; valid, candidate=0 |
| 17147 | FAULT/**6** | 579 | −0.488645305 | −0.488645256* | +0.000010406* | 0 | Snapshot fault đầu, invalid_count=1 |
| 17167 | FAULT/6 | 579 | −0.488645305 | Như trên* | Như trên* | 0 | Raw vẫn 579 |
| 17187 | FAULT/6 | 578 | −0.487801358 | Như trên* | Như trên* | 0 | Raw lùi 1 count sau disable |
| 18367 | FAULT/6 | 578 | −0.487801358 | Như trên* | Như trên* | 0 | Cuối telemetry CSV |

`*` Filter storage sau fault đã invalid/frozen; không dùng làm estimate hiện thời hợp lệ.

Startup trace đã đầy tại 15286 ms, **không chứa final approach/fault**. Vì vậy không có timestamp 1 ms độc lập cho last motion hoặc PWM-off. Last count transition trước fault nằm trong **(16987,17007] ms**; PWM-off/fault nằm trong **(17127,17147] ms** theo telemetry. Source yêu cầu đúng 150 ms kể từ `last_motion` (mỗi nonzero delta cập nhật lại), nên đây là stall guard chứ không phải suy luận từ riêng một snapshot delta=0. Không trình bày một timestamp chính xác giả cho Reverse.

Tại 17127 ms:

| Field | Giá trị |
|---|---:|
| Raw signed position error target−theta_raw | −0.011354695385 rad |
| KF position_error | −0.011354625225 rad |
| Outer P held output | −0.022709250450 rad/s |
| Outer output sau clamp / reference sau limiter | −0.022709250450 / −0.022709250450 rad/s |
| PI P / I | −0.004092985764 / −0.027969982475 |
| Requested / applied software PWM | −0.032062970102 / −0.032062970102 (−3.2063%) |
| Estimator status / valid / initialized | 5635 / true / true |
| Arrival candidate / outer updates | false / 220; đến fault là 221 |
| Driver status / PWM saturation | 0 (BSP_OK) / false |

Outer updates ở hàng 17127 phải đọc trực tiếp CSV/timeline nếu cần đối chiếu từng tick; counter cuối 221 bao gồm update kế tiếp trước fault. Stall guard hoạt động với **bất kỳ applied PWM khác 0**, không có điều kiện minimum reference/minimum duty. Khi c=579, cả raw và KF đều ngoài tolerance: candidate chưa từng bật. Với CPR đã dùng, muốn vào vùng raw tolerance ở chiều này cần ít nhất c=581, tức thêm 2 counts.

Ở reference 0.02270925 rad/s, encoder lý tưởng chuyển một count mỗi khoảng 37.16 ms, khoảng 4.04 counts/150 ms. Quan sát không thêm count đủ 150 ms trong khi I đang tăng độ lớn và PWM từ khoảng −2.69% lên −3.21% phù hợp hành vi ma sát tĩnh/deadzone vùng thấp; không phải PWM saturation. Inner-loop validation tại ±0.4..0.7 rad/s trước đây chưa chứng minh tracking tại khoảng 0.023 rad/s. Dữ liệu này chưa xác nhận ngưỡng breakaway hoặc loại trừ mất xung encoder/nguồn/driver; chỉ có applied **software** PWM, không đo điện áp/dòng/shaft độc lập. Không có ENCODER=5, TIMING=9, ESTIMATOR=14 hoặc PI=15 ban đầu.

**Phân biệt endpoint với coast:** analysis chọn frame terminal đầu tại 17147 ms nên báo abs error 0.011354695385. Sau đó c=579→578, path 579→580 và sai số raw cuối CSV là **0.012198642371 rad**. `position_error` và KF storage không cập nhật theo raw sau FAULT; không được lấy chúng làm vị trí mới sau coast. Báo cáo cũ không sai với định nghĩa endpoint của nó, nhưng chưa thể hiện đầy đủ endpoint sau dừng.

## 4. Forward +0.5 rad, Kp=3

### Timeline có trace 1 ms ở thời điểm arrival

| MCU ms | State/reason | c | Raw theta | KF theta | KF omega | Requested/applied PWM | Sự kiện |
|---|---|---:|---:|---:|---:|---:|---|
| 9893 | MOVING/0 | −474 | +0.400030871 | +0.400230497 | +0.378402770 | +0.037386391 | Approach trace bắt đầu |
| 10587 | MOVING/0 | −581 | +0.490333199 | +0.489777207 | +0.036293853 | +0.021521851 | Count tiến cuối trước PWM-off; KF position còn ngoài tolerance |
| 10589 | MOVING/0 | −581 | +0.490333199 | +0.490081310 | +0.066709705 | +0.015737612 | Cả hai position vào tolerance; speed chưa đạt ≤0.05 |
| 10596 | MOVING/0 | −581 | +0.490333199 | +0.490475953 | +0.053363152 | +0.017492685 | Tick cuối còn enable; speed vẫn cao hơn threshold |
| **10597** | **SETTLE/0** | −581 | **+0.490333199** | **+0.490480453** | **+0.046387240** | **0** | Candidate hợp lệ; disable và reset PI |
| 10621 | SETTLE/0 | −580 | +0.489489252 | +0.490116984 | −0.031419434 | 0 | Encoder lùi 1 count, raw ra ngoài tolerance |
| 10892 | SETTLE/0 | −580 | +0.489489252 | +0.489489198 | −0.000011404 | 0 | Trace đầy; KF vẫn valid |
| 11588 | SETTLE/0 | −580 | +0.489489252 | +0.489489198 | +0.000014036 | 0 | Snapshot cuối trước fault, estimator valid |
| **11597**† | **FAULT/16** | −580 | +0.489489252 | Không có sample được lưu ở tick này | — | 0 | Đủ 1000 ms settle; final predicate false |
| 11608 | FAULT/**16** | −580 | +0.489489252 | +0.489489317* | +0.000005556* | 0 | Snapshot fault đầu; invalid_count=1 |
| 12828 | FAULT/16 | −580 | +0.489489252 | Như trên* | Như trên* | 0 | Cuối telemetry CSV |

† 11597 ms **suy ra từ source + trace**: entered=10597, settle check đầu tiên ở entered+1000, count đã quiet từ10621, không missed tick; không phải timestamp fault trực tiếp trong trace (trace kết thúc10892). Biên quan sát telemetry là (11588,11608].

Tại 10596 ms: outer held output và limiter reference cùng +0.030171096325 rad/s, outer_updates=160. PI P tái dựng = **−0.004181991452**, I=+0.021674677730, requested/applied=+0.017492685467. Sai khác float32 ở tổng P+I là bình thường.

Tại candidate 10597 ms:

- Raw error=**+0.009666801414 rad**; KF error=**+0.009519547224 rad**; abs omega=0.046387240291≤0.05. Cả ba điều kiện đúng, estimator initialized/valid (status5891), candidate chuyển true.
- Raw margin còn **0.000333198586 rad = 0.39481 count**. Như vậy một count lùi đủ làm mất arrival, dù tolerance được giữ nguyên0.01.
- `outer_request=+0.030171096325` là held output của lần update trước, **không phải** 3×error hiện tại và không còn đi vào actuator. Reference/P/I/requested/applied đều reset0, flags6=INHIBITED|ANTI_WINDUP, PI_VALID=false. Không tái dựng một P đang hoạt động từ omega sau reset.
- 10621 ms, accumulated −581→−580 tức **+1 encoder count**, tương ứng **−1 physical-direction count / −0.000843946986 rad**. Raw final error=**+0.010510748400 rad**, vượt tolerance **0.000510748400 rad**.
- Sau count này không còn count mới trong phần còn lại của telemetry; raw quiet đến final check khoảng976 ms, vượt yêu cầu150 ms. Stability check thành công nhưng position check thất bại. Final reason là POSITION_FINAL, **không phải NOT_STOPPED**.
- PI/PWM giữ0, không tự chạy lại để sửa drift. Stall check chỉ ở moving; không tạo NO_COUNTS trong settle.

Đây là hành vi đúng theo policy disable tại biên tolerance, không phải lỗi reset Kalman hay bug bỏ qua drift. Một count đổi dấu có thể do chuyển động cơ khí, backlash/relaxation hoặc nhiễu count; encoder cùng nguồn không đủ chứng minh chuyển động shaft độc lập hay nguyên nhân vật lý cụ thể. Root cause ở mức policy đã rõ: **biên arrival nhỏ hơn residual count quan sát được**. Tăng Kp không tự bảo đảm margin sau disable.

`time_to_enter_tolerance=1.6 s` trong JSON là metric20ms: 10608−9008. Trace cho thấy hai position vào tolerance10589, nhưng speed chỉ đạt10597. Do đó metric này không phải timestamp candidate hoặc confirmation DONE.

## 5. Estimator invalid: nguyên nhân và lifecycle

Chuỗi thực thi theo source:

1. Mỗi tick, raw sample → `j1_estimator_step` → tính controller/arrival/stall/final checks.
2. Hai fault đang xét phát sinh **sau estimator update**: NO_COUNTS tại stall check hoặc POSITION_FINAL tại settle check. `fault()` disable PWM và reset PI/reference; không reset Kalman position, velocity hay covariance.
3. Tick kế tiếp, `j1_estimator_step` thấy `t->state==J1_FAULT`, gọi `invalidate()`. Hàm tăng invalid_count chỉ khi valid đang true rồi giữ false. Không còn gọi `kalman_update` khi valid=false.
4. Caller nhận false, thử báo ESTIMATOR nhưng `j1_smoke_stop` giữ reason/state terminal đã off. Vì vậy reason6/16 vẫn là nguyên nhân ban đầu. `position_error` cũng giữ giá trị cũ vì nhánh !active/!ok quay ra trước khi cập nhật.
5. Host analysis chỉ dùng estimate nếu `(estimator_status & 3)==3`, nên endpoint invalid trả `final_estimated_error_rad=null`. Đây là chủ ý mask invalid storage, không phải lỗi thiếu frame hoặc sentinel được tính như numerical divergence.

Hai bộ đều valid trong moving/settle trước fault, invalid_count0, missed_ticks0; không có NaN/Inf trong estimate/innovation hợp lệ. Max abs innovation ở telemetry moving: Reverse0.000658035278 rad, ForwardKp3 0.000681281090 rad; không có innovation gate trong đường này. Innovation cuối trước invalid khoảng5.96e−8rad, filter values hữu hạn. Forward vẫn valid suốt nhiều trăm ms sau disable; disable tự nó không clear validity.

Covariance không có trong CSV/trace nên không audit trực tiếp từng P matrix trên phần cứng. Tuy nhiên numerical/covariance failure khi active sẽ trả false và tạo ESTIMATOR14 (hoặc TIMING9 nếu missed), không phù hợp reason6/16 đang có. Kết luận phù hợp source: **không có bằng chứng numerical failure ban đầu; invalid counter đang gộp fault-lifecycle invalidation với estimator failure**. Không đổi Kalman để làm counter biến mất.

## 6. Đối chứng Forward Kp=2 thành công

Moving bắt đầu25275 ms theo startup trace; telemetry moving đầu25285. Candidate snapshot27505 tại c=−581, raw theta0.490333198586, KF theta0.490364223719, omega−0.000895138714, valid. Sau off, c=−582 (thêm một count theo chiều target), final theta0.491177145571, error0.008822854429. DONE snapshot28505, invalid_count0, missed0. Trace transfer1000/1000 complete, serial_closed=true.

Phép thành công cũng disable rất gần biên tolerance; residual lần này đi vào vùng an toàn hơn. Một lần thành công không chứng minh repeatability hoặc margin đủ cho chiều ngược hay các lần khác.

## 7. Source locations

| Nội dung | Source từ root |
|---|---|
| Enum state/reason chính xác | `Firmware/HardwareTests/J1/j1_smoke.h:10` và `:12` |
| Preserve original terminal fault, disable | `Firmware/HardwareTests/J1/j1_smoke.c:19` |
| Outer P held mỗi10ticks | `Firmware/HardwareTests/J1/j1_position.c:24`; `j1_velocity.c:137` |
| Raw/KF/speed arrival predicate | `Firmware/HardwareTests/J1/j1_position.c:31` |
| Tick order, sample/estimator, error update | `Firmware/HardwareTests/J1/j1_velocity.c:87`–`:97` |
| Candidate disable/reset/settle | `Firmware/HardwareTests/J1/j1_velocity.c:130`–`:145` |
| PI compute, requested/applied, inhibition | `Firmware/HardwareTests/J1/j1_velocity.c:23`, `:148`–`:167` |
| Stall: applied!=0 và no-count150ms | `Firmware/HardwareTests/J1/j1_velocity.c:167` |
| Settle1000ms + quiet150ms; final fault | `Firmware/HardwareTests/J1/j1_velocity.c:170`–`:174` |
| Reset chỉ PI/reference | `Firmware/HardwareTests/J1/j1_velocity.c:44` và `:66` |
| FAULT invalidation/count/filter freeze | `Firmware/HardwareTests/J1/j1_estimator.c:20`–`:55` |
| KF numeric/covariance checks | `Firmware/Algorithm/kalman.c:3`, `:11`, `:46` |
| Bounded trace windows/capacity | `Firmware/HardwareTests/J1/j1_estimator.c:57`–`:77` |
| Telemetry sau controller step,20ms | `Firmware/HardwareTests/J1/j1_bench_runtime.c:192`–`:209` |
| Analysis validity mask/first terminal | `Firmware/Tests/HostTools/j1_position.py:62`–`:76` |
| Tolerance-entry metric và residual metrics | `Firmware/Tests/HostTools/j1_position.py:69`, `:80`, `:91`–`:95` |

## 8. Phương án đề xuất — chưa triển khai

Ưu tiên chẩn đoán trước, sau đó thống nhất policy trước khi tuning Kp tiếp.

| Phương án | Lợi ích | Hạn chế / ảnh hưởng safety |
|---|---|---|
| Tách `estimator_health` khỏi `controller_fault_inhibited`; ghi first_fault timestamp/state/last_motion/pre-disable PI/PWM/estimate và validity cause | Tránh hiểu nhầm invalid=Kalman hỏng; giữ nguyên estimator algorithm/gains và cắt PWM | Thay telemetry/metadata bench cần regression/compatibility; không cho estimator diagnostic hợp lệ trở thành quyền re-enable motor |
| Ghi riêng endpoint-at-fault và raw endpoint-after-settle; ghi age/valid của estimate | Thấy rõ coast của Reverse; giữ metric cũ có tên rõ ràng | Không được coi frozen estimate là estimate sau coast; dữ liệu raw vẫn cần marker ổn định |
| Trace vòng/pretrigger hoặc fault snapshot nhỏ có giới hạn thay vì chỉ startup1000 | Bắt được 150ms final stall và fault tick; không tăng buffer vô hạn | Cần thiết kế capture/freeze/off-by-one/CRC; ưu tiên tái sử dụng capacity hiện tại để tránh tái phát vấn đề RAM/DMA |
| Candidate dùng tolerance nội chặt hơn, final vẫn0.01; margin cấu hình bench được kiểm chứng | Có khoảng đệm cho count lùi; không nới tiêu chí thành công hoặc bỏ final check | Margin1count là ví dụ để thử, không là giá trị đã validated. Làm nhỏ vận tốc P gần target hơn, có thể làm Reverse stall sớm hơn; không triển khai riêng lẻ mà bỏ qua low-speed |
| Candidate yêu cầu dwell vị trí/vận tốc phù hợp trong vùng margin | Giảm tắt do crossing nhất thời/velocity estimate transient | Tăng thời gian còn enable, không bảo đảm hết drift khi disable, vẫn chịu stall/PWM/time/travel guards |
| Khảo sát có giám sát vùng vận tốc thấp hai chiều và breakaway/deadzone | Xác nhận khả năng inner PI tại0.02..0.03rad/s, phân biệt cơ khí/tín hiệu | Chưa có phép đo này; không suy duty bù từ một lần stall. Giữ cap15%, timeout/STOP/PB7/raw guards; user chủ động chạy sau thống nhất |
| Sau khi có bằng chứng, cân nhắc bounded approach velocity profile/minimum commanded speed bên ngoài vùng capture, giảm tốc có kiểm soát | Có thể tránh yêu cầu bò dưới vùng motor thực hiện được | Có thể tăng overshoot/coast và khó capture; cần mô phỏng + hardware validation; không đồng nghĩa minimum PWM/kick hoặc bỏ stall |

Không khuyến nghị tăng tolerance, tăng PWM, kéo dài/vô hiệu hóa stall, tự retry sau fault hoặc active holding như cách chữa nhanh. Chính guard đã giữ hai session này an toàn theo thiết kế. Tuning riêng Kp2→3→4 chưa giải quyết được hai cơ chế khác nhau; trước mắt ưu tiên tách diagnostics/lifecycle và thu final-approach Reverse tốt hơn, rồi thống nhất arrival margin cùng low-speed policy.

## 9. Phạm vi thay đổi và giới hạn

Chỉ tạo báo cáo này và hai artifacts `build/j1b11_arrival_audit.json`, `build/j1b11_arrival_audit.timeline.csv`. Không sửa source điều khiển, Host, production, `robot_config.h`, Kalman/PI/gains/tolerance/PWM/stall hoặc bất kỳ safety guard nào. Không chạy lại build/regression firmware trong lượt audit không đổi code này; chỉ thực hiện các kiểm tra dữ liệu offline đã nêu. Chưa đo dòng/nhiệt/PWM vật lý, covariance trực tiếp, shaft reference độc lập, hoặc thực hiện thêm hardware run. Không commit/push/merge.
