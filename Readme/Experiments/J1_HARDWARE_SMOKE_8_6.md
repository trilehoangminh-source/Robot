# Bước 8.6 — J1 motor/encoder bench smoke test

> **Thay đổi hiện hành ở bước 8.7:** Host–STM32 đã chuyển sang USART1 DMA,
> nạp/debug bằng ST-Link SWD. Xem [báo cáo 8.7](UART_DMA_STLINK_8_7.md) cho
> HEX/hash, kết quả build, wiring và lệnh Host mới. Logic test J1/PB7 vẫn giữ.
> Những mô tả USB, hash và kích thước dưới đây là lịch sử triển khai 8.6.

Ngày triển khai: 29/11/2026, Asia/Saigon. Nhánh `refactor`, HEAD lúc bắt đầu
`4699679c0aa5dcf1ee28abac0aabdaf8db673b30`. Chưa commit/push/merge, chưa mở COM,
chưa flash và chưa chạy motor thật. Người dùng báo cáo đã nạp 8.4 và sửa USB Code 43;
phiên này chưa xác nhận PING/PONG trên MCU.

### Bổ sung PB7 theo yêu cầu kiểm tra boot

Bench hiện đặt **PB7 output push-pull HIGH (~3,3 V)** sau `HAL_Init()` và trước
`SystemClock_Config()`, peripheral init và scheduler. Mã nằm trong USER CODE Init
của `Core/Src/main.c`, được chặn bằng `J1_BENCH_ENABLED`; production không đổi HEX.
PB7 không trùng pin đã cấu hình trong source/.ioc hiện tại; chưa đo trên board.
Đây là mức HIGH cố định, không phải LED nháy hoặc báo lỗi từng module.

Sau nạp, thoát DFU và reset để chạy ứng dụng. Đo VDC giữa PB7 và GND: khoảng
3,3 V cho biết firmware đã tới đoạn marker, **chưa chứng minh USB/RTOS/motor hoạt
động**. Nếu 0 V, kiểm lại boot mode, đúng HEX, nguồn, chân đo và tải trên PB7;
không kết luận ngay lỗi phần cứng. Nạp HEX bench vẫn không tự chạy motor: cần
Host PING/PONG, probe và người dùng gõ `START J1` như hướng dẫn bên dưới.
LED tích hợp trên board chưa xác nhận nối PB7 hay cực tính; đo bằng đồng hồ để
kiểm marker này. Nếu gắn LED ngoài cần điện trở hạn dòng.

Bản PB7 đã rebuild cả bench/production AC6.24 0 errors / 0 warnings; hai audit và
git diff --check PASS. Các test native ở mục 5 là của logic bench trước bổ sung
GPIO; không chạy lại vì không đổi state machine, protocol hoặc driver motor.

## 1. Phân biệt hai firmware

| | Production 8.4 | Bench J1 8.6 |
|---|---|---|
| Project Keil | `Firmware/MDK-ARM/Firmware.uvprojx` | `Firmware/MDK-ARM/J1_Bench.uvprojx` |
| Target | `Firmware` | `J1_Bench` |
| Macro bench | Không định nghĩa, mặc định 0 | `J1_BENCH_ENABLED=1` |
| HEX | `Firmware/MDK-ARM/Firmware/Firmware.hex` | `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex` |
| Startup | Giữ guard Robot Manager/config, không start TIM6 khi chưa bind | Control Task vào owner bench riêng, không bind Robot Manager giả |
| Calibration | Không đổi | Không đổi, không đánh dấu verified giả |

Bench là bài thử điện hở vòng dành cho **J1 tháo tải/cánh tay, gá chắc trên bàn**.
Không dùng bench để điều khiển robot đã lắp đủ tải hoặc chạy homing. Không PID,
Kalman, trajectory, SG90 hoặc calibration tự động. Không đổi `motor_sign`, `encoder_sign`.

`motor_configure()`/`motor_enable()` đòi calibration verified; `encoder.c` chuyển count
sang góc cũng đòi calibration. Bench vì vậy dùng `mdd3a` và BSP encoder thô, chỉ trong
target riêng. `motor.c` được tái sử dụng để disable J2/J3. `encoder.c` và
`platform_stm32.c` đã đọc API nhưng không dùng đường chuyển đổi góc/calibration này.
Production vẫn biên dịch các guard cũ; các ID mới bị loại qua preprocessor.

## 2. Đối chiếu source/phần cứng

Đã kiểm tra `hardware_config.h`, CubeMX `main.c`, `stm32f4xx_hal_msp.c` và BSP:

| Tín hiệu J1 | Pin/timer |
|---|---|
| PWM A/B | PE9 TIM1_CH1 / PE11 TIM1_CH2 |
| Encoder A/B | PA5 TIM2_CH1 / PA1 TIM2_CH2, counter 32 bit, encoder TI12 |
| USB | PA11/PA12 OTG FS CDC |
| PWM | TIM1 clock 168 MHz, PSC=0, ARR=8399 → 20 kHz |
| Control | TIM6 clock 84 MHz, PSC=83, ARR=999 → 1 ms; IRQ priority 5 |

Theo thông tin người dùng: STM32F407VET6, MDD3A, JGB37-520 12 V,
nguồn 12 V–5 A; C1 xanh lá vào PA5, C2 vàng vào PA1. Các màu dây, nguồn,
đấu nối thực tế và dạng sóng PWM **chưa được đo/xác minh trong phiên này**.

## 3. State machine và giới hạn

```text
IDLE --explicit START--> FORWARD (+0.15, 300 ms)
  -> STOP_1 (0, 1000 ms) -> REVERSE (-0.15, 300 ms)
  -> STOP_2 (0, 1400 ms) -> chu kỳ 2 -> COMPLETE
STOP -> ABORTED; lỗi -> FAULT. Các trạng thái cuối giữ PWM=0 và disable J1.
```

Hai chu kỳ mất danh định 6000 ms. Mỗi phase chạy bằng timestamp unsigned, hỗ trợ
wrap uint32; không HAL_Delay/busy-wait. Lượt đầu apply PWM trong control step
chấp nhận START. STOP được lấy trước queue command và xóa command đang chờ qua
mailbox có sẵn. Production Robot/Telemetry Tasks không ghi actuator;
bench Control cũng lấy bỏ application request để không dồn mailbox.

- Duty cố định tối đa ±0.15; không tăng khi motor đứng yên.
- Chỉ `mdd3a_enable(..., 0)` và ghi PWM joint 0. J2/J3 được disable, servo PWM stop;
  không có lệnh enable/start cho ba cơ cấu đó trong bench.
- Timeout tổng 6500 ms theo HAL timebase, độc lập phase/cycle.
- Heartbeat mỗi 100 ms; firmware dừng khi tuổi heartbeat >=500 ms.
- Mất configured/DTR, suspend, USB fault, STOP do Comm overflow/TX timeout: dừng.
- Không count mới trong 150 ms ở mỗi phase quay: `NO_COUNTS`, kể cả đã có một
  pulse sớm rồi encoder đứng. Không tự tăng PWM hay thử lại.
- Delta modulo 32 bit; half-range ambiguous, lỗi đọc hoặc |delta|>32 count/step:
  lỗi encoder. Tổng **độ dài đường đi** sum(abs(delta)) >=256 count: dừng, gồm cả
  phase stop, không dùng net count để cho phép tiến/lùi triệt tiêu giới hạn.
- Đây là giới hạn count thô ban đầu, **không chứng minh góc quay an toàn** khi CPR
  chưa xác định. Có thể dừng sớm trước đủ hai chu kỳ; không tự nới giới hạn.
- Notification không đúng 1, gap control >2 ms, hoặc thời gian xử lý đo bằng DWT
  >=1 ms: dừng. State bất thường hoặc applied software khác requested cũng dừng.
- Mỗi lần boot chỉ nhận tối đa một test; STOP/lỗi cũng khóa lại. COMPLETE/FAULT/
  ABORTED không tự re-arm khi USB reconnect hay Host khởi động lại. Reset MCU chỉ
  trở về IDLE, vẫn phải handshake và gõ START mới chạy.

Timeout/STOP là software khi Control còn chạy. Chưa thêm IWDG hoặc ngắt công suất
phần cứng; không bảo đảm dừng nếu CPU treo hoàn toàn. MDD3A hiện không có fault pin/
current feedback vào source: `driver_status` phản ánh HAL/BSP/driver software,
không xác nhận driver không quá dòng/quá nhiệt. `applied` cũng không phải duty đo
bằng oscilloscope. PWM=0/disable không chứng minh trục đã dừng cơ học; chuẩn bị
ngắt nguồn motor chủ động. Không thay đổi safety production.

## 4. USB handshake và dữ liệu

Giữ framing Binary Protocol V1.0, CRC16 CCITT-FALSE và sequence/cache hiện có.
PING/PONG, HEARTBEAT 0x50 và STOP 0x40 được tái sử dụng. Extension **chỉ bench**:

| ID | Chiều | Payload |
|---|---|---|
| 0x60 BENCH_PROBE | Host→MCU | 0 byte, sau PING |
| 0xB0 BENCH_INFO | MCU→Host | ASCII `J1B1` + token uint32 LE |
| 0x61 START_TEST_J1 | Host→MCU | token uint32 LE echo từ probe |
| 0x92 J1_SAMPLE | MCU→Host | 36 byte, bảng dưới |

Host phải nhận đúng PONG, xác nhận magic bench, sau đó người dùng gõ đúng
`START J1`; Host mới gửi START với token. Token là xác nhận round trip, không
phải cơ chế xác thực bảo mật. MCU kiểm PING đã nhận, token, IDLE/chưa used,
heartbeat mới, USB ready và tick hợp lệ. Production trả unsupported cho extension.
ENABLE/HOME/GRIPPER/trajectory và các command khác không được bench thực thi.
START retry cùng bytes/SEQ dùng cache, không chạy lại actuator.

| Offset | Kiểu | Nội dung |
|---:|---|---|
| 0 | uint32 | HAL timestamp ms |
| 4 | uint32 | raw TIM2 count |
| 8 | int32 | delta count của control step hiện tại |
| 12 | int64 | accumulated count (reset khi START) |
| 20 / 24 | float32 | requested / applied software PWM |
| 28 / 29 / 30 / 31 | uint8 | state / reason / cycle / BSP driver status |
| 32 | uint32 | accumulated path counts |

State: 0 IDLE, 1 FORWARD, 2 STOP_1, 3 REVERSE, 4 STOP_2, 5 COMPLETE,
6 ABORTED, 7 FAULT. Reason: 0 OK, 1 USER_STOP, 2 LINK, 3 HEARTBEAT,
4 TIMEOUT, 5 ENCODER, 6 NO_COUNTS, 7 TRAVEL, 8 DRIVER, 9 TIMING.
State machine thu thập dữ liệu mỗi 1 ms, direction là sign(delta).
USB gửi snapshot mỗi 20 ms; CSV **không chứa mọi mẫu 1 kHz**. CSV thêm direction
suy ra từ delta. Accumulated/path chứa tích lũy các bước giữa hai snapshot;
delta là của riêng step gần nhất. Không báo góc/vận tốc theo CPR giả định.
Không stream khi IDLE hoặc offline để không đầy TX queue trước xác nhận START.
Sau START, không đọc Host có thể gây TX watchdog/queue pressure và dừng test.

## 5. Kiểm thử và build

Đã chạy trên máy tính:

- 18/18 nhóm regression 8.4 PASS, MSVC `/W4 /WX`; log `build/native_j1_regression.log`.
  Gồm algorithm, BSP math, device, platform sim, joint controller, communication,
  FSM, safety, homing, gripper, robot, trajectory, shared data, Comm Task,
  USB CDC, communication_robot, task_pipeline, usb_task.
- Test state machine mock PASS: phase theo từng ms, hai chu kỳ, clock wrap,
  STOP mọi state, khóa restart, heartbeat/link, timeout độc lập, đọc lỗi,
  delta ambiguous/jump, encoder đứng, pulse rồi đứng, path, lỗi driver/enable/
  disable và state không hợp lệ.
- 7 scenario integration bench PASS: thực thi `j1_bench_run`, parser/decoder,
  sequence cache, shared mailboxes và driver MDD3A/motor thật với mock scheduler/
  peripherals. Gồm complete, không START, STOP, USB mất rồi reconnect,
  heartbeat mất, không count và START trùng. Mock assert mọi enable/write chỉ J1;
  không kích hoạt J2/J3/servo. Log `build/native_j1_bench.log`.
- 7 test Python offline PASS: cancel, ping-only, reject production, explicit START,
  Ctrl+C ngay trong START vẫn gửi STOP, CRC/split/coalesced/signed count, CSV + PNG.
  Không mở COM thật, dữ liệu plot trong test là dữ liệu mock.
- `check_usb_project.py`, `check_j1_project.py`, `git diff --check`: PASS.
- Full rebuild cả production và bench bằng Keil ARM Compiler **6.24**:
  **0 errors / 0 warnings**. Log ở `Firmware/MDK-ARM/j1_production_rebuild.log`
  và `j1_bench_rebuild.log`. Sandbox ban đầu không thấy device pack; rebuild bằng
  quyền truy cập toolchain đã thành công, không sửa license/toolchain.

Production Code=57794, RO=646, RW=260, ZI=51628 byte; bench Code=47296,
RO=656, RW=260, ZI=51812 byte. Bench Flash=48212 / RAM=52072 byte;
linker loại production path không reachable trong target bench.
Bench HEX SHA-256:
`9823e1100a7f8eb6ac7e1cdc70c4b20e0a55b997068c6e0f4fdbb4a8696028a6`.
Production HEX giữ hash 8.4:
`03ed63af2c8ebd6b1d85a3dfbddac2d2a7acce9f31151a3e24a092cd76a21eba`.
Native mocks không chứng minh interrupt race, jitter, WCET/stack high-water hay
hành vi điện/cơ. Những điểm đó phải đo trên MCU/bàn thử.

Chạy lại từ root:

```powershell
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python Firmware/Tests/HostTools/test_j1_host.py -v
python Firmware/Tools/check_usb_project.py
python Firmware/Tools/check_j1_project.py
```

Mở project bench trong Keil, chọn `J1_Bench`, Rebuild All; kiểm tra dòng 0/0 trong
log và đúng output name. Không dùng project/HEX production để chạy START_TEST_J1.
Khi CubeMX regenerate hoặc thay project production, bench project riêng không tự
đồng bộ cấu hình; so sánh lại và chạy hai audit, native tests, hai rebuild.

## 6. Thực hiện trên phần cứng — người dùng chủ động

1. Ngắt 12 V khi kiểm dây. Dùng J1 tháo tải, gá chắc; bảo đảm J2/J3/gripper không
   được cấp/điều khiển ngoài ý muốn. Kiểm PE9/PE11, PA5/PA1, nguồn encoder đúng
   module và GND chung. Không suy màu dây thay cho kiểm nhãn/thông mạch.
2. Người dùng tự quyết định và nạp/verify đúng `J1_Bench/J1_Bench.hex` bằng quy
   trình DFU đang dùng, sau đó boot firmware bình thường. Phiên Codex này không nạp.
3. Cài dependency và chỉ kiểm PING khi motor chưa được cấp nguồn:

   ```powershell
   python -m pip install pyserial matplotlib
   python Firmware/Tests/HostTools/j1_smoke.py COM5 --seq 0 --ping-only
   ```

   Thay COM5 bằng COM thật. Không chọn port khác đang phục vụ thiết bị khác.
   Lệnh này gửi PING/heartbeat, không START. Giữ **next normal SEQ** được in ra.
4. Sau một PING với SEQ=0, MCU chờ normal SEQ=1. Đóng helper rồi chạy:

   ```powershell
   python Firmware/Tests/HostTools/j1_smoke.py COM5 --seq 1 --csv build/j1_hardware.csv
   ```

   Nếu boot mới và chưa gửi request nào, dùng `--seq 0`. Nếu bỏ COM, tool liệt kê
   port và yêu cầu chọn. Không reset sequence cache khi reconnect; NACK_SEQUENCE
   cần kiểm lại sequence, không brute force hoặc gửi START lặp.
5. Tool xác minh PONG và bench magic, rồi chờ `START J1`. Trong lúc chờ, kiểm lại
   gá J1, khoảng trống, ngắt nguồn motor trong tầm tay; người dùng cấp 12 V khi đã
   sẵn sàng. Gõ đúng `START J1` mới chạy. Gõ nội dung khác để hủy.
6. Quan sát chiều quay thực và count tăng/giảm ở cả hai phase. Có thể nhấn Ctrl+C
   hoặc gõ STOP rồi Enter. Nếu USB/STOP không hoạt động, ngắt nguồn motor.
   Tool luôn cố gửi STOP ở cuối nếu đã thử START; firmware tự timeout heartbeat
   nếu Host mất. Không tăng duty nếu `NO_COUNTS`; kiểm nguồn/dây/PWM/encoder.
7. Tool lưu CSV và PNG hai panel PWM/count, kể cả dữ liệu trước lỗi nếu đã nhận.
   So sánh xu hướng accumulated count khi PWM dương/âm với chiều quan sát thực;
   không tự kết luận chiều quy ước hoặc đổi sign. Nếu test dừng TRAVEL sớm,
   giữ log để review; không tự nới giới hạn. Có thể đo PE9/PE11 với thiết bị đo
   phù hợp để xác nhận 20 kHz/duty, vì applied software không phải phép đo điện.
8. COMPLETE/STOP/FAULT giữ dừng; muốn thử lần nữa, ngắt nguồn motor, kiểm nguyên
   nhân rồi chủ động reset MCU và handshake/START lại. Không có auto-retry.

## 7. File inventory

Tạo mới: `Firmware/HardwareTests/J1/{j1_smoke.h,j1_smoke.c,j1_bench_runtime.c}`;
`Firmware/MDK-ARM/J1_Bench.uvprojx`; `Firmware/Tools/check_j1_project.py`;
`Firmware/Tests/Unit/{test_j1_smoke.c,run_j1_tests.cmd}`;
`Firmware/Tests/Integration/test_j1_runtime.c`, `Integration/j1_stub/` (3 header);
`Firmware/Tests/HostTools/{j1_smoke.py,test_j1_host.py}`; báo cáo này và context mới.

Sửa: `Tasks/control_task.c` (hook bench compile-time), `Communication/command.c`
(decode extension khi bench), `Tasks/communication_task.c` (route bench samples),
`.gitignore` (bỏ output bench khỏi Git), `Core/Src/main.c` (PB7 HIGH chỉ bench).
Không sửa driver PWM/encoder, config calibration, `.ioc`, safety production hay
source Robot Manager.
Hai file **đã dirty trước phiên** `Firmware.uvprojx` và `check_usb_project.py` được
giữ nguyên thay đổi sẵn có, không tính là triển khai mới của bước này.

API chính: `mdd3a_enable/write/disable`, `motor_disable`,
`bsp_pwm_stop_servo`, `bsp_encoder_start/read_raw/delta`,
`bsp_timer_start_control`, `bsp_timebase_now_ms`, `bsp_usb_cdc_get_status`,
`shared_command_pop`, STOP/heartbeat/response/snapshot mailboxes,
`protocol_put_u32/put_float`, `frame_encode/decode` và parser hiện có.
