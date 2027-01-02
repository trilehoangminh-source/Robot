# Bước 8.7 — USART1 DMA + ST-Link SWD

Thiết kế hiện hành từ 29/11/2026: **Host–STM32 dùng USART1 DMA, nạp/debug bằng
ST-Link SWD**, thay quyết định USB CDC 8.4. Binary Protocol V1.0 và logic J1 8.6
giữ nguyên. Nhánh `refactor`, HEAD `4699679c0aa5dcf1ee28abac0aabdaf8db673b30`.
Chưa commit/push/merge, mở COM thật, nạp/debug MCU hoặc enable motor trong bước này.

## 1. Baseline và phương án khôi phục

- UART baseline: local `main` = `3ce79f178b09334bacc5a2864a72e46ef95a97b0`,
  cha của commit migration USB. Đã đọc implementation/API UART và Comm cũ.
- Khôi phục riêng `BSP/bsp_uart.c/.h`, `Tests/Integration/test_uart_dma.c`,
  `Tests/Integration/uart_stub/main.h` từ main; gia cố BSP/test sau đối chiếu.
- CubeMX đã xóa hai FreeRTOS GCC/ARM_CM4F `port.c`/`portmacro.h`: khôi phục từ
  main, giữ AC6.24; không dùng RVDS, không đổi compiler/license.
- Không reset nhánh. Các thay đổi J1/PB7 và custom modules được giữ.
- Backup trước sửa: `build/uart_restore_baseline_20261129_151302/` gồm
  `working_source.zip` (source đang có, kể cả J1 chưa tracked),
  `head_usb_8_4.zip` (toàn HEAD USB 8.4), `incoming.patch`, `status.txt`, `head.txt`.
  File USB đã bị CubeMX xóa vẫn có trong HEAD archive/Git; đừng extract đè root.
  Khi cần phục hồi, extract ra thư mục riêng rồi đối chiếu file chọn lọc và patch.
- `.ioc`, `FreeRTOSConfig.h`, `Tasks/control_task.c`, `j1_smoke.c/.h` đã đối chiếu
  byte-identical với incoming backup sau migration. Không tự thay cấu hình CubeMX.

## 2. Cấu hình đã kiểm tra

| Phần | Cấu hình hiện tại |
|---|---|
| MCU | STM32F407VET6, 512 KiB Flash |
| USART1 | PA9 TX / PA10 RX, async 115200 8N1, TX+RX, no flow control, oversampling16 |
| DMA RX | DMA2 Stream2 Channel4, circular, peripheral→memory, byte, MINC, PINC off, priority high, FIFO off |
| DMA TX | DMA2 Stream7 Channel4, normal, memory→peripheral, byte, MINC, PINC off, priority medium, FIFO off |
| IRQ | USART1/DMA2 Stream2/Stream7 =6; TIM6=5, TIM7=15, subpriority0 |
| Clock | HSE8 MHz; PLLM8/N336/P2/Q7; SYS168 MHz, APB1 42/APB2 84 MHz; timer84/168 MHz |
| Debug | Serial Wire PA13 SWDIO / PA14 SWCLK |
| Timebase | TIM7 HAL, SysTick FreeRTOS, TIM6 control1ms |
| Task | Control40/1ms; Comm32/event+1ms finite poll; Robot24/10ms; Telemetry16/20ms; mỗi stack512words |

`MX_DMA_Init()` được gọi trước `MX_USART1_UART_Init()`. IRQ handlers gọi HAL
UART/DMA đúng handle. RX IRQ có hook kiểm HT+TC trước khi HAL xóa flags.
USB_DEVICE/USB_OTG_FS không còn trong IOC, generated source hoặc project active.
J1 PE9/PE11 TIM1_CH1/2, encoder PA5/PA1 TIM2, PE2 limit không đổi; PWM20kHz và
timer/encoder/gripper còn nguyên. PB7 HIGH ở boot sớm vẫn chỉ bật target bench.

## 3. BSP UART và Communication Task

BSP giữ kiến trúc 8.3: RX DMA256, ring512/511 usable, TX static256, nonblocking
HAL DMA, IDLE+HT+TC callback, single producer/consumer. Không parser/command ISR.
Các thay đổi cần thiết sau review:

- Dùng **live NDTR cursor** thay offset Size cũ trong callback để IDLE tới trước
  HT/TC không gây replay count/byte. Giữ xử lý wrap và duplicate TC/IDLE boundary.
- Ring overflow quarantine stream: `bsp_uart_read` trả IO_ERROR, Comm flush parser,
  STOP mailbox, abort/restart; không cho parser dùng stream thiếu byte.
- Hook trước RX DMA IRQ: nếu HT và TC cùng pending, không chứng minh chưa bị DMA
  ghi đè; đánh fault, tăng `rx_ambiguous_events` và overflow diagnostic (ước lượng
  tối thiểu một buffer, không phải số byte mất đo chính xác), phục hồi qua task.
- Task access dùng mask **riêng ba UART/DMA IRQ**, DSB/ISB/DMB và copy giới hạn;
  không mask TIM6, không dùng volatile thay synchronization. UART/DMA cùng priority
  không preempt nhau; task có thể bị Control preempt, lock khôi phục trạng thái IRQ.
- TX buffer sống tới TxCplt hoặc AbortCplt. RX error có thể xảy ra khi TX còn chạy:
  ErrorCallback không giải phóng TX storage. HAL_BUSY được trả thành BSP_BUSY.
- `HAL_UART_Abort_IT` + `HAL_UART_AbortCpltCallback` thay abort blocking 8.3;
  HAL local dùng DMA Abort_IT, không polling/wait. Abort pending trả BUSY và giữ
  buffer. Nếu callback không về, giữ fault/STOP và không giả đã phục hồi.
- Callback có thể đến trước scheduler, từ IRQ hoặc task (abort đồng bộ hoàn tất):
  notify kiểm handle/scheduler/IPSR, chọn normal hoặc FromISR API phù hợp.
- Overflow diagnostic tích lũy qua restart để so sánh monotonic; RX/TX buffer nằm
  SRAM thường, có runtime guard không cho DMA dùng CCM.

Comm giữ toàn bộ portable engine sau 8.4/8.6: CRC/parser/timeout, bounded RX256/lượt,
chunk64, queue/STOP/heartbeat, cached responses/SEQ/retry, telemetry stale/replacement,
event/fault, TX timeout100ms phát STOP một lần, transport diagnostics generic.
Startup production chưa bind Robot Manager vẫn chỉ PING/GET_INFO, NACK_BUSY cho
command cần manager, không feedback giả/không TIM6/không motor enable.

`communication_uart_initialize/step` thay USB adapter. Không configured/DTR/suspend/
disconnect giả: UART chỉ biết RX active, fault/aborting; **heartbeat500ms** phát hiện
Host mất. Mở/đóng COM ở PC không tự re-arm test hoặc reset sequence cache.

Test đã phát hiện và sửa race recovery: sau AbortCplt, không tự start RX trước
khi Comm hoàn tất bookkeeping abort/error/timeout, nếu không sẽ abort lại RX mới
khởi tạo. Lượt TX đã abort giữ active frame để retry, không giả truyền thành công.

## 4. J1 và ngân sách UART

State machine giữ byte-identical: IDLE→FORWARD(+.15,300ms)→STOP_1(1000ms)→
REVERSE(-.15,300ms)→STOP_2(1400ms), tối đa2chu kỳ/6000ms, timeout tổng6500ms.
Chỉ J1; no-count150ms, |delta|<=32, path<256count, timing/STOP/driver guards giữ.
J2/J3/servo không activate. Calibration/dấu/CPR không đổi. Không auto-start sau
flash/reset/mở COM, không tăng duty khi đứng yên, không HOME.

Runtime đọc `bsp_uart_status_t` thay USB state; link fault nghĩa RX không active/
UART fault/abort. Rút adapter nhưng MCU chưa báo UART error sẽ dừng theo heartbeat.
`J1B1` probe/token, ID0x60/0x61/0xB0/0x92 chỉ bench, production V1.0 không đổi.
Host J1 dùng USB-UART115200 8N1; không yêu cầu DTR, không dùng USB CDC dependency.
CSV/PNG và START/Ctrl+C/STOP vẫn giữ. CSV snapshot20ms, không mọi sample1kHz.

115200 8N1 = **11520 byte/s mỗi chiều** (10 bit/byte), frame overhead8byte:

| Stream TX | Frame | 50Hz | Tỷ lệ TX line |
|---|---:|---:|---:|
| JOINT_STATE | 42byte | 2100B/s | 18,2% |
| CONTROL_DEBUG | 48byte | 2400B/s | 20,8% |
| J1_SAMPLE | 44byte | 2200B/s | 19,1% |
| Cả ba (giả sử đồng thời) | | 6700B/s | 58,2% |

Bench thực tế **chỉ J1_SAMPLE**, không phát telemetry góc production giả.
JOINT_STATE+J1 =4300B/s (37,3%) nếu sau này thiết kế cho đồng thời; vẫn phải giữ
dư địa ACK/NACK/event/retry. Heartbeat8byte×10Hz=80B/s chiều RX. Frame max136byte
mất khoảng11,81ms; J1 frame44byte khoảng3,82ms. Response ưu tiên sau frame đang
truyền, không preempt byte đang gửi. Không nhét ASCII debug/printf vào đường binary.
Burst request quá nhanh vẫn có thể đầy queue/timeout; không bảo đảm mọi request
tốc độ line đều được đáp ứng. HAL/DMA timing cần đo trên MCU.

RX half-buffer128byte lấp trong khoảng11,11ms; full256 khoảng22,22ms. Phải phục vụ
IRQ trước khi DMA ghi đè dữ liệu cần đọc. Guard HT+TC bảo thủ không thay phép đo
latency/WCET/overrun dưới tải thật; không thể khôi phục byte đã mất hoặc đếm chính
xác mọi vòng DMA khi IRQ bị chặn lâu. Ring511 chứa khoảng44,36ms ở full rate.

## 5. Kết quả kiểm thử và build

- **18/18 nhóm regression native PASS**, MSVC C11 `/W4 /WX`: algorithm, BSP math,
  device, platform sim, joint controller, communication, FSM, safety, homing,
  gripper, robot, trajectory, shared data, Comm engine, UART DMA, communication_robot,
  task_pipeline, UART runtime. Hai nhóm USB đặc thù được thay bằng hai nhóm UART;
  không xóa test logic portable còn hiệu lực. Log `build/native_uart_8_7.log`.
- UART BSP mock: wrap, HT/TC/IDLE duplicate, late Size, ring quarantine, HT+TC pending,
  giữ TX khi RX error, delayed AbortCplt, HAL BUSY/errors và IRQ restore PASS.
- UART runtime integration thật (BSP+Comm/parser, mock HAL/RTOS): callback trước
  bind/scheduler, priority guard, split/coalesced frames, CRC/parser timeout,
  delayed abort/TX retry, error/cache retry, overflow STOP, queue-full STOP/heartbeat,
  notify task vs ISR PASS. Chưa chạy actual vendor HAL trên hardware trong native.
- J1 pure state machine +7 runtime scenarios PASS; logs `build/native_j1_uart.log`.
  Assert mọi enable/write chỉ joint0; không activate J2/J3/servo.
- Python J1 7 tests + UART PING3 tests PASS: fake serial, không mở COM thật;
  CRC/retry same bytes, sequence255→0, 1152008N1, timeout không motion, cancel,
  explicit START/final STOP, Ctrl+C và CSV/PNG mock.
- Hai audit UART/J1 và `git diff --check` PASS. Runners đã sửa kiểm exitcode khác0
  để cả Windows assertion crash có NTSTATUS âm cũng khiến test fail.
- Full rebuild production/bench **Keil AC6.24 0 errors, 0 warnings**;
  `Firmware/MDK-ARM/uart_8_7_rebuild.log`, `j1_uart_8_7_rebuild.log`.

| Artifact | Code | RO | RW | ZI | Flash | RAM |
|---|---:|---:|---:|---:|---:|---:|
| Production UART | 50334 | 654 | 16 | 44976 | 51004 | 44992 |
| Bench UART | 39836 | 664 | 16 | 45160 | 40516 | 45176 |

Byte, Flash=Code+RO+RW; RAM=RW+ZI. Linker region112KiB, production RAM khoảng39,2%.
Heap32768/MSP1024 đã gồm ZI; task stacks từ heap không cộng lại. So production USB
8.4 Flash58700/RAM51888: giảm7696/6896byte. Không suy số liệu build thành WCET.
Map production RX DMA0x20001d14/256, ring0x20001e14/512, TX0x200021c0/256, ngoài CCM.

| HEX local | SHA-256 |
|---|---|
| `Firmware/MDK-ARM/Firmware/Firmware.hex` | `9208f5f22f97b4b155a472c91d9faf302c736a2e78a01a9157284cf61e02d70b` |
| `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex` | `9042331bdce1bf7b610a17d46c9fe66be2963504c77a5acf3f1ba4378125875f` |

Chạy lại từ root:

```powershell
python Firmware/Tools/configure_stlink.py
python Firmware/Tools/check_uart_project.py
python Firmware/Tools/check_j1_project.py
cmd /c Firmware\Tests\Unit\run_tests.cmd
cmd /c Firmware\Tests\Unit\run_j1_tests.cmd
python Firmware/Tests/HostTools/test_uart_host.py -v
python Firmware/Tests/HostTools/test_j1_host.py -v
```

Sau CubeMX: kiểm restore GCC port, USER CODE, DMA-before-UART, groups/includes,
callback IRQ check, priorities, bench project source list đồng bộ production rồi
chạy lại audit/native/full rebuild. `.ioc` là cấu hình người dùng đã Generate,
không tự regenerate trong migration này.

## 6. Nạp/debug ST-Link — người dùng thao tác

1. Tắt nguồn motor. SWDIO→PA13, SWCLK→PA14, GND chung; NRST→RST nếu probe hỗ trợ
   để connect-under-reset. Vref/nguồn phải theo đúng loại ST-Link và board: không
   mặc định pin3V3 là sense hoặc nguồn cấp; không cấp chồng nhiều nguồn.
2. BOOT0=0 để boot Flash. Mở project production để thử PING trước, hoặc project
   J1_Bench nếu chuẩn bị test J1. AC6.24, Rebuild All và kiểm log0/0.
3. `python Firmware/Tools/configure_stlink.py` đặt `.uvoptx` cho hai target. Template
   `MDK-ARM/STLink_SWD.uvoptx.template` versioned; file options local ignored Git.
   Script chỉ sửa debugger config, không truy cập probe/MCU. Cấu hình không chứa
   serial probe cố định. Đóng Keil trước khi chạy để tránh Keil ghi đè options.
4. Keil Options for Target→Debug: ST-Link Debugger; Settings→Port **SW**, thấy
   ARM CoreSight SW-DP/target. Utilities dùng ST-Link; Flash Download algorithm
   **STM32F4xx_512.FLM**, start0x08000000, size0x80000. Pack/probe driver cần có trên
   máy. Nếu không thấy target, kiểm dây/nguồn/reset trước, không sửa protection.
5. Người dùng chủ động Download/Verify bằng Keil, hoặc ST-Link interface trong
   CubeProgrammer với đúng HEX. Khi debug có thể đặt breakpoint main/Comm/TIM6;
   debug halt trong bài motor có thể giữ PWM, vì vậy chỉ debug với motor power
   đã tắt. Không run actuator tự động sau flash/debug.

ST-Link dùng SWD để nạp/debug; **không mặc định ST-Link có UART/VCP**. Nếu dùng
probe tích hợp VCP, phải kiểm đúng pin/logic theo probe đó; quy trình dưới dùng
adapter USB-UART riêng.

## 7. USB-UART và PING/PONG

Adapter **TTL logic3,3 V**, không RS-232 ±V. GND chung; TX/RX đấu chéo:

| Adapter | STM32 |
|---|---|
| TXD | PA10 USART1_RX |
| RXD | PA9 USART1_TX |
| GND | GND |

Nếu MCU đã có nguồn thì để VCC adapter rời. Không nối12V/5V vào RX/TX; không nối
DTR/RTS vào BOOT/reset. COM hiện trên Windows là **COM của adapter USB-UART**,
không phải USB CDC của MCU và không phải COM giả ELTIMA/com0com.

```powershell
python -m pip install pyserial matplotlib
python Firmware/Tests/HostTools/uart_ping.py COM5 --seq 0 --count 5 --split
```

Thay COM5; bỏ COM để tool liệt kê rồi chọn. Tool chỉ gửi Binary PING, không
ENABLE/HOME/START/motion. Mặc định1152008N1, kiểm CRC/SEQ, timeout100ms, retry cùng
bytes/SEQ tối đa3 lần, hỗ trợ nhiều request và split writes. Nếu5 PONG seq0..4
thành công, next seq5; mở/đóng cổng không reset MCU cache.

Chỉ khi đã chuẩn bị J1 tháo tải/gá chắc/ngắt12V trong tầm tay và nạp đúng bench:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM5 --seq 5 --csv build/j1_uart.csv
```

Host tự PING/probe rồi đợi gõ đúng `START J1`; không có lệnh motion khi mở tool.
MCU reset mới dùng seq0. Ctrl+C hoặc STOP+Enter để dừng. Giữ no-count/path limits;
không tăng duty khi chưa có dữ liệu. Sau stop/fault/complete cần chủ động reset
để re-arm, vẫn phải START mới. Đọc quy trình bàn thử 8.6, thay phần USB bằng UART.

## 8. File inventory và giới hạn

Khôi phục/gia cố: `BSP/bsp_uart.c/.h`, `Integration/test_uart_dma.c`, uart_stub;
khôi phục hai FreeRTOS port files. Mới: `Integration/test_uart_task.c`,
`HostTools/{binary_v1.py,uart_ping.py,test_uart_host.py}`,
`Tools/{configure_stlink.py,check_uart_project.py}`, `STLink_SWD.uvoptx.template`,
báo cáo/context mới. Cập nhật: Comm Task c/h, hardware/communication config,
hai projects, local debugger options, IntelliSense/tasks, native runners,
test_platform_sim, J1 runtime/mock/Host, README và chú thích lịch sử report8.6.

Các source J1 chưa commit từ8.6 vẫn giữ. `command.c`/Control hook bench8.6 vẫn
có trong working tree. Generated UART HAL/MSP/IRQ/main và USB deletions đến từ
CubeMX trước phiên migration; Codex chỉ bổ sung RX IRQ check/comment, không thay
settings. USB BSP/tests/tool cũ còn trong tree/Git nhưng không active;
vendor/generated USB đã bị CubeMX xóa có trong backup HEAD. `check_usb_project.py`
là audit lịch sử, không chạy cho cấu hình UART. Không hạ `/W4 /WX` để đạt PASS.

Chưa kiểm PING/UART electrical, SWD download, motor/encoder thật, IRQ latency,
DMA starvation, stack high-water hay WCET trên board. PB7 HIGH người dùng đã đo
ở bản USB cũ chỉ chứng minh entry sớm. STOP/timeout software cần CPU/Control còn
chạy, IWDG chưa bật; driver fault input vật lý chưa tích hợp. Production adapter/
calibration/CPR/sign/limits/homing/servo/stop-hold gravity vẫn chưa hoàn thiện.
