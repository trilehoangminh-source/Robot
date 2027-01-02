# Migration 8.4 — UART DMA → USB OTG FS CDC

Ngày kiểm chứng: 29/11/2026, UTC+7. Root: `Robot/`. Branch `main`, HEAD đầu phiên `3ce79f1` (không commit/push trong phiên).

## Kết quả và phạm vi

- Native MSVC C11 `/W4 /WX`: **18/18 nhóm PASS**, không giảm warning level hoặc bỏ assertion để đạt PASS.
- Keil full rebuild ARM Compiler **6.24**: **0 errors, 0 warnings**, tạo HEX.
- Audit project: **76 source files**, tất cả tồn tại, không trùng; include paths, port AC6, clocks/IRQ/task startup PASS.
- **Chưa flash, chưa mở COM thật, chưa đo timing/stack trên MCU và chưa thử robot.** Startup guard vẫn chặn actuator khi chưa có Robot Manager/configuration hợp lệ.
- Binary Protocol V1.0 giữ nguyên: `AA 55 | VER | ID | SEQ | LEN | PAYLOAD | CRC16 LE`, payload tối đa 128 byte, CRC-16/CCITT-FALSE, toàn bộ ID/payload/sequence/retry/cache và trajectory capacity giữ nguyên. `SET_JOINT` vẫn NOT_IMPLEMENTED, `TRAJECTORY_START` vẫn simulation-only.

## Baseline và khả năng phục hồi

Working tree đầu phiên đã có nhiều thay đổi CubeMX, gồm file modified/deleted và USB source chưa track. Đã giữ nguyên các thay đổi đó; không reset/stash/commit/push hoặc sửa index.

Bản sao trước chỉnh sửa nằm ở `build/usb_migration_baseline_20261129_100149/` (bị Git ignore):

- `working_tree.zip`: 1.338 file tồn tại trước migration, gồm USB generated chưa track.
- `tracked.patch`: binary diff với HEAD; `status.txt`, `head.txt`: trạng thái và commit gốc.
- `Firmware.map`, `Firmware.build_log.htm`, `Firmware.hex`: artifacts 8.3 có sẵn, sao lưu trước rebuild.

Để phục hồi, giải nén ZIP vào thư mục riêng, đối chiếu manifest và copy **những file cần phục hồi** sau khi sao lưu working tree hiện tại. ZIP chỉ chứa file tồn tại; danh sách file đã bị CubeMX xóa nằm trong status/patch. Bốn file UART bị loại trong phiên này cũng còn trong ZIP và Git HEAD. Không chạy reset hard hoặc ghi đè toàn repo để rollback. Bản snapshot là dữ liệu local, chưa phải một commit mới.

Baseline native ban đầu không chạy hết vì năm chú thích `#...` không hợp lệ trong `hardware_config.h`. Đã đổi sang `/* ... */`, giữ nội dung và số liệu. Để kiểm tra hồi quy độc lập, giải nén custom source cũ vào `build/baseline_83_native/`, chỉ sửa cú pháp chú thích đó: **17/17 nhóm cũ PASS**, gồm UART DMA test. Log: `build/native_baseline.log` (lỗi gốc), `build/native_baseline_syntax_fixed.log` (17 PASS).

## Kiến trúc, RX/TX và synchronization

```mermaid
flowchart LR
    HOST[PySerial / Virtual COM] <--> CDC[USB FS CDC middleware]
    CDC -->|OUT callback: copy rồi rearm| RX[Static RX ring]
    RX --> COMM[Communication Task / P32]
    COMM -->|Parser / queue / STOP / heartbeat| SHARED[Shared Data]
    SHARED <--> CONTROL[Control Task / P40 / TIM6 1 ms]
    COMM -->|Static TX copy| TX[CDC IN / final ZLP]
    TX -->|TransmitCplt: release ownership| COMM
```

`bsp_usb_cdc.c/.h` có RX ring 512 byte (511 byte usable), TX static 256 byte căn theo word, trạng thái OFFLINE/READY/BUSY/ERROR và counters RX overflow/error, TX error/complete, configure/deinit/suspend/resume/DTR close/link events. Không malloc trong BSP/custom transport. USB class allocation dùng static allocator CubeMX đã sinh; dynamic task/heap FreeRTOS hiện hữu không đổi.

RX đi từ `CDC_Receive_FS()` → copy packet tối đa 64 byte vào ring → SetRxBuffer/rearm OUT → notification → Communication Task. Task đọc tối đa 64 byte mỗi lần, tổng tối đa 256 byte mỗi lượt, parser chạy trong task. Không ghép một packet với một frame: parser hỗ trợ frame bị chia và nhiều frame trong cùng stream. Khi overflow, bỏ toàn bộ packet mới, tăng số byte bị bỏ, đánh dấu stream lỗi và cách ly RX cho đến khi task flush; không ghi đè unread bytes hay ghép prefix cũ với hậu tố sau mất dữ liệu. Task reset partial parser và gửi yêu cầu qua STOP mailbox hiện hữu.

Rearm dùng `USBD_LL_PrepareReceive()` trong helper `bsp_usb_cdc_rearm()`, tương đương phần FS của `USBD_CDC_ReceivePacket()` hiện tại. Lý do: helper của vendor bỏ qua return status của LL, nên wrapper custom truyền lỗi lên diagnostics. Không sửa middleware vendor.

TX chỉ do Communication Task sở hữu. BSP copy vào buffer riêng, chỉ submit khi configured + DTR + không suspend, class pointer hợp lệ và cả BSP/middleware không BUSY. `BSP_BUSY`/`BSP_NOT_READY` giữ frame pending để thử lại ở lượt sau; không đợi USB, không ghi đè buffer còn được stack tham chiếu. DTR chỉ là tín hiệu mở data path, **không chứng minh Host còn sống**.

`CDC_Transmit_FS()` có null/state guard và dùng LL submit tương đương `USBD_CDC_TransmitPacket()` cho FS/non-composite: giữ nguyên `TxState`, `ep_in.total_length` và callback contract, đồng thời trả lỗi LL. Đây là thay đổi trong USER CODE. Middleware `USBD_CDC_DataIn()` hiện có `TransmitCplt`; với length 64/128 byte, nó gửi ZLP rồi mới gọi callback. Buffer chỉ được nhả tại callback cuối này hoặc khi class DeInit đã đóng endpoints.

Các truy cập state/ring và submit được serialize bằng cách mask **riêng OTG_FS_IRQn**, có memory barriers và khôi phục trạng thái enable trước đó. Không dùng volatile làm cơ chế đồng bộ duy nhất; không mask TIM6 để copy USB. Callback có công việc hữu hạn; ring read critical section tối đa 64 byte. Native mocks chỉ kiểm tra logic tuần tự và API context; chưa chứng minh timing hay mọi interleaving trên MCU.

## Startup, BUSY, lỗi và reconnect

USB init CubeMX trước đây nằm trong `StartControlTask()`, bên ngoài USER CODE. Đã bỏ lời gọi đó và gọi đúng một lần từ `communication_task_run()`, sau BSP initialization. Callback đến sớm chỉ lưu state/RX; chưa có `comm_handle` thì không gọi RTOS. Sau khi bind, task drain ring; timeout/poll hữu hạn 1 ms tránh bỏ sót wakeup và kiểm tra watchdog khi không có IRQ. Adapter notification kiểm tra scheduler, chọn FromISR theo IPSR, dùng API task khi callback chạy trong task context.

Giữ bốn task CMSIS priority 40/32/24/16, stack 512 words/task; TIM6 control 1 ms, TIM7 HAL tick, SysTick FreeRTOS. Giữ Robot Manager single-owner, command queue, STOP/heartbeat mailboxes, cache, response/event/fault và telemetry replacement mailboxes.

| Trường hợp | Hành vi |
|---|---|
| Chưa enumerate / chưa DTR | NOT_READY; không dereference class null; giữ frame pending |
| Host đóng COM / DTR falling | Đánh dấu fault/link event, flush RX, task đi qua STOP mailbox; không nhả TX còn live |
| Suspend | Đánh dấu fault, giữ buffer TX; resume cập nhật trạng thái, không giả hoàn tất transfer |
| Reset / DeInit | CDC đóng endpoints trước callback DeInit; BSP nhả ownership, flush RX; task xử lý lỗi qua STOP |
| RX overflow / rearm failure | Counter + fault/quarantine; task bỏ partial frame và yêu cầu STOP |
| TX BUSY / LL submit failure | Retry non-blocking; giữ pending frame; lỗi có diagnostics |
| TX không hoàn tất sau 100 ms | Tăng watchdog counter một lần/transfer, yêu cầu STOP; abort trả BUSY khi stack còn giữ buffer |
| Reconnect + duplicate | Cache/SEQ giữ nguyên; chỉ trả lại response theo baseline, không thực thi lại command |

`bsp_usb_cdc_abort()` **không cưỡng bức hủy transfer**: trả BUSY đến khi callback hoàn tất hoặc reset/deinit thật. Điều này tránh HAL busy-wait hoặc giả giải phóng memory. Nếu Host không đọc và USB cũng không reset, TX có thể tiếp tục pending; khôi phục cần Host đọc lại hoặc bus reset/re-enumeration. Task/Control không bị block. Cần xác minh hành vi này trên Windows thật, đặc biệt đóng COM và suspend trong lúc TX.

VBUS sensing vẫn disabled. Không đảm bảo mọi lần rút cáp đều phát hiện ngay bằng disconnect callback; không coi configured hay DTR là health check. Heartbeat interval 100 ms, timeout safety **500 ms**, ACK/parser/TX timeout **100 ms** giữ nguyên và cần đo trên USB. Safety/stop policy hiện hữu không đổi; USB không cắt PWM trực tiếp. Cache không reset khi reconnect. Host cần giữ normal sequence hoặc retry chính xác request cuối; session semantics chưa được thiết kế lại.

## File thay đổi

So với snapshot đầu phiên:

| Nhóm | File |
|---|---|
| Tạo BSP | `Firmware/BSP/bsp_usb_cdc.c`, `.h` |
| Khôi phục đúng nội dung Git HEAD | `Firmware/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c`, `portmacro.h` |
| Config | `Firmware/Config/hardware_config.h`, `communication_config.h` |
| Task/startup | `Firmware/Tasks/communication_task.c`, `.h`; `Firmware/Core/Src/main.c` |
| Glue generated đã có sẵn đầu phiên | `Firmware/USB_DEVICE/App/usbd_cdc_if.c`; `Firmware/USB_DEVICE/Target/usbd_conf.c` |
| Build/editor | `Firmware/MDK-ARM/Firmware.uvprojx`; `.vscode/c_cpp_properties.json`, `tasks.json` |
| Regression cập nhật | `Firmware/Tests/Unit/run_tests.cmd`, `test_platform_sim.c`, `test_communication_task.c`; `Firmware/Tests/Integration/test_task_pipeline.c` (đổi chú thích transport) |
| Test mới | `Firmware/Tests/Integration/test_usb_cdc.c`, `test_usb_task.c`; `usb_stub/{main.h,FreeRTOS.h,task.h,stm32f4xx.h,stm32f4xx_hal.h,usbd_conf.h,usb_mock.h,usb_mock.c}` |
| Công cụ mới | `Firmware/Tools/check_usb_project.py`; `Firmware/Tests/HostTools/usb_cdc_ping.py` |
| Tài liệu | `README.md`, báo cáo này, context Codex mới trong `Readme/Context/` |
| Loại bỏ khỏi source/build đang dùng | `Firmware/BSP/bsp_uart.c`, `.h`; `Firmware/Tests/Integration/test_uart_dma.c`, `uart_stub/main.h` |

`build/usb_migration_changes.json` là inventory đối chiếu snapshot (được tạo trước báo cáo/context). Không chỉnh Algorithm, Controller, Device, Platform, Application, `shared_data`, Control/Robot/Telemetry tasks hoặc `FreeRTOSConfig.h`; đã đối chiếu byte với snapshot. Không tự xóa thêm HAL DMA/library dùng chung. Những file HAL UART/DMA không liên quan mà CubeMX đã xóa trước phiên không được phục hồi/xóa thêm tùy tiện.

## Ảnh hưởng CubeMX và bảo toàn khi Generate lại

CubeMX đã đổi PLLQ 4→7, thêm USB CDC/PCD/IRQ PA11/PA12 và tắt USART1/DMA IRQ trước phiên. `.ioc` giữ nguyên byte trong phiên. Main timer/GPIO/PWM/encoder setup ngoài phần UART và clock USB vẫn theo baseline. Custom groups/include paths và `FreeRTOSConfig.h` còn nguyên, nhưng hai file port GCC/ARM_CM4F đã bị CubeMX xóa: đã phục hồi từ HEAD, không đổi toolchain/license.

USB files đã có sẵn nhưng chưa track ở đầu phiên: `USB_DEVICE/App/{usb_device,usbd_desc,usbd_cdc_if}.{c,h}`, `USB_DEVICE/Target/usbd_conf.{c,h}`, middleware `Middlewares/ST/STM32_USB_Device_Library/`. Chỉ sửa hai glue `.c`; không patch source vendor.

Các hook RX/init/deinit/DTR/line coding/TX complete/guard/LL submit và suspend/resume nằm trong USER CODE. **Ngoại lệ duy nhất của lần chỉnh sửa này:** bỏ `MX_USB_DEVICE_Init()` ở generated `StartControlTask()` ngoài USER CODE, để USB initialization thuộc Comm Task và không bị gọi hai lần. Khi Generate lại:

1. Giữ USER CODE và custom sources; kiểm tra CubeMX có chèn lại lời gọi vào Control Task không, bỏ lời gọi generated đó, giữ một lời gọi trong Communication Task.
2. Nếu GCC/ARM_CM4F files bị xóa, phục hồi đúng hai file port từ revision đã lưu của dự án; không thay bằng RVDS port.
3. Giữ AC6.24, custom groups/includes, thay `bsp_uart.c` bằng `bsp_usb_cdc.c`, thêm USB App/Target/Core/CDC include paths.
4. Chạy `python Firmware/Tools/check_usb_project.py`, toàn bộ native tests rồi full Keil rebuild. Script audit chỉ đọc, không tự sửa project.

VS Code đã thêm USB include/browse paths, audit/native tasks và đổi build thành full rebuild `-r`, cửa sổ hidden, yêu cầu cả 0 errors và 0 warnings. Không hạ compiler strictness. USB interface giữ line coding 115200 8N1; không dùng baudrate để điều khiển tốc độ USB.

## Kết quả từng nhóm native

Lệnh: `.\Firmware\Tests\Unit\run_tests.cmd`. Log cuối: `build/native_usb.log`. Real `usbd_cdc.c` và generated `usbd_cdc_if.c` được compile trong hai nhóm USB; chỉ hardware/LL và RTOS được mock. Descriptor enumeration, electrical behavior và interrupt interleaving thật không được mô phỏng đầy đủ.

| # | Executable/group | Kết quả |
|---:|---|---|
| 1 | test_algorithm | PASS |
| 2 | test_bsp_math | PASS |
| 3 | test_device | PASS |
| 4 | test_platform_sim | PASS — cấu hình USB thay assert UART |
| 5 | test_joint_controller | PASS |
| 6 | test_communication | PASS — golden CRC/frame, parser, payload |
| 7 | test_state_machine | PASS |
| 8 | test_safety | PASS — gồm communication heartbeat timeout |
| 9 | test_homing | PASS |
| 10 | test_gripper | PASS |
| 11 | test_robot | PASS |
| 12 | test_trajectory_controller | PASS |
| 13 | test_shared_data | PASS — queue/mailboxes/snapshot/control deadline helper |
| 14 | test_communication_task | PASS — STOP, cache, CRC/timeout, retry, errors |
| 15 | test_usb_cdc (thay UART DMA group) | PASS — not-ready, copy/rearm, wrap/overflow, BUSY, lifetime, actual 63/64/128-byte completion/ZLP, submit errors, suspend/resume/DTR/deinit |
| 16 | test_communication_robot | PASS — manager/transport integration và simulation safety |
| 17 | test_task_pipeline | PASS — startup guard, telemetry, STOP/heartbeat/queue/owner |
| 18 | test_usb_task (mới) | PASS — actual transport adapter, pre-task startup, scheduler chưa chạy, ISR/task notify, split/coalesced frame, watchdog, reset trong TX, reconnect duplicate, overflow và STOP |

Native Control integration là phạm vi portable pipeline/manager/deadline helper của baseline; **không chạy scheduler thật hoặc vòng Control Task/TIM6 trên MCU**. Offline kiểm tra codec của Host helper (split/coalesced input, CRC sai, resync) PASS; chưa thực thi serial I/O.

## Keil, Flash/RAM và stack

Full `UV4.exe -r Firmware.uvprojx -o usb_rebuild.log`, target Firmware, ARMCLANG 6.24: 0 errors / 0 warnings. Keil cần chạy ngoài sandbox để thấy device packs đã cài; không thay license/toolchain. Kiểm tra nội dung log thay vì chỉ ExitCode (µVision từng trả 0 cả khi device-pack chưa truy cập được).

| Chỉ số (byte) | Baseline 8.3 | USB CDC 8.4 | Chênh lệch |
|---|---:|---:|---:|
| Code | 47.514 | 57.794 | +10.280 |
| RO data | 654 | 646 | -8 |
| RW data | 16 | 260 | +244 |
| ZI data | 45.024 | 51.628 | +6.604 |
| Flash = Code + RO + RW | 48.184 | **58.700** | **+10.516** |
| RAM = RW + ZI | 45.040 | **51.888** | **+6.848** |

Baseline ARM numbers lấy từ artifacts/log 8.3 đã có và được sao lưu, không phải một fresh rebuild UART MCU trong phiên. USB numbers lấy từ full rebuild mới. Flash khoảng 11,2%/512 KiB. RW region ở SRAM1 có max 112 KiB: dùng 51.888 byte (~45,2%), không dựa vào CCM để đặt buffer. ROM load region 58.704 byte gồm 4 byte alignment padding, khác tổng ROM summary 58.700.

Map: RX ring `0x20003908` (512 B), TX `0x20003CB4` (256 B); USB generated RX/TX buffers đều 2.048 B trong normal SRAM; FreeRTOS heap 32.768 B trong SRAM. MSP 1.024 B; bốn task 2.048 B/task, idle stack 512 B và timer stack 1.024 B theo cấu hình. Không cộng lại task stack vào linker RAM vì đã nằm trong heap.

Call graph linker ước tính Control max depth 1.040 B và Communication 504 B, **có Unknown Stack Size/function pointers**. Không phải chứng minh stack đủ trong mọi trường hợp hoặc WCET; cần `uxTaskGetStackHighWaterMark` và đo MSP/IRQ nesting trên MCU.

Artifacts cuối: `Firmware/MDK-ARM/usb_rebuild.log`, `Firmware/MDK-ARM/Firmware/Firmware.{axf,hex,map,htm}`. HEX SHA-256: `03ed63af2c8ebd6b1d85a3dfbddac2d2a7acce9f31151a3e24a092cd76a21eba`.

## Kiểm thử Windows sau khi người dùng chủ động nạp firmware

Giữ startup guard và actuator chưa enable; xác minh sơ đồ board, PA11/PA12, cổng USB data và VBUS sensing trước. Không tự flash trong phiên này. Sau khi có firmware trên board:

1. Cắm cáp data vào USB MCU, kiểm tra Windows Device Manager → Ports để xác định COM. ST-Link COM không mặc định là CDC PA11/PA12. Nếu không enumerate, kiểm tra data cable/USB wiring/nguồn/48 MHz trước protocol.
2. Cài PySerial và chạy helper từ root:

```powershell
python -m pip install pyserial
python -m serial.tools.list_ports
python Firmware/Tests/HostTools/usb_cdc_ping.py COM5 --seq 0 --count 5
python Firmware/Tests/HostTools/usb_cdc_ping.py COM5 --seq 5 --count 5 --split
```

SEQ 0 chỉ dùng khi chưa có normal request từ boot; điều chỉnh theo cache hiện hữu. Helper báo next normal SEQ khi xong; retry giữ nguyên bytes/SEQ. PING nhận PONG ID `0x82`, payload rỗng, cùng SEQ và CRC hợp lệ, chờ 100 ms/attempt, tối đa ba attempts. Helper không gửi ENABLE/HOME/motion/reset. `--split` chia Host writes, OS vẫn có thể gộp USB packets; không coi đây là đo packet boundary vật lý.

3. Kiểm tra đóng/mở COM, unplug/reconnect, suspend/resume và Host không đọc TX; theo dõi diagnostics bằng debugger. Retry request cuối phải nhận cache response, không tái thực thi command. Không reset MCU/cache chỉ để che sequence conflict.
4. Kiểm tra heartbeat 100 ms/timeout 500 ms trong môi trường simulation hoặc bộ gá an toàn đã được duyệt; PING không thay HEARTBEAT. Đo latency/jitter dưới tải, USB/Control priorities, stack high-water và đường STOP. Native PASS không thay bước này.

Các vấn đề còn mở: wiring/VBUS board, enumeration/driver Windows thật, timing USB, TX pending khi Host ngừng đọc không phát sinh reset, stack/IRQ nesting, session sequence giữa các phiên Host; adapter dịch vụ STM32, calibration và stop/hold tải trọng vẫn là giới hạn baseline.
