# J1B11 — Audit và sửa UART PING timeout

Ngày 2026-11-30, Asia/Saigon. Root Robot; branch refactor/HEAD4699679c0aa5dcf1ee28abac0aabdaf8db673b30. Kế thừa AGENTS của user, context `Readme/Context/CONTEXT_CODEX_20261129_152728.md`, báo cáo `J1B10_VELOCITY_PI_HARDWARE_TUNING.md`, `J1B11_CASCADE_POSITION_HARDWARE_BENCH.md` và source/map thực tế. Working tree có thay đổi chưa commit từ trước; không revert/reset/ghi đè các source đó. Không flash, mở COM, chạy motor, commit/push/merge.

## Kết luận và bằng chứng

**Xác định lỗi source/map đủ gây mất toàn bộ PING RX trên artifact J1B11 trước sửa:** UART DMA address validator chỉ cho SRAM1, trong khi linker đã chuyển RX DMA buffer vào SRAM2.

`Firmware/BSP/bsp_uart.c`, hàm `dma_sram_buffer()` cũ:

```c
start >= 0x20000000UL && start < 0x2001C000UL &&
length <= 0x2001C000UL - start
```

Map trước sửa và map rebuild sau sửa đều cho:

| Object | Address | Size | Policy cũ |
|---|---|---:|---|
| rx_dma |0x2001C480|256|reject trước HAL RX start |
| tx_dma |0x2000FAB0|256|accept |
| ucHeap |0x2000FBB0|32768|SRAM1, end0x20017BB0 |

J1B10 report/map có RX DMA0x2000DBFC thuộc SRAM1 nên không chạm lỗi này. Khi trace tăng48000→56000B cùng các cấu trúc position, layout đổi; không phải bằng chứng tổng RAM hoặc FreeRTOS heap hết. SRAM2 0x2001C000..0x2001FFFF vẫn là regular DMA-accessible SRAM của target F407, không CCM.

`bsp_uart_start_rx()` kiểm buffer trước `HAL_UARTEx_ReceiveToIdle_DMA`. Với RX address0x2001C480, validator cũ false nên trả `BSP_NOT_READY`; không bật DMA RX. `communication_uart_step()` thử start RX lại khi rx_active=false, nhưng bỏ qua return code; vòng lặp tiếp tục lặp lại cùng rejection. Parser không có bytes nên PING không đến dispatcher. TX buffer hợp lệ không giúp khi PING chưa được nhận.

Đây là lỗi deterministic từ source và linked image. Chưa đọc trạng thái MCU bằng debugger hoặc xác nhận round-trip PONG sau nạp bản sửa; vẫn cần user tự verify hardware đúng image. Không suy luận mọi giả thuyết startup khác đều đã được loại trừ trên board thật.

Backup forensic không đè source:

- `build/j1b11_ping_before.map`
- `build/j1b11_ping_before.hex`, hash bản lỗi D761BBE9B5A7569855DB5E0840D569EBA7861ACD6CF2FECEB02EE038DD6C5327.

## Sửa và scope

- `Firmware/BSP/bsp_uart.c`: riêng `J1_BENCH_ENABLED`, dùng helper kiểm toàn SRAM1+SRAM2: [0x20000000,0x20020000), full buffer không vượt end. Giữ nguyên production branch để đáp ứng HEX production không đổi. Không bỏ kiểm tra memory, không cho CCM/Flash/peripheral hoặc overflow.
- Mới `Firmware/BSP/bsp_uart_memory.h`: portable integer range predicate, length>0 và kiểm bằng subtraction tránh overflow.
- Mới `Firmware/Tests/Unit/test_uart_memory.c`: test SRAM1/2, chính địa chỉ gây lỗi, end boundary, out-of-range, CCM/Flash/peripheral, zero length và wrap/overflow.
- `Firmware/Tests/Unit/run_j1_tests.cmd`: chạy test mới /W4 /WX.
- `Firmware/Tools/check_j1_project.py`: kiểm actual map rx_dma/tx_dma và source sử dụng helper bench; tránh chỉ tin native mock.
- Báo cáo này: `Readme/Experiments/J1B11_UART_PING_TIMEOUT_AUDIT.md`.

Các UART native mocks cũ dùng `BSP_UART_HOST_TEST`, cố ý cho host virtual addresses hợp lệ; do đó không kiểm được linked ARM address-policy mismatch này. Test mới chạy range predicate bằng địa chỉ vật lý dạng số, không dereference hoặc bypass bằng host pointer. Map audit bổ sung actual placement.

Production vẫn giữ binary/policy hiện hành; DMA buffers của image production hiện hữu thuộc SRAM1. Không thay production protocol, timeouts, CRC/SEQ hoặc bất kỳ gain/estimator/control logic nào. Sa=.1, velocity PI=.18032/2.47229, position P default2.0 giữ nguyên. Version/probe vẫn J1B11, tương thích Host hiện tại.

## Audit các đường còn lại

| Hạng mục | Bằng chứng static/build; giới hạn |
|---|---|
| Startup/HAL | main: HAL_Init→PB7 marker→clock→GPIO/DMA/TIM→USART1→kernel. Không đổi startup sequence trong fix. PB7 HIGH chỉ chứng minh entry sớm. |
| Scheduler/tasks | osKernelInitialize, osThreadNew4tasks, osKernelStart thực sự có trong source. Creation returns chưa được main kiểm lỗi; cần xem4handles trên hardware nếu còn lỗi. Không khẳng định task creation thành công chỉ từ build. |
| Heap | configTOTAL_HEAP_SIZE32768, static ucHeap riêng giữ nguyên, không bị trace chiếm trừ khỏi reserved heap. Task stacks4K+3x2K=10240B, idle512B/timer1024B, còn TCB/queue/alloc overhead chưa đo thực tế. Không có evidence malloc failure. |
| Stack/hooks/assert | Control4096/Comm2048, static Control2072+unknown. Comm entry472+unknown callback; receive max736+unknown, không coi tổng là stack proof. Hooks malloc/overflow hiện có nhưng body rỗng; breakpoint cần thiết nếu bị gọi. configASSERT disables interrupts/loops. Không sửa hooks production trong scope này. |
| Linker | RW_IRAM1 100368B, RW_IRAM2 2064B, tổng102432B trong128KiB; SRAM2 có RX DMA là hợp lệ vật lý, lỗi là policy cũ. Scatter loader chuẩn xử lý hai regions; chưa có evidence scatter/startup failure. |
| Idle bench | Trước ARM không chạy position/PI/KF capture. Tăng trace là static BSS/layout, không chứng minh control starvation. Native startup/UART/task mocks pass, không thay debugger evidence. |
| UART/DMA/IRQ | PA9/PA10 USART1 1152008N1, DMA2Stream2RX circular/Stream7TX normal, IRQ6, callbacks giữ nguyên. RX guard rejection xảy ra trước HAL call; phù hợp missing RX IRQ/callback. |
| PING | ID01→PONG82, BinaryV1, CRC16/SEQ giữ. receive() còn trả PONG tĩnh nếu control startup blocked; không cần ARM/position state để trả PONG. Sequence conflict thông thường trả NACK, không giải thích silent timeout này. |
| Host | PING diễn ra trước B11 probe/mode/confirmation. B11 magic mismatch sẽ lỗi sau PONG; không thể giải thích timeout tại PING. Parser/request timeouts không đổi. |
| Project |71bench/66production sources, target/HEX path đúng, AC6.24/strict bench FP/ST-Link settings auditPASS. User vẫn phải chọn đúng target/nạp verify đúng image. |

## Build và regression

-18native groups PASS: `build/j1b11_ping_native.log`.
- J1 core/KF/PI/position,63runtime scenarios và DMA memory regression PASS: `build/j1b11_ping_j1.log`.
-47Python tests PASS: `build/j1b11_ping_python.log` (fake serial, không COM).
- UART/project/map audits PASS; diff checkPASS.
- Full Keil AC6.24 J1_Bench và Production:0errors/0warnings.

| Target | Code | RO | RW | ZI | RAM |
|---|---:|---:|---:|---:|---:|
| J1_Bench |66900|696|16|102416|102432 |
| Production |50334|654|16|44976|44992 |

RAM/heap giữ nguyên; bench Code giảm8B do integer bound code generation. Không tăng timeout/heap/stack/trace hoặc giảm safety để chữa triệu chứng.

Logs:

- `Firmware/MDK-ARM/J1_Bench_ping_fix_rebuild.log`
- `Firmware/MDK-ARM/Firmware_ping_fix_rebuild.log`

HEX bench mới: `Firmware/MDK-ARM/J1_Bench/J1_Bench.hex`, SHA256 **16C96C09E6BD06309C5F6CA2619A65BFF905D9F785B30AC9D32BEB047269A01C**.

Production: `Firmware/MDK-ARM/Firmware/Firmware.hex`, SHA256 trước/sau **9208F5F22F97B4B155A472C91D9FAF302C736A2E78A01A9157284CF61E02D70B**, byte-identical.

## Hardware smoke gate — chưa chạy bởi Codex

Tắt nguồn motor. User tự nạp/Verify J1_Bench qua Keil/ST-LinkSWD, reset MCU, không ARM. Lệnh này chỉ PING và heartbeat, không probe motion hoặc START:

```powershell
python Firmware/Tests/HostTools/j1_smoke.py COM11 --seq 0 --ping-only
```

Kỳ vọng PING/PONG verified, nextSEQ1, process thoát/COM đóng. Reset MCU trước bài kiểm giao tiếp lặp để dùng seq0:

```powershell
python Firmware/Tests/HostTools/uart_ping.py COM11 --seq 0 --count 5 --split
```

Không tiếp tục position-control trước khi round-trip đơn/lặp/fragmented thành công. Không tăng UART timeout để thử ép pass. PONG chỉ xác nhận giao tiếp cơ bản, chưa chứng minh toàn bộ motion/control timing hardware.

## Keil debugger nếu vẫn không PONG

Motor power OFF, dùng debug đúng AXF của build mới; breakpoint làm mất real-time nên không debug với motor đang cấp nguồn. Các symbols dưới có source thực; static/optimized function có thể cần breakpoint theo dòng source thay cho tên.

1. `main` (`Core/Src/main.c`): nếu không hit, kiểm BOOT0/reset/vector/image/Download Verify; PB7 không thay thế bước này. Nếu HardFault trước main, kiểm PC/LR/MSP, SCB CFSR/HFSR/BFAR/MMFAR và scatter/startup.
2. `Error_Handler` (main.c), `HardFault_Handler` (stm32f4xx_it.c), `vApplicationMallocFailedHook`/`vApplicationStackOverflowHook` (freertos.c). Ghi call stack; hooks rỗng không chứng minh không có lỗi nếu không đặt breakpoint.
3. Dòng sau4osThreadNew hoặc `osKernelStart`: xem ControlTaskHandle/CommTaskHandle/RobotTaskHandle/TelemetryTaskHandle khácNULL. `osKernelInitialize` returnosOK; nếu allocation fail xem `pvPortMalloc`, static heap_4.c `xFreeBytesRemaining`, `xMinimumEverFreeBytesRemaining` qua source debugger. Không đoán free heap từ map.
4. Scheduler symbols `osKernelStart`, `vTaskStartScheduler`, `xPortStartScheduler` thực sự có trong CMSIS/FreeRTOS sources. Xem nếu main chạy vào while(1) sau osKernelStart tức scheduler không chạy như mong đợi.
5. `StartCommTask`→`communication_task_run`→`communication_uart_initialize`→`communication_uart_step`. Kiểm init returntrue; không suspend hoặc starvation. Control chỉ idle/encoder trước ARM.
6. `bsp_uart_start_rx`: xem &rx_dma[0], sizeof256, guard true cho SRAM1/2; huart1.Instance=USART1, hdmarx/hdmatx nonNULL, modecircular/normal. Step qua `HAL_UARTEx_ReceiveToIdle_DMA`; expectedHAL_OK. Xem `rx_active=true`, DMA RX EN và NDTR. Trước sửa map đang xét trả BSP_NOT_READY ngay ở guard; không đến HAL.
7. `USART1_IRQHandler`, `DMA2_Stream2_IRQHandler`, `HAL_UARTEx_RxEventCallback` (BSP): khi gửi PING, breakpoint/counters DMA NDTR phải thay đổi. Nếu RX start thành công nhưng không bytes thì kiểm wiring CP2102TX→PA10, RX←PA9, commonGND, COM11, logic3.3V, USART clock/IRQ priority. Không sửa gain.
8. `receive` trong Tasks/communication_task.c và `command_decode`: frameid1/seq0/length0, CRC valid; xem shared command hoặc static PONG fallback. Nếu receive không hit nhưng raw bytes có thì kiểm parser buffer/CRC/version.
9. PING branch trong `j1_bench_run` hoặc fallback receive; `communication_poll`/`frame_encode`/`bsp_uart_write`/`HAL_UART_Transmit_DMA`, sau đó `DMA2_Stream7_IRQHandler` và `HAL_UART_TxCpltCallback`. Xem tx_busy/fault/aborting, queued response và byte length8 của PONG.

Nếu RX gate đã pass nhưng vẫn không PONG, gửi returncode/startup handles, PC/callstack khi fault, UART/DMA states/NDTR và có hit callback/receive/TX completion hay không. Đó là hypotheses còn cần debugger; static/native/build không thể thay hardware confirmation. Không tự động debug/flash hoặc mở COM trong phiên này.
