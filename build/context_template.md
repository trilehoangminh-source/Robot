# CONTEXT CODEX — Robot RRR 3-DOF — Migration 8.4 USB CDC

- Tạo thực tế: {{TIME}} (Asia/Saigon, UTC+7). File: `{{NAME}}`, UTF-8 Markdown.
- Dự án/root: `D:\STUDY_WITH_ME\HK261\Ki_Thuat_Robot\BTL\Robot`.
- Git branch `main`, HEAD `{{HEAD}}` (`Fix unsupported LaTeX macro in PID equation`). Không commit, push, flash, mở COM thật hoặc enable actuator trong phiên.
- Bộ đếm: **Chat: 1/20**. Chỉ có một yêu cầu chủ động của người dùng (yêu cầu migration qua file đính kèm); AGENTS/environment không tính lượt. Phiên này chưa đủ 20; xuất sớm vì yêu cầu migration đòi bàn giao context. Không reset bộ đếm nếu tiếp tục cùng phiên; chat mới bắt đầu từ 1.
- Nguồn kế thừa: không có CONTEXT_CODEX trước phiên; đã đọc `CONTEXT_CHATGPT_20261128_145905.md` trong thư mục này, README, yêu cầu 8.4 đính kèm và source thực tế. Context ChatGPT là bản học/nghiên cứu, không dùng các giả định UART cũ để override yêu cầu USB mới.

## Mục tiêu và kết quả

Người dùng yêu cầu chuyển toàn bộ Host–STM32 từ USART1 RX/TX DMA sang USB OTG FS CDC sau khi tự Generate CubeMX. Đã triển khai BSP USB, callback glue, Communication Task, build/editor/test configuration, README, report và công cụ smoke test. Binary Protocol V1.0 giữ nguyên. **18/18 native groups PASS**, full Keil **AC6.24 0 errors / 0 warnings**, HEX mới. Chưa kiểm chứng phần cứng.

Tài liệu triển khai/kiểm chứng đầy đủ: `Readme/Experiments/USB_CDC_MIGRATION_8_4.md`. Đây là nơi xem bảng từng regression group, file inventory, architecture, xử lý lỗi, map/stack/memory, hướng dẫn Generate lại và Windows PING/PONG; không cần đọc lại toàn bộ chat.

## Ràng buộc vẫn có hiệu lực

- Không thay toolchain/license; không flash/actuator/push khi chưa được yêu cầu. Không tự sửa tài liệu quản lý hoặc commit; README/report/context lần này được yêu cầu rõ.
- Không reset hard/force push/ghi đè thay đổi người dùng. Working tree lúc vào đã dirty do CubeMX, hàng trăm thay đổi Drivers/generated. Giữ nguyên các thay đổi đó trừ sửa cần thiết dưới đây.
- MCU STM32F407VET6, HSE8 MHz, PLL M8 N336 P2 **Q7**, SYS168 MHz, APB1 timer84 MHz/APB2 timer168 MHz, USB48 MHz/FS12 Mbps; PA11 DM/PA12 DP. Device-only CDC, VBUS sensing/SOF/low-power/LPM disabled. `.ioc` không đổi byte trong phiên.
- IRQ TIM6=5, USB=6, TIM7=15. SysTick/FreeRTOS giữ nguyên. Task CMSIS priorities Control40/Comm32/Robot24/Telemetry16; 512 words/task, 1 ms/event-driven/10 ms/20 ms. Heap32768 B, tick1 kHz.
- Robot Manager/actuator single-owner Control; queue/STOP/heartbeat/cache/ACK/NACK/telemetry/event/fault policy giữ nguyên. `SET_JOINT` NOT_IMPLEMENTED; trajectory start simulation-only. Startup guard chưa bind manager/config thì Control suspend/TIM6 không start, Comm chỉ PING/GET_INFO tĩnh và NACK_BUSY cho command phụ thuộc manager. Không bypass guard.
- Protocol `AA55|VER|ID|SEQ|LEN|payload|CRC16 LE`, 128-byte max payload, CRC CCITT-FALSE, little-endian, sequence/retry và capacity128 giữ nguyên. Timeout ACK/parser/TX100 ms, heartbeat interval100 ms, Safety timeout500 ms. Timing USB chưa đo.

## Thực hiện và quyết định

- Thêm `Firmware/BSP/bsp_usb_cdc.{c,h}`: ring512 B/511 usable, static TX256 B word-aligned, status/counters, DTR/configure/suspend/resume/deinit, callback notify. USB IRQ được mask riêng + memory barriers; không volatile-only, không mask TIM6 để copy USB. Read tối đa64 B, RX budget256 B/lượt.
- RX callback copy trước rearm; overflow bỏ packet mới và quarantine stream, không ghi đè unread data. Task reset parser và STOP qua mailbox. Rearm custom helper dùng LL API tương đương FS `USBD_CDC_ReceivePacket`, vì helper vendor bỏ qua LL errors.
- TX Comm single-owner, copy static buffer, BUSY/NOT_READY retry nonblocking. `CDC_Transmit_FS` USER CODE giữ `TxState`/`total_length` và submit LL trực tiếp để propagate status, tương đương convenience API cho FS/non-composite. Vendor DataIn thật có callback TransmitCplt và extra ZLP cho64/128 B; chỉ nhả ownership sau callback cuối.
- **Abort cố ý không cưỡng bức hủy live USB**: BSP trả BUSY đến complete/reset/deinit, không giả nhả pointer, không HAL polling/wait. Watchdog100 ms tăng counter một lần/transfer và STOP mailbox. TX có thể pending nếu Host không đọc và không bus reset; Host đọc lại hoặc reset/re-enumerate để phục hồi. Giới hạn này cần thử Windows thật.
- DTR close/suspend đánh dấu lỗi/STOP nhưng không giải phóng TX còn được stack giữ; class DeInit sau close endpoints nhả TX. VBUS disabled nên không đảm bảo phát hiện mọi unplug ngay. Heartbeat500 ms độc lập, configured/DTR không chứng minh Host active.
- Không clear sequence cache hoặc replay motion khi reconnect; cache response vẫn dùng lại. Host giữ next normal SEQ hoặc retry request cuối. Session semantics giữa Host mới và MCU cũ chưa thiết kế lại.
- USB init bị CubeMX chèn ở StartControlTask ngoài USER CODE: đã bỏ, gọi một lần trong communication_task_run sau BSP init. Callback sớm chỉ buffer khi chưa có task handle; notify kiểm scheduler + IPSR để chọn task API/FromISR. Poll1 ms phục vụ parser/watchdog và early-event recovery.
- CubeMX xóa GCC/ARM_CM4F `port.c`, `portmacro.h`: khôi phục đúng Git HEAD, không dùng RVDS. Custom groups/AC6/include paths còn sẵn. PWM/encoder/GPIO/TIM6/TIM7, FreeRTOSConfig và các tầng khác được đối chiếu source.
- `hardware_config.h` có năm chú thích `#...` do người dùng sửa khiến MSVC lỗi: đổi sang C comments, giữ nội dung/giá trị; đổi UART defines sang USB pin/clock/priority. `COMM_USB_LINE_CODING_BAUD` thay COMM_UART_BAUD.
- Xóa source cũ `BSP/bsp_uart.c/.h`, `Tests/Integration/test_uart_dma.c`, `uart_stub/main.h` khỏi working source/build; tất cả còn trong Git HEAD và backup. Không tự xóa HAL DMA dùng chung. Thay group test UART bằng real CDC class + glue/hardware mocks.
- `.vscode`: USB includes/browse, full rebuild -r + hidden process + regex0errors/0warnings, audit/native tasks. Thêm `Firmware/Tools/check_usb_project.py` read-only audit.

## File map và kiểm thử

- Chính: `Firmware/BSP/bsp_usb_cdc.{c,h}`, `Tasks/communication_task.{c,h}`, `Config/{hardware_config,communication_config}.h`, `USB_DEVICE/App/usbd_cdc_if.c`, `USB_DEVICE/Target/usbd_conf.c`, `Core/Src/main.c`, `MDK-ARM/Firmware.uvprojx`.
- Test: `Tests/Unit/run_tests.cmd`, `test_platform_sim.c`, `test_communication_task.c`, `Tests/Integration/test_task_pipeline.c`, mới `test_usb_cdc.c`, `test_usb_task.c` và `usb_stub/`.
- Helper: `Firmware/Tests/HostTools/usb_cdc_ping.py`; chỉ PING, không gửi command actuator, chưa mở COM. Offline codec checks và CLI help PASS. PySerial dependency do người dùng cài trước khi chạy.
- `Algorithm`, `Controller`, `Application`, `Device`, `Platform`, `FreeRTOSConfig.h`, `shared_data.c`, `control_task.c`, `robot_task.c`, `telemetry_task.c`, `.ioc` **byte-identical** so với incoming snapshot.
- Native 18 groups: algorithm, bsp_math, device, platform_sim, joint_controller, communication, state_machine, safety, homing, gripper, robot, trajectory_controller, shared_data, communication_task, usb_cdc, communication_robot, task_pipeline, usb_task: **tất cả PASS /W4 /WX**. Native USB dùng actual vendor usbd_cdc.c và generated glue, mock LL/hardware/RTOS; chưa chứng minh interrupt races/timing thực. Control integration ở phạm vi baseline portable pipeline/manager/deadline helper, không chạy scheduler/Control TIM6 thực.
- Kiểm USB: chưa ready/null class, split/coalesced frames, copy-before-rearm, wrap/overflow, CRC/parser timeout, BUSY/LLfail/retry, static TX lifetime, actual DataIn63/64/128/ZLP, suspend/resume/DTRclose, deinit/reset TX, reconnect duplicate, STOP/heartbeat, early callbacks before task/scheduler và normal/ISR notifications.
- Native log `build/native_usb.log`. Audit76 active sources PASS. Baseline17 groups chạy lại isolated sau chỉ sửa C comments PASS: `build/native_baseline_syntax_fixed.log`; baseline lỗi gốc `build/native_baseline.log`.
- Keil full rebuild `UV4 -r Firmware.uvprojx -o usb_rebuild.log`, CompilerV6.24, 0/0, HEX. Sandbox không thấy device pack, chạy escalated thành công, không sửa license. UV4 có thể exit0 cả khi lỗi preflight, vì vậy luôn đọc log và assert0/0.
- Artifacts `Firmware/MDK-ARM/usb_rebuild.log`, `Firmware/Firmware.{axf,hex,map,htm}` dưới MDK-ARM. Flash58700 B, RAM51888 B; Code57794 RO646 RW260 ZI51628. Baseline artifacts8.3 Code47514 RO654 RW16 ZI45024 → Flash48184/RAM45040; tăng10516/6848 B. Baseline ARM numbers lấy từ log có sẵn, không fresh UART rebuild trong phiên.
- Map ring0x20003908/512 B, TX0x20003cb4/256 B normal SRAM. Linker IRAM1 max112KiB, dùng51888 B (~45,2%). Flash~11,2%/512KiB. Load region58704 B gồm4 B alignment. Heap32768/MSP1024, task stacks không cộng lại vì cấp từ heap. Linker callgraph Control1040 B/Comm504 B **+ Unknown**; chưa đo high-water/IRQ nesting/WCET.
- HEX SHA256 `03ed63af2c8ebd6b1d85a3dfbddac2d2a7acce9f31151a3e24a092cd76a21eba`.

## Backup, Git và Generate lại

Backup trước edits `build/usb_migration_baseline_20261129_100149/`: ZIP1338 files, binary patch, status/head và old map/log/HEX. Root build ignored. Đối chiếu file chọn lọc trong thư mục riêng để rollback; không extract đè toàn repo. Working changes vẫn chưa commit; initial CubeMX Drivers deletions/modifications giữ nguyên. Restored FreeRTOS port nội dung Git không đổi (status có thể hiện M do newline/index metadata; diff không có semantic change).

Sau Generate: giữ USER CODE; bỏ lại MX_USB_DEVICE_Init tự chèn trong ControlTask, giữ một call trong Comm; phục hồi port GCC từ revision dự án nếu CubeMX xóa; giữ AC6/custom groups/includes và USB BSP source thay UART. Chạy audit→native→full Keil rebuild. Ngoại lệ generated ngoài USER CODE chỉ là việc bỏ init trong ControlTask, lý do/cách bảo toàn có trong report. Không thay thông số CubeMX đã chốt.

## Nghiên cứu/học tập kế thừa và việc tiếp theo

Không có bài học lý thuyết mới ngoài giải thích quyết định migration RX/TX/ownership/ZLP/synchronization và kiểm chứng. Context ChatGPT trước ghi người dùng đã học xong bốn Config, dự định học BSP từ bsp_status/bsp_pwm; MuJoCo SIL tạm hoãn, simulation adapters giữ để test. Lộ trình học Config→BSP→Device→Platform→Algorithm→Controller→Application→Communication→Tasks→main vẫn dùng được, nhưng bài UART và PLLQ4 nay đã lỗi thời; thay USB CDC/Q7. Không tự tiếp tục task học thay yêu cầu triển khai hiện tại.

Ưu tiên tiếp: người dùng chủ động kiểm board USB wiring/VBUS/cáp data, nạp firmware khi họ yêu cầu, Device Manager COM, chạy PING helper đúng sequence (báo cáo có lệnh), thử close/open/unplug/suspend/TX pending với actuator disabled. Kiểm heartbeat500 ms, latency/jitter/stack trên MCU sau khi có setup an toàn. Chưa có Windows enumeration/hardware evidence. Adapter STM32 service, calibration/CPR/polarities/limits, homing collision, stop/hold gravity J2/J3, E-stop/IWDG/tuning còn là blockers baseline, không thuộc migration này.
