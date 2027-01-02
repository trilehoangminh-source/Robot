from pathlib import Path
p=Path('README.md');s=p.read_text(encoding='utf-8')
changes={
'giao thức UART nhị phân':'giao thức nhị phân qua USB CDC',
'và UART |':'và USB CDC |',
'một MCU và UART DMA':'một MCU và USB CDC',
'frame DMA đang truyền':'frame USB đang truyền',
'## 6. UART Binary Protocol V1.0':'## 6. Binary Protocol V1.0 qua USB CDC',
'USART1, 115200 bps, 8N1, full-duplex, RX circular DMA và TX DMA.':'USB OTG FS CDC (12 Mbps), PA11 DM / PA12 DP, Virtual COM qua PySerial. Line coding 115200 8N1 không quyết định tốc độ USB vật lý; DTR mở đường dữ liệu, không thay heartbeat. RX ring 512 byte, TX static 256 byte; Comm Task là owner TX duy nhất.',
'Hai loại telemetry cùng bật dùng 4.500 byte/s (khoảng 39,1% băng thông TX lý thuyết 115200 8N1), chưa tính response/event và overhead thời gian thực.':'Hai loại telemetry cùng bật dùng 4.500 byte/s, chưa tính response/event và overhead USB/RTOS. Timeout 100/500 ms giữ từ baseline và cần đo lại trên USB thật.',
'| UART | USART1 PA9 TX, PA10 RX; DMA2 Stream2 RX / Stream7 TX, Channel 4 |':'| USB CDC | PA11 DM / PA12 DP; USB clock 48 MHz, FS 12 Mbps; IRQ 6; VBUS sensing disabled |',
'# UART DMA mock, robot và task pipeline':'# USB CDC mock, robot và task pipeline',
'Shared Data, UART DMA mock và task pipeline':'Shared Data, CDC middleware với hardware/RTOS mock và task pipeline',
'| UART Protocol / Communication | Đã triển khai, native tests và DMA mock |':'| USB CDC / Binary Protocol V1.0 | Migration 8.4; native tests, MCU build; chưa thử USB thật |',
'### Kết quả build/test đã báo cáo (27/11/2026)':'Xem [báo cáo migration USB CDC 8.4](Readme/Experiments/USB_CDC_MIGRATION_8_4.md) để biết kết quả hiện tại, thay đổi source, BUSY/disconnect, regenerate và hướng dẫn Windows PING/PONG. Sau Generate Code, chạy `python Firmware/Tools/check_usb_project.py` trước native tests và Keil rebuild.\n\n### Baseline 8.3 trước migration (27/11/2026)',
}
for a,b in changes.items():s=s.replace(a,b)
p.write_text(s,encoding='utf-8')
