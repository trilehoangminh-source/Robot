"""Read-only active UART/SWD project audit after CubeMX generation."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

fw = Path(__file__).resolve().parents[1]
mdk = fw / 'MDK-ARM'
for name in ('Firmware', 'J1_Bench'):
    tree = ET.parse(mdk / f'{name}.uvprojx')
    sources = [n.text for n in tree.findall('.//FilePath')]
    assert len(sources) == len(set(sources)), 'Duplicate source'
    assert all((mdk / p).is_file() for p in sources), 'Missing source'
    assert any('bsp_uart.c' in p for p in sources)
    assert any('hal_uart.c' in p for p in sources)
    assert not any(re.search(r'usb|pcd', p, re.I) for p in sources), 'USB active'
    assert tree.findtext('.//pCCUsed') == '6240000::V6.24::ARMCLANG'
    assert tree.findtext('.//uAC6') == '1'
    assert tree.findtext('.//CreateHexFile') == '1'
    assert tree.findtext('.//Utilities/Flash2') == r'STLink\ST-LINKIII-KEIL_SWO.dll'
    for n in tree.findall('.//TargetArmAds/Cads/VariousControls/IncludePath'):
        assert n.text and not re.search(r'USB_DEVICE|STM32_USB', n.text)
        for part in ('../BSP', '../Tasks', '../Communication', '../Config',
                     '../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F'):
            assert part in n.text.split(';')
    options = ET.parse(mdk / f'{name}.uvoptx')
    assert options.findtext('.//DebugOpt/pMon') == r'STLink\ST-LINKIII-KEIL_SWO.dll'
    registry = options.findtext('.//TargetDriverDllRegistry/SetRegEntry[Key="ST-LINKIII-KEIL_SWO"]/Name')
    # uVision rewrites this registry after a real ST-Link session and may
    # omit the descriptive DP name. Do not require template-only text.
    assert registry and 'STM32F4xx_512.FLM' in registry
    assert '-FS08000000 -FL080000' in registry
    print(f'{name}: {len(sources)} sources, AC6.24, HEX, UART, ST-Link/SWD/512KiB PASS')
for name in ('port.c', 'portmacro.h'):
    assert (fw / 'Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F' / name).is_file()
main = (fw / 'Core/Src/main.c').read_text()
assert main.index('  MX_DMA_Init();') < main.index('  MX_USART1_UART_Init();')
assert 'usb' not in main.lower(), 'USB dependency left in main'
for s in ('PLLM = 8;', 'PLLN = 336;', 'PLLQ = 7;', 'RCC_PLLP_DIV2',
          'BaudRate = 115200;', 'UART_WORDLENGTH_8B', 'UART_STOPBITS_1',
          'UART_PARITY_NONE', 'UART_MODE_TX_RX', 'UART_HWCONTROL_NONE', 'UART_OVERSAMPLING_16',
          'htim1.Init.Period = 8399;', 'htim2.Init.Period = 4294967295;',
          'htim6.Init.Prescaler = 83;', 'htim6.Init.Period = 999;'):
    assert s in main, s
assert main.count('.stack_size = 512 * 4') == 4
for priority in ('High', 'AboveNormal', 'Normal', 'BelowNormal'):
    assert f'osPriority{priority},' in main
msp = (fw / 'Core/Src/stm32f4xx_hal_msp.c').read_text()
for s in ('DMA2_Stream2', 'DMA2_Stream7', 'DMA_CHANNEL_4', 'DMA_CIRCULAR', 'DMA_NORMAL',
          'DMA_PRIORITY_HIGH', 'DMA_PRIORITY_MEDIUM', 'GPIO_PIN_9|GPIO_PIN_10',
          'HAL_NVIC_SetPriority(USART1_IRQn, 6, 0)'):
    assert s in msp, s
for irq in ('DMA2_Stream2', 'DMA2_Stream7'):
    assert f'HAL_NVIC_SetPriority({irq}_IRQn, 6, 0)' in main
it = (fw / 'Core/Src/stm32f4xx_it.c').read_text()
assert 'bsp_uart_rx_dma_irq_check();' in it and 'OTG_FS_IRQHandler' not in it
ioc = (fw / 'Firmware.ioc').read_text()
assert 'USB' not in ioc and 'PA9.Signal=USART1_TX' in ioc and 'PA10.Signal=USART1_RX' in ioc
assert 'PA13.Signal=SYS_JTMS-SWDIO' in ioc and 'PA14.Signal=SYS_JTCK-SWCLK' in ioc
rtos = (fw / 'Core/Inc/FreeRTOSConfig.h').read_text()
for name, value in (('configTOTAL_HEAP_SIZE', '32768'), ('configTICK_RATE_HZ', '1000'),
                    ('configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY', '5'), ('configCHECK_FOR_STACK_OVERFLOW', '2')):
    assert re.search(r'#define\s+' + name + r'[^\n]*\b' + value + r'\b', rtos), name
print('UART/clock/DMA/IRQ/RTOS/startup configuration audit: PASS')
