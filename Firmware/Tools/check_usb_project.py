"""Read-only audit after CubeMX generation. Run from any working directory."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[2]
fw = root / 'Firmware'
project = fw / 'MDK-ARM/Firmware.uvprojx'
tree = ET.parse(project)
sources = [n.text for n in tree.findall('.//FilePath')]
assert all((project.parent / p).is_file() for p in sources), 'Missing project source'
assert len(sources) == len(set(sources)), 'Duplicate source entry'
assert any('bsp_usb_cdc.c' in p for p in sources)
assert not any('uart' in p.lower() for p in sources), 'UART still in active build'
assert tree.find('.//pCCUsed').text == '6240000::V6.24::ARMCLANG'
assert tree.find('.//uAC6').text == '1'
for n in ('port.c', 'portmacro.h'):
    assert (fw / 'Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F' / n).is_file(), 'Restore AC6 port from version control'
target_includes = tree.findall('.//TargetArmAds/Cads/VariousControls/IncludePath')
assert target_includes, 'Missing target compiler include configuration'
# Empty per-file IncludePath elements emitted by Keil inherit target settings.
# Validate target defaults, rather than treating inherited file options as targets.
for n in target_includes:
    assert n.text, 'Missing target include paths'
    for part in ('../BSP','../Tasks','../USB_DEVICE/App','../USB_DEVICE/Target',
                 '../Middlewares/ST/STM32_USB_Device_Library/Core/Inc',
                 '../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc',
                 '../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F'):
        assert part in n.text.split(';'), f'Missing include {part}'
main = (fw / 'Core/Src/main.c').read_text()
comm = (fw / 'Tasks/communication_task.c').read_text()
assert 'MX_USB_DEVICE_Init();' not in main, 'CubeMX inserted USB init in ControlTask; remove it, Comm owns init'
assert comm.count('MX_USB_DEVICE_Init();') == 1
assert 'PLLM = 8;' in main and 'PLLN = 336;' in main and 'PLLQ = 7;' in main
assert 'RCC_PLLP_DIV2' in main
for file in ('Core/Src/main.c','Core/Src/stm32f4xx_it.c','Core/Src/stm32f4xx_hal_msp.c','Tasks/communication_task.c'):
    s=(fw / file).read_text()
    assert not re.search(r'huart1|HAL_UART_|USART1_IRQn|DMA2_Stream[27]_IRQn',s), file
conf=(fw / 'USB_DEVICE/Target/usbd_conf.c').read_text()
assert 'HAL_NVIC_SetPriority(OTG_FS_IRQn, 6, 0)' in conf
for setting in ('dma_enable','Sof_enable','low_power_enable','lpm_enable','vbus_sensing_enable'):
    assert f'Init.{setting} = DISABLE' in conf
assert 'bsp_usb_cdc_on_suspend();' in conf and 'bsp_usb_cdc_on_resume();' in conf
cdc=(fw / 'USB_DEVICE/App/usbd_cdc_if.c').read_text()
for hook in ('on_configure','on_deinit','on_receive','on_control_line','on_transmit_complete'):
    assert f'bsp_usb_cdc_{hook}(' in cdc, f'Missing CDC hook {hook}'
assert 'bsp_usb_cdc_rearm()' in cdc
rtos=(fw / 'Core/Inc/FreeRTOSConfig.h').read_text()
for name,value in (('configTOTAL_HEAP_SIZE','32768'),('configTICK_RATE_HZ','1000'),
                   ('configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY','5'),('configCHECK_FOR_STACK_OVERFLOW','2')):
    assert re.search(r'#define\s+'+name+r'[^\n]*\b'+value+r'\b',rtos), name
assert main.count('.stack_size = 512 * 4')==4
for priority in ('High','AboveNormal','Normal','BelowNormal'):
    assert f'osPriority{priority},' in main
print(f'USB project audit: PASS; {len(sources)} active source files, AC6.24, paths/startup/IRQ/clock/tasks verified')
