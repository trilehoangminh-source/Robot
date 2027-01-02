"""Read-only audit of bench isolation and project/source configuration."""
from pathlib import Path
import xml.etree.ElementTree as ET

fw = Path(__file__).resolve().parents[1]
mdk = fw / 'MDK-ARM'
prod = ET.parse(mdk / 'Firmware.uvprojx')
bench = ET.parse(mdk / 'J1_Bench.uvprojx')
assert prod.find('.//TargetName').text == 'Firmware'
assert bench.find('.//TargetName').text == 'J1_Bench'
assert bench.find('.//OutputDirectory').text == 'J1_Bench\\'
assert bench.find('.//OutputName').text == 'J1_Bench'
assert bench.find('.//CreateHexFile').text == '1'
assert 'J1_BENCH_ENABLED' not in ''.join(n.text or '' for n in prod.findall('.//Define'))
assert 'J1_BENCH_ENABLED=1' in bench.find('.//TargetArmAds/Cads/VariousControls/Define').text
prod_sources = [n.text for n in prod.findall('.//FilePath')]
bench_sources = [n.text for n in bench.findall('.//FilePath')]
assert len(bench_sources) == len(set(bench_sources))
assert set(bench_sources) - set(prod_sources) == {
    '../HardwareTests/J1/j1_scurve.c', '../HardwareTests/J1/j1_quintic.c', '../HardwareTests/J1/j1_position.c', '../HardwareTests/J1/j1_velocity.c', '../HardwareTests/J1/j1_estimator.c', '../HardwareTests/J1/j1_smoke.c', '../HardwareTests/J1/j1_bench_runtime.c'}
assert set(prod_sources) <= set(bench_sources)
assert '-fno-fast-math' in bench.find('.//TargetArmAds/Cads/VariousControls/MiscControls').text
assert all((mdk / source).is_file() for source in bench_sources)
for tree in (prod, bench):
    assert tree.find('.//pCCUsed').text == '6240000::V6.24::ARMCLANG'
    assert tree.find('.//uAC6').text == '1'
main = (fw / 'Core/Src/main.c').read_text()
for setting in ('htim1.Init.Prescaler = 0;', 'htim1.Init.Period = 8399;',
                'htim2.Init.Period = 4294967295;', 'htim6.Init.Prescaler = 83;',
                'htim6.Init.Period = 999;'):
    assert setting in main
assert '.stack_size = 1024 * 4' in main and '#if J1_BENCH_ENABLED' in main
runtime = (fw / 'HardwareTests/J1/j1_bench_runtime.c').read_text()
assert 'mdd3a_enable(&driver,0)' in runtime
assert 'bsp_encoder_start(0)' in runtime
assert 'motor_configure(' not in runtime and 'encoder_configure(' not in runtime
assert 'HAL_Delay' not in runtime
prod_map = mdk / 'Firmware/Firmware.map'
if prod_map.exists():
    assert 'j1_bench_run' not in prod_map.read_text(), 'Bench leaked into production link'
bench_map = mdk / 'J1_Bench/J1_Bench.map'
if bench_map.exists():
    import re
    contents=bench_map.read_text()
    for symbol in ('rx_dma','tx_dma'):
        match=re.search(r'^\s*'+symbol+r'\s+(0x[0-9a-fA-F]+)\s+Data\s+(\d+)',contents,re.M)
        assert match, symbol
        start,size=int(match[1],16),int(match[2])
        assert 0x20000000<=start<0x20020000 and 0<size<=0x20020000-start, (symbol,hex(start),size)
assert 'return bsp_uart_bench_dma_address' in (fw/'BSP/bsp_uart.c').read_text()
print('J1 project audit: PASS; isolated AC6.24 bench project, production disabled, raw count path, timer settings')
