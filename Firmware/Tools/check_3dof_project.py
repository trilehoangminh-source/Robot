"""Read-only audit of Robot3DOF_Bench isolation, timers, DMA placement, and safety locks."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

fw = Path(__file__).resolve().parents[1]
mdk = fw / 'MDK-ARM'
prod = ET.parse(mdk / 'Firmware.uvprojx')
j1 = ET.parse(mdk / 'J1_Bench.uvprojx')
r3d = ET.parse(mdk / 'Robot3DOF_Bench.uvprojx')

assert r3d.findtext('.//TargetName') == 'Robot3DOF_Bench'
assert r3d.findtext('.//OutputDirectory') == 'Robot3DOF_Bench\\'
assert r3d.findtext('.//OutputName') == 'Robot3DOF_Bench'
assert r3d.findtext('.//CreateHexFile') == '1'
assert r3d.findtext('.//pCCUsed') == '6240000::V6.24::ARMCLANG'
assert r3d.findtext('.//uAC6') == '1'
assert '-fno-fast-math' in (r3d.findtext('.//TargetArmAds/Cads/VariousControls/MiscControls') or '')

# Isolation checks across all 3 targets
prod_defs = ''.join(n.text or '' for n in prod.findall('.//Define'))
j1_defs = ''.join(n.text or '' for n in j1.findall('.//Define'))
r3d_defs = r3d.findtext('.//TargetArmAds/Cads/VariousControls/Define') or ''
assert 'ROBOT_3DOF_BENCH_ENABLED' not in prod_defs
assert 'ROBOT_3DOF_BENCH_ENABLED' not in j1_defs
assert 'J1_BENCH_ENABLED' not in r3d_defs
assert 'ROBOT_3DOF_BENCH_ENABLED=1' in r3d_defs

prod_sources = [n.text for n in prod.findall('.//FilePath')]
r3d_sources = [n.text for n in r3d.findall('.//FilePath')]
assert len(r3d_sources) == len(set(r3d_sources)), 'Duplicate source in Robot3DOF_Bench'
assert set(prod_sources) <= set(r3d_sources)
expected_extra = {
    '../HardwareTests/J1/j1_scurve.c',
    '../HardwareTests/Robot3DOF/robot3dof_sync.c',
    '../HardwareTests/Robot3DOF/robot3dof_joint.c',
    '../HardwareTests/Robot3DOF/robot3dof_coordinator.c',
    '../HardwareTests/Robot3DOF/robot3dof_bench_runtime.c',
}
assert set(r3d_sources) - set(prod_sources) == expected_extra
assert all((mdk / s).is_file() for s in r3d_sources)

# Verify CubeMX/main.c hardware mapping for all 3 joints (TIM1/TIM12 PWM, TIM2/3/4 encoders, TIM6 1kHz)
main_txt = (fw / 'Core/Src/main.c').read_text()
for setting in (
    'htim1.Init.Prescaler = 0;', 'htim1.Init.Period = 8399;',
    'htim12.Init.Prescaler = 0;', 'htim12.Init.Period = 4199;',
    'htim2.Init.Period = 4294967295;',
    'htim3.Init.Period = 65535;',
    'htim4.Init.Period = 65535;',
    'htim6.Init.Prescaler = 83;', 'htim6.Init.Period = 999;',
):
    assert setting in main_txt, f'Missing timer config: {setting}'

# Verify safety barriers in Robot3DOF runtime and config
cfg_txt = (fw / 'HardwareTests/Robot3DOF/robot3dof_config.h').read_text()
assert '#define R3D_HARDWARE_VALIDATED 0U' in cfg_txt
assert 'out->encoder_sign = (joint_id == R3D_J1) ? -1 : 0;' in cfg_txt
assert 'out->gravity_loaded = (joint_id != R3D_J1);' in cfg_txt
assert 'out->holding_policy_verified = (joint_id == R3D_J1);' in cfg_txt

rt_txt = (fw / 'HardwareTests/Robot3DOF/robot3dof_bench_runtime.c').read_text()
assert 'if (joint != R3D_J1) return BSP_NOT_READY;' in rt_txt
assert 'HAL_Delay' not in rt_txt
assert 'bsp_pwm_stop_servo()' in rt_txt
assert 'bsp_encoder_start((uint8_t)i)' in rt_txt

# Verify ST-Link SWD options
opt = ET.parse(mdk / 'Robot3DOF_Bench.uvoptx')
assert opt.findtext('.//DebugOpt/pMon') == r'STLink\ST-LINKIII-KEIL_SWO.dll'
reg = opt.findtext('.//TargetDriverDllRegistry/SetRegEntry[Key="ST-LINKIII-KEIL_SWO"]/Name')
assert reg and 'STM32F4xx_512.FLM' in reg and '-FS08000000 -FL080000' in reg

# Verify no leak into Production or J1_Bench map files, and check DMA buffers in Robot3DOF_Bench.map
for map_name in ('Firmware/Firmware.map', 'J1_Bench/J1_Bench.map'):
    mp = mdk / map_name
    if mp.exists():
        assert 'robot3dof_bench_run' not in mp.read_text(), f'3DOF leaked into {map_name}'

r3d_map = mdk / 'Robot3DOF_Bench/Robot3DOF_Bench.map'
if r3d_map.exists():
    contents = r3d_map.read_text()
    for sym in ('rx_dma', 'tx_dma'):
        m = re.search(r'^\s*' + sym + r'\s+(0x[0-9a-fA-F]+)\s+Data\s+(\d+)', contents, re.M)
        assert m, f'Missing symbol {sym} in Robot3DOF_Bench.map'
        start, size = int(m[1], 16), int(m[2])
        assert 0x20000000 <= start < 0x20020000 and 0 < size <= 0x20020000 - start, (sym, hex(start), size)
    assert 'j1_bench_run' not in contents, 'J1 bench runtime leaked into Robot3DOF_Bench'

print(f'3DOF project audit: PASS; {len(r3d_sources)} sources, AC6.24, isolated target, TIM1/2/3/4/12/6, J2/J3 gravity lock, SRAM1/2 DMA')
