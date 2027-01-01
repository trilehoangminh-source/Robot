"""Apply the checked-in ST-Link/SWD debugger options; never connects or flashes."""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

mdk = Path(__file__).resolve().parents[1] / 'MDK-ARM'
template = ET.parse(mdk / 'STLink_SWD.uvoptx.template')
for name in ('Firmware', 'J1_Bench'):
    path = mdk / f'{name}.uvoptx'
    tree = ET.parse(path) if path.exists() else deepcopy(template)
    target = next((t for t in tree.findall('Target') if t.findtext('TargetName') == name), None)
    if target is None:
        target = deepcopy(template.find('Target'))
        target.find('TargetName').text = name
        tree.getroot().append(target)
        # A new file needs only the selected target, no copied Firmware target.
        for other in list(tree.findall('Target')):
            if other is not target:
                tree.getroot().remove(other)
    options = target.find('TargetOption')
    for tag in ('DebugOpt', 'TargetDriverDllRegistry'):
        existing = options.find(tag)
        if existing is not None:
            options.remove(existing)
        options.append(deepcopy(template.find(f'Target/TargetOption/{tag}')))
    ET.indent(tree)
    tree.write(path, encoding='utf-8', xml_declaration=True)
    print(f'Configured {path.name}: ST-Link, SW-DP, STM32F4xx_512.FLM; no device access')
