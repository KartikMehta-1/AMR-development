import runpy
from pathlib import Path
out=Path(__file__).resolve().parent
h=runpy.run_path(str(out.parent/'_readability_cleanup_20261008/layout_tools.py'))
for old in (out/'baseline').glob('*.kicad_sch'):
    new=out.parent/'AMR_Power_Safety_A/AMR_Power_Safety_A'/old.name
    a=h['children'](h['parse'](old.read_text()),'junction'); b=h['children'](h['parse'](new.read_text()),'junction')
    removed=[v for v in a if v not in b]; added=[v for v in b if v not in a]
    if removed or added: print(old.name,'REMOVED',removed,'ADDED',added)
