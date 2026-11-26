"""Read-only presentation inventory for targeted MCP repairs."""
import json, runpy, sys
from pathlib import Path
h=runpy.run_path(str(Path(__file__).resolve().parents[1]/'_readability_cleanup_20261008/layout_tools.py'))
c=h['child']; cs=h['children']; p=h['prop']
for name in sys.argv[1:2] or ['06_regulators_logic']:
    _, entries=h['load'](name+'.kicad_sch')
    libs=h['libraries'](entries)
    print('\nSHEET',name)
    for _,a in entries:
        if a[0]=='symbol':
            if len(sys.argv)>2 and p(a,'Reference')[2] not in sys.argv[2:]: continue
            print(json.dumps({'ref':p(a,'Reference')[2],'at':c(a,'at'),'fields':[(v[1],v[2],c(v,'at'),c(c(v,'effects'),'justify')) for v in cs(a,'property') if v[1] in ['Reference','Value']],'pins':h['pins'](a,libs)}))
        elif a[0] in ['wire','label','text'] and '--geometry' in sys.argv: print(json.dumps(a))
        elif a[0]=='label' and len(sys.argv)<=2: print(json.dumps({'label':a[1],'at':c(a,'at'),'effects':c(a,'effects')}))
