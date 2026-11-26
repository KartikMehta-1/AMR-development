"""Pin-number coverage against queried libraries; not manufacturer qualification."""
import importlib.util,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('g',HERE.parent/'_direct_converter_integration_20261013/verify_integration.py')
g=importlib.util.module_from_spec(s);s.loader.exec_module(g)
tree=g.parse_export(HERE/'schematic.net')
lps={(g.scalar(lp,'lib'),g.scalar(lp,'part')):lp for lp in g.children(g.one(tree,'libparts'),'libpart')}
fps={x['requested']:x['info'] for x in json.loads((HERE/'footprint-library-readback.json').read_text()) if not x['error']}
checked=[];missing=[];extra=[]
for c in g.children(g.one(tree,'components'),'comp'):
    fp=g.scalar(c,'footprint')
    if not fp:continue
    ref=g.scalar(c,'ref');source=g.one(c,'libsource')
    lp=lps[(g.scalar(source,'lib'),g.scalar(source,'part'))]
    pins={g.scalar(p,'num') for p in g.children(g.one(lp,'pins'),'pin')}
    pads={p['number'] for p in fps[fp]['pads'] if p['number']}
    item={'reference':ref,'footprint':fp,'symbol_pins':sorted(pins),'numbered_pads':sorted(pads)}
    checked.append(item)
    if pins-pads:missing.append({**item,'missing_pads':sorted(pins-pads)})
    if pads-pins:extra.append({**item,'extra_numbered_pads':sorted(pads-pins)})
report={'scope':'Symbol pin numbers versus footprint pad numbers, using fresh exported netlist and MCP library readback. Does not prove package dimensions/function/polarity match manufacturer.',
        'checked_references':len(checked),'missing_pad_findings':missing,'extra_pad_findings':extra,'components':checked}
(HERE/'pad-coverage.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k!='components'},indent=2))
