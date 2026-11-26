"""Compare saved KiCad DRC reports without treating a changed ratsnest as routing."""
from collections import Counter
from pathlib import Path
import json

root=Path(__file__).resolve().parent
old=json.loads((root/'before-drc.json').read_text())
new=json.loads((root/'after-drc.json').read_text())
def key(v):
    return (v['rule'],v['severity'],v['description'],tuple(sorted(i.get('uuid','') for i in v['items'])))
def counts(d):
    records=[v for values in d.values() if isinstance(values,list) for v in values]
    return {'errors':sum(v['severity']=='error' for v in records),'warnings':sum(v['severity']=='warning' for v in records),
            'unconnected':len(d['unconnected_items']),'geometry_library':len(d['violations']),
            'parity':len(d['schematic_parity']),'rules':dict(Counter(v['rule'] for v in d['violations']))}
a=Counter(key(v) for v in old['violations']);b=Counter(key(v) for v in new['violations'])
added=list((b-a).elements());removed=list((a-b).elements())
report={'status':'PASS' if not added and new['schematic_parity']==old['schematic_parity'] else 'FINDINGS',
        'before':counts(old),'after':counts(new),'new_geometry_library_findings':added,'removed_geometry_library_findings':removed,
        'parity_unchanged':new['schematic_parity']==old['schematic_parity'],
        'limits':'Unconnected pair endpoints can change after capacitor deletion/refill. Full source pin-net and native geometry preservation are verified separately. Not a clean DRC or routing completion.'}
(root/'drc-comparison.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2));raise SystemExit(report['status']!='PASS')
