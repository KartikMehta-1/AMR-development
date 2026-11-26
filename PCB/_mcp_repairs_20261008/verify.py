"""Read-only gates: electrical identity, source preservation, and editor-free edits."""
import copy, hashlib, json, re, runpy
from collections import Counter
from decimal import Decimal, InvalidOperation
from pathlib import Path
import xml.etree.ElementTree as ET
out=Path(__file__).resolve().parent
project=out.parent/'AMR_Power_Safety_A/AMR_Power_Safety_A'
h=runpy.run_path(str(out.parent/'_readability_cleanup_20261008/layout_tools.py'))
c=h['child']; cs=h['children']; p=h['prop']
def graph(path):
    root=ET.parse(path)
    comps={a.get('ref'):(a.findtext('value'),a.findtext('footprint'),a.findtext('datasheet'),a.find('libsource').attrib) for a in root.findall('./components/comp')}
    nets={a.get('name'):frozenset((n.get('ref'),n.get('pin')) for n in a.findall('node')) for a in root.findall('./nets/net')}
    return comps,nets
before=graph(out/'before.xml'); after=graph(out/'after.xml')
assert before==after,'Component identity, net names or net membership changed'
def normalize(a):
    if isinstance(a,list): return tuple(normalize(x) for x in a)
    if isinstance(a,h['Quoted']): return ('quoted',str(a))
    try: return Decimal(a)
    except InvalidOperation: return str(a)
def metadata(a):
    a=copy.deepcopy(a)
    for v in cs(a,'property'): v[:]=v[:3]
    a[:]=[x for x in a if not(isinstance(x,list) and x[0]=='fields_autoplaced')]
    return normalize(a)
checked=[]; changed=[]
calls=[r for path in out.glob('*-calls.json') for r in json.loads(path.read_text()) if not r['isError']]
for original in sorted((out/'baseline').glob('*.kicad_sch')):
    old=h['parse'](original.read_text(encoding='utf8')); current=project/original.name
    new=h['parse'](current.read_text(encoding='utf8'))
    for kind in ['symbol','sheet']:
        assert [metadata(x) for x in cs(old,kind)]==[metadata(x) for x in cs(new,kind)],(original.name,kind,'identity or geometry changed')
    for kind in ['no_connect','lib_symbols','uuid','bus','bus_entry','text','hierarchical_label','global_label']:
        assert normalize(cs(old,kind))==normalize(cs(new,kind)),(original.name,kind,'unexpected change')
    oldj={str(c(j,'uuid')[1]):j for j in cs(old,'junction')}; newj={str(c(j,'uuid')[1]):j for j in cs(new,'junction')}
    assert not newj.keys()-oldj.keys(),(original.name,'unexpected new junction')
    for uid,j in oldj.items():
        if uid in newj:
            assert normalize(j)==normalize(newj[uid]); continue
        # MCP delete-wire cleans redundant collinear dots, including remote dots.
        point=tuple(Decimal(v) for v in c(j,'at')[1:3])
        assert original.name=='03_drive_safety.kicad_sch' and point in [(Decimal('181.61'),Decimal('36.83')),(Decimal('181.61'),Decimal('143.51'))],('unexpected removed junction',point)
        incident=[]
        for w in cs(old,'wire'):
            ends=[tuple(Decimal(v) for v in q[1:]) for q in c(w,'pts')[1:]]
            if point in ends: incident.append(ends)
        assert len(incident)==2 and all(q[1]==point[1] for ends in incident for q in ends),('junction not simple collinear',point)
        assert all(normalize(w) in [normalize(n) for n in cs(new,'wire')] for w in cs(old,'wire') if tuple(Decimal(v) for v in c(w,'pts')[1][1:])==point or tuple(Decimal(v) for v in c(w,'pts')[2][1:])==point),('collinear wire changed',point)
        libs=h['libraries']([(h['dump'](n),n) for n in old[1:] if isinstance(n,list)])
        assert not any(tuple(Decimal(str(v)) for v in pin[0])==point for s in cs(old,'symbol') for pin in h['pins'](s,libs).values()),('pin at removed dot',point)
    # Every label-count and wire change must match a logged actual MCP request.
    labels=Counter(x[1] for x in cs(old,'label'))
    def wirekey(points): return tuple(sorted(tuple(Decimal(str(v)) for v in q) for q in points))
    wires=Counter(wirekey([q[1:] for q in c(w,'pts')[1:]]) for w in cs(old,'wire'))
    for r in calls:
        if Path(r['args'].get('schematicPath','')).name!=original.name: continue
        a=r['args']; tool=r['name']
        if tool=='add_schematic_net_label': labels[a['netName']]+=1
        if tool=='delete_schematic_net_label': labels[a['netName']]-=1
        if tool=='add_schematic_wire':
            for q1,q2 in zip(a['waypoints'],a['waypoints'][1:]): wires[wirekey([q1,q2])]+=1
        if tool=='delete_schematic_wire': wires[wirekey([[a['start']['x'],a['start']['y']],[a['end']['x'],a['end']['y']]])]-=1
    assert +labels==Counter(x[1] for x in cs(new,'label')),(original.name,'unlogged label name/count change')
    assert +wires==Counter(wirekey([q[1:] for q in c(w,'pts')[1:]]) for w in cs(new,'wire')),(original.name,'unlogged wire geometry change')
    uuids=re.findall(r'\(uuid "([^"]+)"\)',current.read_text(encoding='utf8'))
    assert len(uuids)==len(set(uuids)),(original.name,'duplicate UUID')
    assert '(justify center)' not in current.read_text(encoding='utf8')
    checked.append(original.name)
    if original.read_bytes()!=current.read_bytes(): changed.append(original.name)
for original in (out/'baseline').iterdir():
    if original.suffix!='.kicad_sch':
        assert hashlib.sha256(original.read_bytes()).digest()==hashlib.sha256((project/original.name).read_bytes()).digest(),(original.name,'non-schematic changed')
erc=json.loads((out/'after-erc.json').read_text())
violations=sum(len(s['violations']) for s in erc['sheets'])
assert violations==0,('ERC violations',violations)
result={'electrical_identity':'PASS','component_count':len(after[0]),'net_count':len(after[1]),'erc_violations':violations,'source_preservation':'PASS','checked':checked,'changed':changed}
(out/'verification.json').write_text(json.dumps(result,indent=2),encoding='utf8')
hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in project.iterdir() if f.is_file() and (out/'baseline'/f.name).is_file()}
(out/'final-source-sha256.json').write_text(json.dumps(hashes,indent=2),encoding='utf8')
print(json.dumps(result,indent=2))
