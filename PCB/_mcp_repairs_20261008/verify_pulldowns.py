"""Read-only native-source/netlist audit for the six pull-down redraws."""
import copy, hashlib, json, re, runpy
from collections import Counter
from decimal import Decimal, InvalidOperation
from pathlib import Path
import xml.etree.ElementTree as ET

out=Path(__file__).resolve().parent
project=out.parent/'AMR_Power_Safety_A/AMR_Power_Safety_A'
baseline=out/'pulldowns-baseline'
h=runpy.run_path(str(out.parent/'_readability_cleanup_20261008/layout_tools.py'))
c,cs,p=h['child'],h['children'],h['prop']
targets=json.loads((out/'pulldowns-targets.json').read_text())
calls=[r for name in ['pulldowns-plan-calls.json','pulldowns-polish-calls.json','pulldowns-gate-label-calls.json']
       for r in json.loads((out/name).read_text())]
assert all(not r['isError'] for r in calls), 'MCP call failed'
def graph(path):
    root=ET.parse(path)
    comps={a.get('ref'):(a.findtext('value'),a.findtext('footprint'),a.findtext('datasheet'),a.find('libsource').attrib) for a in root.findall('./components/comp')}
    nets={a.get('name'):frozenset((n.get('ref'),n.get('pin')) for n in a.findall('node')) for a in root.findall('./nets/net')}
    return comps,nets
before=graph(out/'pulldowns-before.xml'); after=graph(out/'pulldowns-after.xml')
assert before==after, 'Component identity/full values, exact net names or pin membership changed'
def norm(a):
    if isinstance(a,list): return tuple(norm(x) for x in a)
    if isinstance(a,h['Quoted']): return ('quoted',str(a))
    try: return Decimal(str(a))
    except InvalidOperation: return str(a)
def metadata(a):
    a=copy.deepcopy(a)
    for v in cs(a,'property'): v[:]=v[:3]
    if p(a,'Reference')[2] in targets: a[:]=[v for v in a if not(isinstance(v,list) and v[0]=='at')]
    a[:]=[v for v in a if not(isinstance(v,list) and v[0]=='fields_autoplaced')]
    return norm(a)
def wirekey(points): return tuple(sorted(tuple(Decimal(str(v)) for v in q) for q in points))

changed=[]
for original in baseline.iterdir():
    current=project/original.name
    if original.name!='07_connectors.kicad_sch':
        assert original.read_bytes()==current.read_bytes(), ('Out-of-scope project change',original.name)
        continue
    old=h['parse'](original.read_text(encoding='utf8')); new=h['parse'](current.read_text(encoding='utf8'))
    old_syms={p(s,'Reference')[2]:s for s in cs(old,'symbol')}
    new_syms={p(s,'Reference')[2]:s for s in cs(new,'symbol')}
    assert old_syms.keys()==new_syms.keys()
    for ref in old_syms:
        assert metadata(old_syms[ref])==metadata(new_syms[ref]), ('Unexpected symbol metadata change',ref)
        if ref not in targets: assert norm(old_syms[ref])==norm(new_syms[ref]),('Untouched symbol changed',ref)
        else:
            assert norm(c(new_syms[ref],'at')[1:])==norm([*targets[ref]['position'],targets[ref]['angle']]),('Unexpected position',ref)
    for kind in ['no_connect','lib_symbols','uuid','bus','bus_entry','text','sheet','hierarchical_label','global_label','paper','title_block']:
        assert norm(cs(old,kind))==norm(cs(new,kind)), ('Unexpected source change',kind)
    # Existing labels are preserved verbatim except the explicitly removed anchors.
    remaining=list(cs(old,'label')); additions=[]
    wires=Counter(wirekey([q[1:] for q in c(w,'pts')[1:]]) for w in cs(old,'wire'))
    for r in calls:
        a=r['args']; tool=r['name']
        if tool=='delete_schematic_net_label':
            found=[l for l in remaining if l[1]==a['netName'] and norm(c(l,'at')[1:3])==norm([a['position']['x'],a['position']['y']])]
            if found:
                assert len(found)==1,(tool,a)
                remaining.remove(found[0])
            else:
                generated=[x for x in additions if x['netName']==a['netName'] and norm(x['position'])==norm([a['position']['x'],a['position']['y']])]
                assert len(generated)==1,(tool,a,'Not a baseline or earlier added label')
                additions.remove(generated[0])
        elif tool=='add_schematic_net_label': additions.append(a)
        elif tool=='move_schematic_net_label':
            found=[l for l in remaining if l[1]==a['netName'] and norm(c(l,'at')[1:3])==norm([a['currentPosition']['x'],a['currentPosition']['y']])]
            assert len(found)==1,('Unrecognized moved label',a)
            at=c(found[0],'at'); at[1:3]=[str(a['newPosition']['x']),str(a['newPosition']['y'])]
        elif tool=='delete_schematic_wire': wires[wirekey([[a['start']['x'],a['start']['y']],[a['end']['x'],a['end']['y']]])]-=1
        elif tool=='add_schematic_wire':
            for q1,q2 in zip(a['waypoints'],a['waypoints'][1:]): wires[wirekey([q1,q2])]+=1
    new_labels=list(cs(new,'label'))
    for l in remaining:
        found=[x for x in new_labels if norm(x)==norm(l)]
        assert len(found)==1,('Unrequested label mutation',l)
        new_labels.remove(found[0])
    assert len(new_labels)==len(additions)
    assert Counter((l[1],norm(c(l,'at')[1:3])) for l in new_labels)==Counter((a['netName'],norm(a['position'])) for a in additions)
    assert +wires==Counter(wirekey([q[1:] for q in c(w,'pts')[1:]]) for w in cs(new,'wire')), 'Unlogged wire edit'
    oldj={str(c(j,'uuid')[1]):j for j in cs(old,'junction')}
    newj={str(c(j,'uuid')[1]):j for j in cs(new,'junction')}
    for uid,j in oldj.items(): assert uid in newj and norm(j)==norm(newj[uid]),('Existing junction changed',uid)
    added=[newj[uid] for uid in newj.keys()-oldj.keys()]
    expected={norm(t['branch']) for t in targets.values()}
    assert {norm(c(j,'at')[1:3]) for j in added}==expected and len(added)==6,'Unexpected branch junctions'
    for j in added:
        point=norm(c(j,'at')[1:3])
        assert sum(point in [norm(q[1:]) for q in c(w,'pts')[1:]] for w in cs(new,'wire'))==3,('New dot not a three-wire branch',point)
    # Prove both resistor pins physically meet the intended local wires, not just names.
    libs=h['libraries']([('',a) for a in new[1:] if isinstance(a,list)])
    for ref,t in targets.items():
        for pin,(xy,_) in h['pins'](new_syms[ref],libs).items():
            # Library transforms use float trigonometry; compare at 10 nm,
            # well below KiCad's 1.27 mm grid, not float string artifacts.
            pin_point=norm([round(v,5) for v in xy])
            assert sum(pin_point in [norm(q[1:]) for q in c(w,'pts')[1:]] for w in cs(new,'wire'))==1,('Missing/ambiguous resistor pin wire',ref,pin)
    uuids=re.findall(r'\(uuid "([^"]+)"\)',current.read_text(encoding='utf8'))
    assert len(uuids)==len(set(uuids)) and '(justify center)' not in current.read_text()
    changed.append(original.name)

violations={stage:sum(len(s['violations']) for s in json.loads((out/f'pulldowns-{stage}-erc.json').read_text())['sheets']) for stage in ['before','after']}
assert violations=={'before':0,'after':0},violations
result={'electrical_identity':'PASS','components':len(after[0]),'named_nets':len(after[1]),'erc':violations,'source_preservation':'PASS','changed_sheets':changed,'physically_connected_pulldowns':list(targets),'new_verified_T_junctions':6,'root_and_other_project_files':'byte-identical'}
(out/'pulldowns-verification.json').write_text(json.dumps(result,indent=2))
(out/'pulldowns-source-sha256.json').write_text(json.dumps({f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in project.iterdir() if f.is_file() and (baseline/f.name).is_file()},indent=2))
print(json.dumps(result,indent=2))
