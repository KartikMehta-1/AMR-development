"""Read-only native/electrical checks; writes evidence only."""
import copy, hashlib, json, runpy
from collections import Counter
from decimal import Decimal, InvalidOperation
from pathlib import Path
import xml.etree.ElementTree as ET
out=Path(__file__).resolve().parent
project=out.parent/'AMR_Power_Safety_A/AMR_Power_Safety_A'
baseline=out/'local-wires-baseline'
h=runpy.run_path(str(out.parent/'_readability_cleanup_20261008/layout_tools.py'))
c,cs,p=h['child'],h['children'],h['prop']
allowed={'06_regulators_logic.kicad_sch':{'MOD3','TP14','#FLG04','Q6'},
         '07_connectors.kicad_sch':{'R71','R74','R65','R66','R67','U10','C33','C34','R68','U11','C35','R60','Q12','R73','R69','U12','R70'}}
def graph(path):
    root=ET.parse(path)
    comps={a.get('ref'):(a.findtext('value'),a.findtext('footprint'),a.findtext('datasheet'),a.find('libsource').attrib) for a in root.findall('./components/comp')}
    nets={a.get('name'):frozenset((n.get('ref'),n.get('pin')) for n in a.findall('node')) for a in root.findall('./nets/net')}
    return comps,nets
before=graph(out/'local-wires-before.xml'); after=graph(out/'local-wires-after.xml')
if before!=after:
    print('CHANGED COMPONENTS',[r for r in before[0] if before[0][r]!=after[0].get(r)])
    for n in before[1].keys()|after[1].keys():
        if before[1].get(n)!=after[1].get(n): print('NET CHANGE',n,before[1].get(n),after[1].get(n))
assert before==after,'Exact full-root net/component identity mismatch'
def norm(a):
    if isinstance(a,list): return tuple(norm(x) for x in a)
    if isinstance(a,h['Quoted']): return ('quoted',str(a))
    try: return Decimal(str(a))
    except InvalidOperation: return str(a)
def metadata(a):
    a=copy.deepcopy(a)
    for v in cs(a,'property'): v[:]=v[:3]
    a[:]=[v for v in a if not(isinstance(v,list) and v[0] in ['at','fields_autoplaced'])]
    return norm(a)
changed=[]
for original in baseline.iterdir():
    current=project/original.name
    if original.name not in allowed:
        assert original.read_bytes()==current.read_bytes(),('Out-of-scope change',original.name)
        continue
    old=h['parse'](original.read_text(encoding='utf8')); new=h['parse'](current.read_text(encoding='utf8'))
    oldsyms={p(a,'Reference')[2]:a for a in cs(old,'symbol')}
    newsyms={p(a,'Reference')[2]:a for a in cs(new,'symbol')}
    assert oldsyms.keys()==newsyms.keys()
    for ref in oldsyms:
        if ref not in allowed[original.name]: assert norm(oldsyms[ref])==norm(newsyms[ref]),('Unrequested symbol change',ref)
        else:
            assert metadata(oldsyms[ref])==metadata(newsyms[ref]),('Symbol identity/BOM/pin metadata changed',ref)
            if ref=='Q6': assert norm(c(oldsyms[ref],'at'))==norm(c(newsyms[ref],'at')),'Caption-only Q6 move changed pin geometry'
    for kind in ['no_connect','lib_symbols','uuid','bus','bus_entry','text','sheet','global_label','paper','title_block']:
        assert norm(cs(old,kind))==norm(cs(new,kind)),('Unexpected change',kind)
    oldports=copy.deepcopy(cs(old,'hierarchical_label')); newports=copy.deepcopy(cs(new,'hierarchical_label'))
    for ports in [oldports,newports]:
        for a in ports:
            if original.name=='06_regulators_logic.kicad_sch' and a[1]=='USB_AUX_FUSED_POS':
                c(a,'at')[1:3]=['0','0']
    assert norm(oldports)==norm(newports),'Hierarchy changed beyond approved port relocation'
    wires=[c(w,'pts')[1:] for w in cs(new,'wire')]
    keys=[tuple(sorted(tuple(norm(q[1:])) for q in qs)) for qs in wires]
    assert len(keys)==len(set(keys)),('Duplicate wire',original.name)
    lib=h['libraries']([('',a) for a in new[1:] if isinstance(a,list)])
    def on_wire(xy):
        x,y=map(float,xy)
        for qs in wires:
            (x1,y1),(x2,y2)=[list(map(float,q[1:])) for q in qs]
            if (abs(x1-x2)<1e-6 and abs(x-x1)<1e-6 and min(y1,y2)-1e-6<=y<=max(y1,y2)+1e-6) or (abs(y1-y2)<1e-6 and abs(y-y1)<1e-6 and min(x1,x2)-1e-6<=x<=max(x1,x2)+1e-6): return True
        return False
    for ref in allowed[original.name]:
        # Q6's source retains its original direct PACK_NEG label on the pin;
        # only its Value caption moved. The unchanged netlist covers that pin.
        if ref=='Q6': continue
        for pin,(xy,_) in h['pins'](newsyms[ref],lib).items(): assert on_wire(xy),('Pin not visibly wired',ref,pin,xy)
    changed.append(original.name)
violations={s:sum(len(p['violations']) for p in json.loads((out/f'local-wires-{s}-erc.json').read_text())['sheets']) for s in ['before','after']}
assert violations=={'before':0,'after':0},violations
result={'electrical_identity':'PASS','components':len(after[0]),'named_nets':len(after[1]),'erc':violations,'native_preservation':'PASS','changed_sheets':changed,'other_project_files':'byte-identical','moved_pins_visibly_wired':'PASS'}
(out/'local-wires-verification.json').write_text(json.dumps(result,indent=2))
(out/'local-wires-source-sha256.json').write_text(json.dumps({f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in project.iterdir() if f.is_file() and (baseline/f.name).is_file()},indent=2))
print(json.dumps(result,indent=2))
