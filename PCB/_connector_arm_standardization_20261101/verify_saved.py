"""Read-only native/graph preservation check for the requested connector/fuse migration."""
from pathlib import Path
import copy, importlib.util, json

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
ROOT = REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
def module(name, path):
    s=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
b=module('native', REPO/'PCB/_cost_migration_20261030/audit-board-preservation.py')
g=module('graph', REPO/'PCB/_direct_converter_integration_20261013/verify_integration.py')
old=json.loads((HERE/'board-before-snapshot.json').read_text())
new=b.snapshot(ROOT/'AMR_Power_Safety_A.kicad_pcb')
before,on=g.graph(HERE/'before.net');after,nn=g.graph(HERE/'after.net')
op={p:n for n,ps in on.items() for p in ps};np={p:n for n,ps in nn.items() for p in ps}
issues=[]
def check(ok,msg):
    if not ok:issues.append(msg)
changed_pins={('F5','1'),('F5','2'),('K5','3'),('RSH2','4')}
check(set(op)==set(np),'Schematic pin inventory changed')
check({p for p in op if op[p]!=np[p]}==changed_pins,'Unexpected schematic net delta')
check(set(before)==set(after),'Schematic component inventory changed')
check(set(old['footprints'])==set(new['footprints']),'PCB footprint inventory changed')
for r in before:
    for key in ('libsource','tstamps','sheetpath','value'):
        check(g.one(before[r],key)==g.one(after[r],key),r+': schematic identity/value changed')
    if r not in ('J3','J4'):
        check(g.one(before[r],'fields')==g.one(after[r],'fields'),r+': unrelated source fields changed')
        check(g.scalar(before[r],'footprint')==g.scalar(after[r],'footprint'),r+': unrelated footprint ID changed')
actual={}
def without_pad_nets(tree):
    t=copy.deepcopy(tree)
    for p in b.nodes(t,'pad'):p[:]=[x for x in p if not(isinstance(x,list) and x and x[0]=='net')]
    return t
for r,fp in new['footprints'].items():
    prev=old['footprints'][r]
    for k in ('at','layer','uuid','path','units','attributes'):
        check(fp[k]==prev[k],r+': '+k+' changed')
    if r not in ('J3','J4'):
        check(without_pad_nets(fp['full_tree'])==without_pad_nets(prev['full_tree']),r+': unrelated native content changed')
    if r not in after:continue
    props={p[1]:p[2] for p in b.nodes(fp['full_tree'],'property')}
    check(fp['full_tree'][1]==g.scalar(after[r],'footprint'),r+': source footprint mismatch')
    for k,v in g.fields_by_name(after[r]).items():
        if k=='Footprint':continue
        check(props.get(k)==v,r+': source field mismatch '+k)
    for pad in b.nodes(fp['full_tree'],'pad'):
        if not pad[1]:continue
        n=b.node(pad,'net');net=n[-1] if len(n)>1 else ''
        key=(r,pad[1]);check(net==np.get(key),r+'.'+pad[1]+': wrong pad net')
        actual[key]=net
physical={r for r in after if g.scalar(after[r],'footprint')}
check(actual=={p:n for p,n in np.items() if p[0] in physical},'Full board/source pin map mismatch')
for r in ('J3','J4','J6'):
    f=new['footprints'][r]['full_tree'];pads=b.nodes(f,'pad')
    check(f[1]=='AMR_Terminals:Wuerth_691137710002_1x02_P5.00mm_Horizontal',r+': wrong small terminal')
    check(len(pads)==2,r+': wrong physical pad count')
    for p in pads:
        xy=tuple(map(float,b.node(p,'at')[1:3]))
        check(xy=={'1':(0,0),'2':(5,0)}.get(p[1]),r+': pad geometry wrong')
        check(float(b.node(p,'drill')[1])==1.3,r+': drill wrong')
    check(not new['footprints'][r]['models'],r+': obsolete connector 3D model')
def normalize_root(items):
    out=[]
    for n in items:
        if isinstance(n,list) and n[0] in ('net','version','generator','generator_version'):continue
        # Native refill recomputes cached copper polygons after changed pads.
        # Keep checking every zone boundary, net, UUID, rule and fill setting.
        if isinstance(n,list) and n[0]=='zone':
            n=[x for x in n if not(isinstance(x,list) and x[0] in ('filled_polygon','fill_segments'))]
        out.append(n)
    return out
check(normalize_root(old['nonfootprint_tree'])==normalize_root(new['nonfootprint_tree']),'Board outline/zone definitions/settings/other root content changed')
bp=json.loads((HERE/'backup/AMR_Power_Safety_A.kicad_pro').read_text())
ap=json.loads((ROOT/'AMR_Power_Safety_A.kicad_pro').read_text())
expected=copy.deepcopy(bp)
expected['net_settings']['netclass_patterns'].append({'netclass':'PWR_ARM_OUT_UNSIZED','pattern':'/Arm Safety/ARM_7V5_FUSED_POS'})
check(ap==expected,'Project settings delta differs from one new arm netclass assignment')
report={'status':'PASS' if not issues else 'FINDINGS','footprints':len(new['footprints']),
        'logical_board_pins_checked':len(actual),'all_poses_preserved':all(new['footprints'][r]['at']==v['at'] for r,v in old['footprints'].items()),
        'zone_comparison':'Exact definitions/settings preserved; native recomputed filled polygons excluded. Exact pre-refill preservation separately passed in saved-verification-before-refill.json.',
        'issues':issues,'saved_sha256':new['sha256'],
        'limits':'Source/PCB preservation only. Placement, routing, thermal/current and manufacturing qualification remain unfinished.'}
(HERE/'saved-verification.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2));raise SystemExit(bool(issues))
