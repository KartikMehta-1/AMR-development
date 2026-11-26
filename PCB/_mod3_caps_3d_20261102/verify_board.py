"""Read-only acceptance gate for capacitor removal and model-only PCB changes."""
from pathlib import Path
import argparse, importlib.util, json, hashlib

HERE=Path(__file__).resolve().parent
REPO=HERE.parent.parent
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
b=module('board',REPO/'PCB/_cost_migration_20261030/audit-board-preservation.py')
g=module('graph',REPO/'PCB/_direct_converter_integration_20261013/verify_integration.py')
p=argparse.ArgumentParser();p.add_argument('board',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
old=json.loads((HERE/'board-before-snapshot.json').read_text());new=b.snapshot(a.board)
comps,nets=g.graph(HERE/'capacitors/after.net')
expected_pins={pin:name for name,pins in nets.items() for pin in pins}
retired={'C61','C62'};mapping=json.loads((HERE/'models/model-mapping.json').read_text())
targets={ref for asset in mapping['assets'] for ref in asset['refs']}
asset_hashes={asset['file']:asset['sha256'] for asset in mapping['assets']}
issues=[]
def check(ok,msg):
    if not ok:issues.append(msg)
def no_models(tree):return [v for v in tree if not(isinstance(v,list) and v[0]=='model')]
check(set(new['footprints'])==set(old['footprints'])-retired,'Unexpected footprint inventory delta')
actual={};missing=[];broken=[]
for ref,fp in new['footprints'].items():
    prev=old['footprints'][ref]
    check(no_models(fp['full_tree'])==no_models(prev['full_tree']),ref+': native non-model content changed')
    if ref not in targets:check(fp['models']==prev['models'],ref+': unrelated model changed')
    if ref in comps:
        props={v[1]:v[2] for v in b.nodes(fp['full_tree'],'property')}
        check(fp['full_tree'][1]==g.scalar(comps[ref],'footprint'),ref+': source footprint mismatch')
        for k,v in g.fields_by_name(comps[ref]).items():
            if k!='Footprint':check(props.get(k)==v,ref+': source field mismatch '+k)
        for pad in b.nodes(fp['full_tree'],'pad'):
            if not pad[1]:continue
            n=b.node(pad,'net');name=n[-1] if len(n)>1 else ''
            actual[(ref,pad[1])]=name
            check(name==expected_pins.get((ref,pad[1])),ref+'.'+pad[1]+': net mismatch')
    if not fp['models']:missing.append(ref)
    for model in fp['models']:
        name=model[1];resolved=name.replace('${KIPRJMOD}',str(a.board.parent.resolve())).replace('${KICAD9_3DMODEL_DIR}','C:/Program Files/KiCad/9.0/share/kicad/3dmodels').replace('${KICAD10_3DMODEL_DIR}','C:/Users/Kartik/AppData/Local/Programs/KiCad/10.0/share/kicad/3dmodels')
        if not Path(resolved).is_file():broken.append((ref,name))
    if ref in targets:
        wanted=[v for asset in mapping['assets'] if ref in asset['refs'] for v in [asset['file']]]
        if ref=='MOD1':wanted*=2
        check([Path(v[1]).name for v in fp['models']]==wanted,ref+': model list mismatch')
        for i,model in enumerate(fp['models']):
            resolved=Path(model[1].replace('${KIPRJMOD}',str(a.board.parent.resolve())))
            check(resolved.is_file() and hashlib.sha256(resolved.read_bytes()).hexdigest()==asset_hashes.get(resolved.name),ref+': model asset hash mismatch')
            hidden=b.node(model,'hide')
            check(not hidden,ref+': model is hidden')
            off=b.node(b.node(model,'offset'),'xyz')[1:]
            rot=b.node(b.node(model,'rotate'),'xyz')[1:]
            scale=b.node(b.node(model,'scale'),'xyz')[1:]
            check(list(map(float,off))==([20.,0.,0.] if ref=='MOD1' and i==1 else [0.,0.,0.]),ref+': model offset mismatch')
            check(list(map(float,rot))==[0.,0.,0.] and list(map(float,scale))==[1.,1.,1.],ref+': model transform mismatch')
physical={r for r,c in comps.items() if g.scalar(c,'footprint')}
check(actual=={pin:name for pin,name in expected_pins.items() if pin[0] in physical},'Full source pin-net map mismatch')
check(set(missing)=={f'TP{i}' for i in range(1,21)}|{f'H{i}' for i in range(1,5)},'Unexpected bodyless populated footprint')
check(not broken,'Broken model links')
def root_defs(items):
    out=[]
    for n in items:
        if isinstance(n,list) and n[0] in ('net','version','generator','generator_version'):continue
        if isinstance(n,list) and n[0]=='zone':n=[v for v in n if not(isinstance(v,list) and v[0] in ('filled_polygon','fill_segments'))]
        out.append(n)
    return out
check(root_defs(new['nonfootprint_tree'])==root_defs(old['nonfootprint_tree']),'Board geometry/settings/zone definitions changed')
canonical=REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
hashes=json.loads((HERE/'baseline-hashes.json').read_text())
check(hashlib.sha256((canonical/'AMR_Power_Safety_A.kicad_pro').read_bytes()).hexdigest()==hashes['AMR_Power_Safety_A.kicad_pro'],'Canonical project settings changed')
report={'status':'PASS' if not issues else 'FINDINGS','board':str(a.board),'saved_sha256':new['sha256'],
        'footprints':len(new['footprints']),'removed_refs':sorted(retired),'retained_poses_preserved':all(new['footprints'][r]['at']==v['at'] for r,v in old['footprints'].items() if r not in retired),
        'logical_pad_nets_checked':len(actual),'modeled_populated_refs':len(new['footprints'])-len(missing),'bodyless_intentional':sorted(missing),'broken_models':broken,'issues':issues,
        'limits':'Provisional models are visualization only. Native refill may change cached fill, not zone definitions. Existing placement/routing/physical qualification remains.'}
a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));raise SystemExit(bool(issues))
