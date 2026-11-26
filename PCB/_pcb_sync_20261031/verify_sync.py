"""Read-only saved-board/source parity and native preservation gate."""
from pathlib import Path
import argparse, csv, hashlib, importlib.util, json

BASE=Path(__file__).resolve().parent
def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
b=module('board',BASE.parent/'_cost_migration_20261030/audit-board-preservation.py')
g=module('graph',BASE.parent/'_direct_converter_integration_20261013/verify_integration.py')
p=argparse.ArgumentParser();p.add_argument('board',type=Path);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
old=json.loads((BASE/'board-before-snapshot.json').read_text())
new=b.snapshot(args.board)
comps,nets=g.graph(BASE.parent/'_led_selection_20261031/after.net')
with (BASE.parent/'_led_selection_20261031/after-bom.csv').open(encoding='utf-8-sig',newline='') as f:
    rows={r['Reference']:r for r in csv.DictReader(f)}
physical={r for r,v in rows.items() if v['Footprint']}
holes={'H1','H2','H3','H4'}
added={'C65','C66','C70','C83','C84','C85','D15','D16','L5','R96','R97','R112','R113','R114','R115','U14'}
retired={'C50','C52','C53','C54','C55','MOD2','R90','R92'}
replaced={f'F{i}' for i in range(2,10)}|{'J8','J10','MOD3'}
issues=[]
def check(ok,message):
    if not ok:issues.append(message)
check(set(new['footprints'])==physical|holes,'Reference inventory mismatch')
check(set(new['footprints'])-set(old['footprints'])==added,'Unexpected added references')
check(set(old['footprints'])-set(new['footprints'])==retired,'Unexpected removed references')
check(new['saved_project_sha256']==old['saved_project_sha256'],'Project settings changed')
expected_nets={(r,pin):name for name,pins in nets.items() for r,pin in pins if r in physical}
actual_nets={};native_paths=[]
def scalar(node,key):
    value=b.node(node,key);return value[1] if len(value)>1 else ''
def fields(fp):return {n[1]:n[2] for n in b.nodes(fp,'property')}
def fixed_geometry(fp):
    out=[]
    for n in fp:
        if not isinstance(n,list):out.append(n);continue
        if n[0] in {'property','path','sheetfile','sheetname','units','descr','tags','attr'}:continue
        if n[0]=='fp_text' and n[1] in {'reference','value'}:continue
        if n[0]=='pad':n=[x for x in n if not isinstance(x,list) or x[0] not in {'net','pintype','pinfunction'}]
        out.append(n)
    return out
for ref in physical:
    if ref not in new['footprints']:continue
    item=new['footprints'][ref];fp=item['full_tree'];props=fields(fp)
    check(fp[1]==rows[ref]['Footprint'],ref+': wrong library ID')
    check(props.get('Value')==rows[ref]['Value'],ref+': wrong value')
    check('dnp' not in item['attributes'],ref+': unexpected DNP')
    for name in ['MPN','Manufacturer','Manufacturer Part Number','Datasheet']:
        if rows[ref][name]:check(props.get(name)==rows[ref][name],ref+': wrong '+name)
    expected_path=g.scalar(g.one(comps[ref],'sheetpath'),'tstamps')+g.scalar(comps[ref],'tstamps')
    path=scalar(fp,'path');native_paths.append(path)
    check(path==expected_path,ref+': wrong symbol path')
    padnums=set()
    for pad in b.nodes(fp,'pad'):
        if not pad[1]:continue
        pin=pad[1];padnums.add(pin);n=b.node(pad,'net');net=n[-1] if len(n)>1 else ''
        check((ref,pin) in expected_nets,ref+'.'+pin+': pad absent from source')
        check(net==expected_nets.get((ref,pin)),ref+'.'+pin+': wrong net '+str(net))
        if (ref,pin) in actual_nets:check(actual_nets[(ref,pin)]==net,ref+'.'+pin+': duplicate copper has different nets')
        actual_nets[(ref,pin)]=net
    check(padnums=={pin for r,pin in expected_nets if r==ref},ref+': numbered pad coverage differs')
check(len(native_paths)==len(set(native_paths)),'Duplicate native symbol paths')
common=set(old['footprints'])&set(new['footprints'])
for ref in common:
    before=old['footprints'][ref];after=new['footprints'][ref]
    check(before['at']==after['at'] and before['layer']==after['layer'],ref+': retained pose changed')
    if ref not in replaced:
        check(fixed_geometry(before['full_tree'])==fixed_geometry(after['full_tree']),ref+': pad/artwork/UUID/model geometry changed')
        check(before['attributes']==after['attributes'],ref+': retained attributes changed')
        check(before['units']==after['units'],ref+': retained native unit map changed')
    if ref in holes:check(before['full_tree']==after['full_tree'],ref+': board-only hole changed')
for i in range(1,21):check('exclude_from_pos_files' in new['footprints'][f'TP{i}']['attributes'],f'TP{i}: placement exclusion missing')
def root_content(s):
    result=[]
    for n in s['nonfootprint_tree']:
        if isinstance(n,list) and n[0] in {'version','generator','generator_version','net'}:continue
        # KiCad's native save omits the old EMPTY zone_defaults block. This
        # narrowly accepted serializer delta carries no rule or geometry.
        if isinstance(n,list) and n[0]=='setup':n=[v for v in n if v!=['zone_defaults']]
        result.append(n)
    return result
check(root_content(old)==root_content(new),'Root outline/stackup/keepout/graphics/setup changed')
report={'status':'PASS' if not issues else 'FINDINGS','board':str(args.board),'sha256':new['sha256'],'old_count':old['footprint_count'],'new_count':new['footprint_count'],'physical_source_refs':len(physical),'net_pins_verified':len(actual_nets),'retained_poses_checked':len(common),'geometry_models_artwork_units_preserved_refs':len(common-replaced),'added_refs':sorted(added),'removed_refs':sorted(retired),'replaced_refs':sorted(replaced),'findings':issues,'limits':'No routing, placement, ratings, 3D availability or fabrication approval; this gate checks native preservation and saved source parity.'}
args.output.write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
raise SystemExit(bool(issues))
