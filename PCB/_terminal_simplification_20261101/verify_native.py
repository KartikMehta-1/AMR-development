"""Read-only whole-board preservation and terminal source parity check."""
from pathlib import Path
import argparse,csv,hashlib,importlib.util,json
H=Path(__file__).resolve().parent
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
b=module('board',H.parent/'_cost_migration_20261030/audit-board-preservation.py')
g=module('graph',H.parent/'_direct_converter_integration_20261013/verify_integration.py')
p=argparse.ArgumentParser();p.add_argument('board',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
old=json.loads((H/'board-before-snapshot.json').read_text());new=b.snapshot(a.board)
comps,nets=g.graph(H/'canonical-after.net')
rows={r['Reference']:r for r in csv.DictReader((H/'canonical-after-bom.csv').open(encoding='utf-8-sig',newline=''))}
changed={'J2','J6','MOD1'};physical={r for r,v in rows.items() if v['Footprint']};issues=[]
def check(ok,msg):
    if not ok:issues.append(msg)
check(set(old['footprints'])==set(new['footprints']),'footprint inventory changed')
check(set(new['footprints'])==physical|{'H1','H2','H3','H4'},'source/physical reference inventory mismatch')
check(old['saved_project_sha256']==new['saved_project_sha256'],'project settings changed')
check(old['nonfootprint_tree']==new['nonfootprint_tree'],'board-only/root content changed')
expected={(r,p):name for name,pins in nets.items() for r,p in pins if r in physical}
actual={};paths=[]
for ref,item in new['footprints'].items():
    previous=old['footprints'][ref];fp=item['full_tree']
    check(item['at']==previous['at'] and item['layer']==previous['layer'],ref+': pose changed')
    if ref not in changed:check(item['full_tree']==previous['full_tree'],ref+': retained native object changed')
    else:
        for key in ('uuid','path','units'):check(item[key]==previous[key],ref+': identity/unit metadata changed')
        check('dnp' not in item['attributes'],ref+': unexpected DNP')
        check(not item['models'],ref+': stale model retained')
    if ref not in physical:continue
    props={n[1]:n[2] for n in b.nodes(fp,'property')}
    check(fp[1]==rows[ref]['Footprint'],ref+': libraryID differs from source')
    check(props.get('Value')==rows[ref]['Value'],ref+': value differs from source')
    if ref in changed:
        for key in ('MPN','Manufacturer','Manufacturer Part Number','Datasheet','Terminal Block Quantity'):
            check(props.get(key)==rows[ref].get(key),ref+': source field '+key+' mismatch')
    for pad in b.nodes(fp,'pad'):
        if not pad[1]:continue
        key=(ref,pad[1]);n=b.node(pad,'net');name=n[-1] if len(n)>1 else ''
        check(name==expected.get(key),ref+'.'+pad[1]+': wrong net')
        check(key not in actual or actual[key]==name,ref+': duplicated pad has inconsistent net')
        actual[key]=name
    path=b.node(fp,'path');paths.append(path[1] if len(path)>1 else '')
check(actual==expected,'complete board/source pin/net map mismatch')
check(len(paths)==len(set(paths)),'duplicate source paths')
for ref,coords,drill,size in [('J2',{'1':(0,0),'2':(7.62,0)},1.6,3.2),('J6',{'1':(0,0),'2':(5,0)},1.3,2.6),('MOD1',{'1':(0,0),'2':(5,0),'3':(20,0),'4':(25,0)},1.3,2.6)]:
    fp=new['footprints'][ref]['full_tree'];pads=b.nodes(fp,'pad')
    check(len(pads)==len(coords),ref+': wrong physical pad count')
    for pad in pads:
        xy=tuple(map(float,b.node(pad,'at')[1:3]));check(xy==coords.get(pad[1]),ref+': pad coordinate mismatch')
        check(float(b.node(pad,'drill')[1])==drill,ref+': drill mismatch')
        check(tuple(map(float,b.node(pad,'size')[1:3]))==(size,size),ref+': pad size mismatch')
circles=b.nodes(new['footprints']['J2']['full_tree'],'fp_circle')
check(len(circles)==1 and tuple(map(float,b.node(circles[0],'center')[1:3]))==(-2.4,2.4),'J2: final silk marker not transferred')
report={'status':'PASS' if not issues else 'FINDINGS','board_sha256':new['sha256'],'footprint_count':new['footprint_count'],'logical_pin_count':len(actual),'changed_refs':sorted(changed),'all_poses_preserved':all(new['footprints'][r]['at']==old['footprints'][r]['at'] for r in old['footprints']),'unaffected_native_objects_preserved':not any('retained native object' in s for s in issues),'issues':issues,'limits':'Saved source and native preservation only; incomplete placement/routing and physical qualification remain.'}
a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));raise SystemExit(bool(issues))
