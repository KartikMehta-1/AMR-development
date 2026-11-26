"""Read-only native/source acceptance for two connector replacements."""
from pathlib import Path
import json,hashlib,argparse,importlib.util
HERE=Path(__file__).resolve().parent;ROOT=HERE.parent.parent
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
b=module('board',ROOT/'PCB/_cost_migration_20261030/audit-board-preservation.py')
g=module('graph',ROOT/'PCB/_direct_converter_integration_20261013/verify_integration.py')
p=argparse.ArgumentParser();p.add_argument('--board',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
oldc,oldn=g.graph(HERE/'before.net');newc,newn=g.graph(HERE/'after.net');targets={'J8','J10'}
plans={p['reference']:p for p in json.loads((HERE/'footprint-plan.json').read_text())};issues=[]
def check(ok,msg):
    if not ok:issues.append(msg)
check(oldn==newn,'Schematic net membership changed');check(set(oldc)==set(newc),'Component inventory changed')
for ref,c in newc.items():
    if ref not in targets:check(c==oldc[ref],ref+': unrelated source record changed')
    else:
        for key in ('value','tstamps','sheetpath','libsource'):
            check(g.one(c,key)==g.one(oldc[ref],key),ref+': source identity changed '+key)
        check(g.scalar(c,'footprint')==plans[ref]['fpid'],ref+': wrong source footprint')
        for key,value in plans[ref]['fields'].items():check(g.fields_by_name(c).get(key)==value,ref+': wrong source field '+key)
report={'status':'PASS','source_components':len(newc),'source_nets':len(newn),'connector_contacts':60,'source_connectivity_preserved':oldn==newn}
if a.board:
    old=json.loads((HERE/'board-before-snapshot.json').read_text());new=b.snapshot(a.board)
    property_uuid_churn=[]
    def same_content_except_property_uuid(tree):
        return [[v for v in n if not(isinstance(v,list) and v[0]=='uuid')] if isinstance(n,list) and n[0]=='property' else n for n in tree]
    check(set(old['footprints'])==set(new['footprints']),'Board inventory changed')
    for ref,fp in new['footprints'].items():
        prev=old['footprints'][ref]
        if ref not in targets:
            check(same_content_except_property_uuid(fp['full_tree'])==same_content_except_property_uuid(prev['full_tree']),ref+': unrelated native footprint content changed')
            if fp['full_tree']!=prev['full_tree']:property_uuid_churn.append(ref)
        else:
            for key in ('uuid','at','layer','path','attributes','units'):
                check(fp[key]==prev[key],ref+': native '+key+' changed')
            check(fp['full_tree'][1]==plans[ref]['fpid'],ref+': wrong PCB footprint')
            oldpads={v[1]:v for v in b.nodes(prev['full_tree'],'pad')};newpads={v[1]:v for v in b.nodes(fp['full_tree'],'pad')}
            check(set(oldpads)==set(newpads),ref+': pad inventory changed')
            for pin,pad in newpads.items():
                for key in ('at','size','drill','layers','net'):
                    check(b.node(pad,key)==b.node(oldpads[pin],key),ref+'.'+pin+': pad '+key+' changed')
                check(b.node(pad,'uuid')==b.node(oldpads[pin],'uuid'),ref+'.'+pin+': pad UUID changed')
                check(pad[2:4]==oldpads[pin][2:4],ref+'.'+pin+': pad type/shape changed')
            model=fp['models'];check(len(model)==1,ref+': unexpected model count')
            if model:
                want=plans[ref]['create']['model'];check(model[0][1]==want['path'],ref+': wrong model')
                asset=a.board.parent/'3dmodels'/Path(model[0][1]).name
                src=HERE/'models'/asset.name
                check(asset.is_file() and src.is_file() and hashlib.sha256(asset.read_bytes()).hexdigest()==hashlib.sha256(src.read_bytes()).hexdigest(),ref+': model bytes mismatch')
                for key,val in [('offset',[0.,0.,0.]),('rotate',[0.,0.,0.]),('scale',[1.,1.,1.])]:
                    check(list(map(float,b.node(b.node(model[0],key),'xyz')[1:]))==val,ref+': wrong model '+key)
        if ref in newc:
            props={v[1]:v[2] for v in b.nodes(fp['full_tree'],'property')}
            check(fp['full_tree'][1]==g.scalar(newc[ref],'footprint'),ref+': source/PCB footprint mismatch')
            for key,value in g.fields_by_name(newc[ref]).items():
                if key!='Footprint':check(props.get(key)==value,ref+': source/PCB field mismatch '+key)
            for pad in b.nodes(fp['full_tree'],'pad'):
                if pad[1]:check(b.node(pad,'net')[-1]==g.pin_net(newn,ref,pad[1]),ref+'.'+pad[1]+': source/PCB net mismatch')
    def root(items):
        out=[]
        for n in items:
            if isinstance(n,list) and n[0] in ('version','generator','generator_version','net'):continue
            if isinstance(n,list) and n[0]=='zone':n=[v for v in n if not(isinstance(v,list) and v[0] in ('filled_polygon','fill_segments'))]
            out.append(n)
        return out
    check(root(new['nonfootprint_tree'])==root(old['nonfootprint_tree']),'Board geometry/zone rules/settings changed')
    main=ROOT/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A';hashes=json.loads((HERE/'baseline-hashes.json').read_text())
    check(hashlib.sha256((main/'AMR_Power_Safety_A.kicad_pro').read_bytes()).hexdigest()==hashes['AMR_Power_Safety_A.kicad_pro'],'Main project settings changed')
    report.update(board=str(a.board),sha256=new['sha256'],footprints=len(new['footprints']),all_retained_poses_preserved=all(fp['at']==old['footprints'][r]['at'] for r,fp in new['footprints'].items()),native_property_uuid_churn_refs=property_uuid_churn,property_uuid_exception='Only direct property uuid children normalized after native undo; all other native content, footprint/pad/unit identities remain checked.')
report.update(status='PASS' if not issues else 'FINDINGS',issues=issues,limits='Project-defined contact numbers; key/model geometry and harness fit remain prototype verification, not factory numbering or fabrication approval.')
a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2));raise SystemExit(bool(issues))
