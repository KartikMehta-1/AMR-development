"""Read-only exported-netlist and native-preservation checks for this migration."""
import importlib.util,json,sys
from pathlib import Path

ROOT=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('cost_reader',ROOT/'inspect_and_models.py')
reader=importlib.util.module_from_spec(spec);spec.loader.exec_module(reader)
parse,nodes,node=reader.parse,reader.nodes,reader.node

def graph(path):
    tree=parse(path)
    comps={node(c,'ref')[1]:c for c in nodes(node(tree,'components'),'comp')}
    nets={node(n,'name')[1]:{(node(p,'ref')[1],node(p,'pin')[1]) for p in nodes(n,'node')} for n in nodes(node(tree,'nets'),'net')}
    return comps,nets

def check_netlists():
    old,oldnets=graph(ROOT/'before.net');new,newnets=graph(ROOT/'after-schematic.net')
    def normalized(nets):
        return {name:{(ref,'5' if ref in {'K3','K5'} and pin=='4' else pin) for ref,pin in members} for name,members in nets.items()}
    oldnets=normalized(oldnets)
    # Added NC4 pins may have their own unconnected-net entries.
    newnets={n:m for n,m in newnets.items() if m not in [{('K3','4')},{('K5','4')}]}
    errors=[]
    if set(old)!=set(new):errors.append('Component references changed')
    delta={n:{'before':sorted(oldnets.get(n,set())),'after':sorted(newnets.get(n,set()))} for n in oldnets.keys()|newnets.keys() if oldnets.get(n,set())!=newnets.get(n,set())}
    if delta:errors.append('Unexpected connectivity delta')
    result={'status':'PASS' if not errors else 'FAIL','component_count':len(new),'net_count':len(newnets),'allowed_pin_changes':['K3.4->K3.5','K5.4->K5.5','unused NC4 added'],'errors':errors,'net_delta':delta}
    (ROOT/'schematic-connectivity.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2));return not errors

CHANGED={'F1','K1','K3','K5','L5','MOD3',*[f'R{i}' for i in range(43,50)]}
REMOVED={'00296d69-8d26-473e-a031-b1f7c9e9c392','645e6024-53e8-4856-abfd-601d8293c293',
         'aa90d5ca-053d-4c6b-9eb1-f0d0837242b0','ac25139b-e5a1-44d5-a74a-5bcd5d34e80b',
         'bbc5d17f-198c-40ee-b328-3b3556617d04','82e943fd-f951-42cb-8457-5bc613780a1c',
         '17c31813-541e-4835-b2b7-a200793b0bf9','c188d51e-7c18-46f6-a237-ac37867508f4'}

def check_native():
    before=json.loads((ROOT/'before-board.json').read_text())
    tree=parse(ROOT/'working'/'AMR_Power_Safety_A.kicad_pcb')
    fps={next(p[2] for p in nodes(f,'property') if p[1]=='Reference'):f for f in nodes(tree,'footprint')}
    errors=[]
    if set(fps)!=set(before['footprints']):errors.append('Footprint references changed')
    for ref,f in fps.items():
        old=before['footprints'][ref]['full_tree']
        for k in ('at','layer','uuid','path'):
            if node(f,k)!=node(old,k):errors.append(f'{ref} changed {k}')
        if ref not in CHANGED and f!=old:errors.append(f'{ref} unexpected native content change')
        if ref in CHANGED and 'dnp' in node(f,'attr'):errors.append(f'{ref} incorrectly DNP')
    def byuuid(root,k):return {node(n,'uuid')[1]:n for n in nodes(root,k)}
    oldroot=['kicad_pcb',*before['nonfootprint_tree']]
    oldtracks,newtracks=byuuid(oldroot,'segment'),byuuid(tree,'segment')
    removed=set(oldtracks)-set(newtracks);added=set(newtracks)-set(oldtracks)
    if removed!=REMOVED:errors.append('Unexpected removed trace IDs')
    changed=[u for u in oldtracks.keys()&newtracks.keys() if oldtracks[u]!=newtracks[u]]
    if changed:errors.append('Retained original traces changed')
    from collections import Counter
    widths=Counter(float(node(newtracks[u],'width')[1]) for u in added)
    if widths!=Counter({.5:11,5.:2,6.:2}):errors.append(f'Unexpected new trace-width/count inventory: {dict(widths)}')
    oldvias,newvias=byuuid(oldroot,'via'),byuuid(tree,'via')
    if not set(oldvias)<=set(newvias):errors.append('Original via removed')
    if any(oldvias[u]!=newvias[u] for u in oldvias):errors.append('Original via changed')
    if len(newvias)-len(oldvias)!=2:errors.append('Expected two added coil vias')
    for u in set(newvias)-set(oldvias):
        if node(newvias[u],'size')[1]!='0.6' or node(newvias[u],'drill')[1]!='0.3':errors.append('Wrong new via geometry')
    ignored={'footprint','segment','via','zone','net','version','generator','generator_version'}
    def held(t):return [n for n in t[1:] if not isinstance(n,list) or n[0] not in ignored]
    if held(oldroot)!=held(tree):errors.append('Unrelated board setup/graphics/groups changed')
    def zones(t):return {node(z,'uuid')[1]:[n for n in z if not isinstance(n,list) or n[0] not in {'filled_polygon','fill_segments','filled_areas_thickness'}] for z in nodes(t,'zone')}
    if zones(oldroot)!=zones(tree):errors.append('Zone definitions changed beyond fill cache')
    result={'status':'PASS' if not errors else 'FAIL','footprints':len(fps),'all_poses_uuids_paths_preserved':not any('changed at' in e or 'changed uuid' in e or 'changed path' in e for e in errors),'unchanged_original_tracks':len(oldtracks)-len(removed),'removed_obsolete_coil_segments':sorted(removed),'new_trace_width_counts':dict(widths),'original_vias_preserved':len(oldvias),'new_coil_vias':len(newvias)-len(oldvias),'errors':errors}
    (ROOT/'final-native-preservation.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2));return not errors

if __name__=='__main__':
    ok=check_netlists()
    if '--native' in sys.argv:ok=check_native() and ok
    sys.exit(0 if ok else 1)
