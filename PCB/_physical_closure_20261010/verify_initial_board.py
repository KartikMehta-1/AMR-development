"""Independent saved PCB parser, net/pad/path and bounds checks. No native writes."""
from pathlib import Path
import hashlib, json, re, runpy, xml.etree.ElementTree as ET
import pcbnew
H=Path(__file__).resolve().parent
P=H.parents[1]/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
src=P/'AMR_Power_Safety_A.kicad_pcb'
manifest=json.loads((H/'initial-board.json').read_text(encoding='utf-8'))
depth=0;roots=0
for token in re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+',src.read_text(encoding='utf-8')):
    if token=='(':
        if depth==0:roots+=1
        depth+=1
    elif token==')':
        depth-=1
        assert depth>=0,'Unbalanced native board'
assert depth==0 and roots==1,('Native board must have one top-level root',roots,depth)
board=pcbnew.LoadBoard(str(src));assert board
L=runpy.run_path(str(H.parents[1]/'PCB/_readability_cleanup_20261008/layout_tools.py'))
parse,child,children=L['parse'],L['child'],L['children']
expected={}
xml=ET.parse(H/'after.xml')
native=parse((H/'pcb-native.net').read_text(encoding='utf-8'))
xml_signatures={tuple(sorted((p.get('ref'),p.get('pin')) for p in n.findall('node'))) for n in xml.findall('./nets/net')}
native_signatures=set()
for n in children(child(native,'nets'),'net'):
    pairs=tuple(sorted((str(child(p,'ref')[1]),str(child(p,'pin')[1])) for p in children(n,'node')))
    native_signatures.add(pairs)
    for key in pairs:expected[key]=str(child(n,'name')[1])
assert native_signatures==xml_signatures,'Native and XML endpoint graphs differ'
source={c.get('ref'):c for c in xml.findall('./components/comp')}
footprints=list(board.GetFootprints());assert len(footprints)==190,len(footprints)
assert board.GetCopperLayerCount()==4
assert len(list(board.GetTracks()))==0 and board.GetAreaCount()==0
actual_refs=[];pad_count=0;problems=[];path_errors=[];inside=[]
M={c['ref']:c for c in manifest['components']}
M['F1']={'path':'/ce804f79-e15c-4ae5-a49b-e4a5c7e46a65/a7b0dbf4-b4de-4305-a58d-5de0afa32578/16c7d086-47dc-4942-b04e-678db8077437'}
for fp in footprints:
    ref=fp.GetReference();assert ref in source and ref not in actual_refs
    actual_refs.append(ref)
    fpid=fp.GetFPID()
    assert str(fpid.GetLibNickname())+':'+str(fpid.GetLibItemName())==source[ref].findtext('footprint'),ref
    actual_path=str(fp.GetPath().AsString())
    if actual_path!=M[ref]['path']:path_errors.append((ref,actual_path,M[ref]['path']))
    present=set()
    for pad in fp.Pads():
        num=pad.GetNumber();name=pad.GetNetname();pad_count+=1
        if not num:
            assert not name,(ref,'mechanical pad has a net',name)
            continue
        present.add(num)
        if expected.get((ref,num),'')!=name:problems.append((ref,num,name,expected.get((ref,num),'')))
    missing=[pin for (r,pin),net in expected.items() if r==ref and pin not in present]
    assert not missing or ref=='MOD2' and set(missing)=={'5','6'},(ref,missing)
    box=fp.GetBoundingBox(False,False)
    bounds=[box.GetX()/1e6,box.GetY()/1e6,(box.GetX()+box.GetWidth())/1e6,(box.GetY()+box.GetHeight())/1e6]
    if not (20<=bounds[0]<=bounds[2]<=260 and 20<=bounds[1]<=bounds[3]<=200):inside.append((ref,bounds))
assert not problems,problems
assert not path_errors,path_errors
assert not inside,inside
assert set(source)-set(actual_refs)=={'J7','J11','K2','RPRE1'}
f1=next(fp for fp in footprints if fp.GetReference()=='F1')
f1pads=list(f1.Pads())
assert sorted(p.GetNumber() for p in f1pads if p.GetNumber())==['1','1','1','2','2','2']
assert expected[('F1','1')].endswith('PACK_RAW_POS') and expected[('F1','2')].endswith('PACK_FUSED_POS')
assert set(p.GetNetname() for p in f1pads if p.GetNumber())=={expected[('F1','1')],expected[('F1','2')]}
assert all('PACK_NEG' not in p.GetNetname() for p in f1pads),'F1 loop is positive-only'
result={'saved_board_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'netlist_sha256':hashlib.sha256((H/'after.xml').read_bytes()).hexdigest(),'native_netlist_sha256':hashlib.sha256((H/'pcb-native.net').read_bytes()).hexdigest(),'kicad_parser':'PASS','imported_footprints':len(footprints),'physical_pads':pad_count,'omitted_refs':sorted(set(source)-set(actual_refs)),'exact_pad_net_and_schematic_paths':'PASS','inside_provisional_outline':'PASS','copper_layers':4,'tracks_vias_zones':0,'routing':'NOT STARTED','placement':'INITIAL functional-group staging; not optimized/frozen','mechanical_electrical_release':'NOT APPROVED','drc':'See separate initial-board-drc.json; unrouted errors expected','visual':'PENDING final manual inspection'}
(H/'saved-board-verification.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps(result,indent=2))
