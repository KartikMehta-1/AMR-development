"""Move the exact trailing F1 node inside the board root; emit only guarded patch.
No native writes. Existing 189-footprint root is checked byte-for-byte vs backup.
"""
from pathlib import Path
import hashlib, json, runpy, sys

sys.stdout.reconfigure(encoding="utf-8")
PACKET=Path(__file__).resolve().parent
H=runpy.run_path(str(PACKET/"propose_f1_interface.py"))
BOARD,BACKUP=H["BOARD"],H["BACKUP"]
parse,child,children,digest=H["parse"],H["child"],H["children"],H["digest"]
AUDIT=PACKET/"f1-root-tail-repair.json"
PATCH=PACKET/"f1-root-tail-repair-patch.txt"
EXPECTED_BAD="1a7b9c3d72406ab8f17b513df8ac26d14f45b5068ddfcc7283b51e1f1d0cfdd6"

def roots(text):
    spans=[]; depth=0; quoted=False; escaped=False; start=None
    for i,c in enumerate(text):
        if quoted:
            if escaped: escaped=False
            elif c=="\\": escaped=True
            elif c=='"': quoted=False
            continue
        if c=='"': quoted=True
        elif c=='(':
            if depth==0: start=i
            depth+=1
        elif c==')':
            depth-=1
            assert depth>=0
            if depth==0: spans.append((start,i+1))
        elif depth==0: assert c.isspace(), "Unexpected token outside top-level root"
    assert depth==0 and not quoted
    return spans

def main():
    if "--emit" in sys.argv:
        m=json.loads(AUDIT.read_text(encoding="utf-8"))
        for path,expected in m["sources_sha256"].items(): assert digest(Path(path))==expected, ("Source changed",path)
        assert not list(H["PROJECT"].glob("*.lck")), "Editor lock present"
        assert digest(PATCH)==m["patch_sha256"]
        print(PATCH.read_text(encoding="utf-8"),end="")
        return
    assert digest(BOARD)==EXPECTED_BAD, "Unexpected board; refuse tail repair"
    assert not list(H["PROJECT"].glob("*.lck")), "Editor lock present"
    sources={str(p):digest(p) for p in [BOARD,H["SHEET"],H["TARGET"],H["NATIVE"],PACKET/"after.xml",
                                        H["MANIFEST"],Path(__file__).resolve(),PACKET/"propose_f1_interface.py",
                                        PACKET/"build_initial_board.py",BACKUP/BOARD.name]}
    raw=BOARD.read_bytes().decode("utf-8")
    spans=roots(raw)
    assert len(spans)==2
    base=parse(raw[slice(*spans[0])]); f1=parse(raw[slice(*spans[1])])
    assert base[0]=="kicad_pcb" and f1[0]=="footprint"
    assert len(children(base,"footprint"))==189
    assert next(p[2] for p in children(f1,"property") if p[1]=="Reference")=="F1"
    raw_lines=raw.splitlines(keepends=True)
    assert raw_lines[-2].strip()==")" and raw_lines[-1].lstrip().startswith("(footprint ")
    assert raw_lines[-1].endswith("\n")
    assert parse(raw_lines[-1].strip())==f1
    # Prove the whole existing root, including all existing component bytes,
    # equals the saved pre-F1 board; only the extra trailing node was added.
    original_root="".join(raw_lines[:-1])
    assert original_root.encode("utf-8")== (BACKUP/BOARD.name).read_bytes()
    marker=raw_lines[-3].rstrip("\r\n")
    assert '"INITIAL_PLACEMENT_STAGE_017"' in marker and raw.count(marker)==1
    corrected="".join(raw_lines[:-2])+raw_lines[-1]+raw_lines[-2]
    correct_spans=roots(corrected)
    assert len(correct_spans)==1
    after=parse(corrected)
    assert after[0]=="kicad_pcb" and len(children(after,"footprint"))==190
    expected_base=base+[f1]
    assert after==expected_base, "Repair changes more than F1 containment"
    planned=json.loads(H["MANIFEST"].read_text(encoding="utf-8"))
    final_hash=hashlib.sha256(corrected.encode("utf-8")).hexdigest()
    assert final_hash==planned["final_board_sha256"], "Corrected file differs from originally intended byte result"
    board_nets={int(n[1]):str(n[2]) for n in children(base,"net")}
    native=parse(H["NATIVE"].read_text(encoding="utf-8"))
    native_f1={}
    for net in children(child(native,"nets"),"net"):
        for node in children(net,"node"):
            if child(node,"ref")[1]=="F1": native_f1[str(child(node,"pin")[1])]=str(child(net,"name")[1])
    assert set(native_f1)=={"1","2"} and not any("PACK_NEG" in n for n in native_f1.values())
    pads=[]
    for pad in children(f1,"pad"):
        if not str(pad[1]): continue
        code,name=int(child(pad,"net")[1]),str(child(pad,"net")[2])
        assert board_nets[code]==name==native_f1[str(pad[1])]
        pads.append(dict(number=str(pad[1]),net_code=code,net_name=name))
    assert len(pads)==6 and sum(p["number"]=="1" for p in pads)==3 and sum(p["number"]=="2" for p in pads)==3
    # Full explicit unchanged marker context, exact old suffix deletion and exact
    # new suffix replacement. Never an anchorless addition at EOF.
    patch="*** Begin Patch\n*** Update File: "+BOARD.as_posix()+"\n@@\n "+marker+"\n"+"".join("-"+l.rstrip("\r\n")+"\n" for l in raw_lines[-2:])+"".join("+"+l.rstrip("\r\n")+"\n" for l in [raw_lines[-1],raw_lines[-2]])+"*** End Patch\n"
    assert len(patch)<10000
    PATCH.write_text(patch,encoding="utf-8",newline="\n")
    for path,expected in sources.items(): assert digest(Path(path))==expected, ("Source changed during audit",path)
    audit=dict(sources_sha256=sources,patch_sha256=digest(PATCH),patch_characters=len(patch),
               before_sha256=EXPECTED_BAD,after_sha256=final_hash,F1_pad_map=pads,
               checks=dict(input_two_roots_detected=True,existing189_root_byte_exact_to_verified_backup=True,
                           candidate_single_root_kicad_pcb=True,candidate190_footprint_children=True,
                           candidate_equals_original_intended_byte_sha256=True,F1_node_byte_exact_reordered_only=True,
                           F1_pad_codes_names_match_current_board_and_new_native_netlist=True,
                           no_existing_nodes_placement_uuid_nets_changed=True,explicit_unique_marker_context=True,native_writes=False))
    AUDIT.write_text(json.dumps(audit,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(audit,indent=2))

if __name__=="__main__": main()
