"""Guarded F1 external-fuse HEADER interface patch emitter; no native writes."""
from pathlib import Path
import argparse, copy, difflib, hashlib, json, runpy, sys
import pcbnew

sys.stdout.reconfigure(encoding="utf-8")
PACKET=Path(__file__).resolve().parent
H=runpy.run_path(str(PACKET/"build_initial_board.py"))
parse,dump,child,children,Q,uid,replace,property_node,digest=(H[k] for k in
    ("parse","dump","child","children","Q","uid","replace","property_node","digest"))
PROJECT=H["PROJECT"]
BACKUP=PROJECT.parent/"backup-before-f1-interface-20261010"
NAME="F1_External_Positive_Fuse_Loop_Phoenix1720796_6Leg_DRAFT"
FPID="AMR_Power:"+NAME
MANIFEST=PACKET/"f1-interface-proposal.json"
HEADER=PROJECT/"AMR_Power.pretty/PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012.kicad_mod"
TARGET=PROJECT/"AMR_Power.pretty"/(NAME+".kicad_mod")
SHEET=PROJECT/"01_pack_entry.kicad_sch"
BOARD=PROJECT/"AMR_Power_Safety_A.kicad_pcb"
NATIVE=PACKET/"pcb-native.net"
DESCRIPTION="EXTERNAL FUSE LOOP / RAW+ FUSED+ BOTH POSITIVE. PCB header ONLY; external fuse and mechanically supported holder are NOT PCB solder lands. Neither pole is PACK_NEG."
NOTE="""BATTERY INPUT AND EXTERNAL FUSE LOOP

J1 brings PACK_RAW_POS and PACK_NEG onto the board.
F1 footprint is HEADER ONLY for an EXTERNAL fuse/holder:
0498030.M MIDI fuse + mechanically supported 04980900ZXT.
F1.1 RAW+ -> holder; holder -> F1.2 FUSED+. BOTH POSITIVE.
Neither pole is GND/PACK_NEG. NO jumper and NO HOT-PLUG.

Header1720796 and mate1777833 are separate assembly items.
30A remains provisional; hot-current/coding/mounting are HOLD.
Keep the short unfused J1-to-holder path shielded and supported."""

def sha(text): return hashlib.sha256(text.encode("utf-8")).hexdigest()

def rect(box): return [v/1e6 for v in (box.GetX(),box.GetY(),box.GetX()+box.GetWidth(),box.GetY()+box.GetHeight())]

def occupied(fp):
    boxes=[rect(fp.GetBoundingBox(False,False))]
    for item in [fp.Reference(),fp.Value(),*fp.GraphicalItems()]:
        if isinstance(item,pcbnew.PCB_TEXT) and item.IsVisible(): boxes.append(rect(item.GetBoundingBox()))
    return [min(b[0] for b in boxes),min(b[1] for b in boxes),max(b[2] for b in boxes),max(b[3] for b in boxes)]

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--chunk",type=int)
    args=ap.parse_args()
    if args.chunk is not None:
        m=json.loads(MANIFEST.read_text(encoding="utf-8"))
        c=m["patches"][args.chunk]
        for path,expected in c["expected_sources_before"].items():
            file=Path(path)
            assert (digest(file) if file.exists() else None)==expected, ("Source changed or patches out of order",path)
        for path,expected in m["verified_backup_sha256"].items(): assert digest(Path(path))==expected
        for lock in PROJECT.glob("*.lck"): raise AssertionError(("Editor lock present",str(lock)))
        file=Path(c["file"])
        assert digest(file)==c["patch_sha256"]
        print(file.read_text(encoding="utf-8"),end="")
        return
    assert not TARGET.exists(), "Local F1 interface target already exists"
    assert not list(PROJECT.glob("*.lck")), "Editor lock present"
    backups={}
    for file in [SHEET,BOARD,HEADER]:
        saved=BACKUP/file.relative_to(PROJECT)
        assert saved.is_file() and digest(saved)==digest(file), ("Verified current backup required",file,saved)
        backups[str(saved)]=digest(saved)
    source_paths=[SHEET,BOARD,HEADER,NATIVE,PROJECT/"AMR_Power_Safety_A.kicad_sch",
                  PROJECT/"fp-lib-table",PACKET/"f1-mounting.md",Path(__file__).resolve(),PACKET/"build_initial_board.py"]
    initial={str(p):digest(p) for p in source_paths}
    initial[str(TARGET)]=None
    fp=parse(HEADER.read_text(encoding="utf-8"))
    source_geometry=copy.deepcopy(fp)
    fp[1]=Q(NAME)
    replace(fp,"descr",["descr",Q(DESCRIPTION)])
    for p in children(fp,"property"):
        if p[1]=="Reference": replace(p,"at",["at","3.81","-10","0"])
        if p[1]=="Value": p[2]=Q("EXTERNAL FUSE LOOP RAW+ FUSED+ BOTH POSITIVE"); p.append(["hide","yes"])
    labels=[("BOTH POSITIVE",-8),("1 RAW+ TO HOLDER",-6),("2 FUSED+ RETURN",-4)]
    for text,y in labels:
        fp.append(["fp_text","user",Q(text),["at","3.81",str(y),"0"],["layer",Q("F.SilkS")],
                   ["effects",["font",["size","0.7","0.7"],["thickness","0.12"]]]])
    for key in ["pad","fp_rect"]: assert children(fp,key)==children(source_geometry,key), "Header lands/body changed"
    library_text="(footprint "+dump(fp[1])+"\n "+"\n ".join(dump(n) for n in fp[2:])+"\n)\n"
    assert parse(library_text)==fp
    raw_sheet=SHEET.read_text(encoding="utf-8")
    sheet=parse(raw_sheet)
    f1=next(s for s in children(sheet,"symbol") if any(p[1]=="Reference" and p[2]=="F1" for p in children(s,"property")))
    original_f1=copy.deepcopy(f1)
    assert child(f1,"dnp")[1]=="no" and child(f1,"in_bom")[1]=="yes" and child(f1,"on_board")[1]=="yes"
    props={str(p[1]):p for p in children(f1,"property")}
    assert props["Footprint"][2]==""
    values={"Footprint":FPID,"Description":DESCRIPTION,"Manufacturer":"Phoenix Contact",
            "Manufacturer Part Number":"1720796","Datasheet":"https://media.digikey.com/pdf/Data%20Sheets/Phoenix%20Contact%20PDFs/1720796.pdf",
            "External Fuse Manufacturer":"Littelfuse","External Fuse Part Number":"0498030.M",
            "External Holder Manufacturer":"Littelfuse","External Holder Part Number":"04980900ZXT",
            "Mating Plug Manufacturer":"Phoenix Contact","Mating Plug Part Number":"1777833",
            "Assembly Inventory":"Separate PCB header1720796, mate1777833, external MIDI fuse0498030.M, holder04980900ZXT, insulated positive-only harness, rated lugs/fasteners/strain relief; no soldered MIDI holder claim.",
            "Interface Pin Contract":"F1.1 PACK_RAW_POS -> external holder input; external holder output -> F1.2 PACK_FUSED_POS. RAW+ FUSED+ BOTH POSITIVE; neither is PACK_NEG; no bridge/bypass; no hot-plug.",
            "Selection Status":"NOMINAL SOURCE INTERFACE ONLY; crossmate/keying, live contacts, short unfused path protection, hot30A derating, lug/holder/cable mounting and trace sizing HOLD."}
    for name,value in values.items():
        if name in props: props[name][2]=Q(value)
        else:
            new=copy.deepcopy(props["Footprint"]); new[1]=Q(name); new[2]=Q(value); f1.append(new)
    assert [n for n in f1 if not(isinstance(n,list) and n[0]=="property")]==[n for n in original_f1 if not(isinstance(n,list) and n[0]=="property")]
    assert props["Value"][2]==next(p[2] for p in children(original_f1,"property") if p[1]=="Value")
    old_line=next(l for l in raw_sheet.splitlines() if '(property "Reference" "F1" ' in l)
    new_line=old_line[:len(old_line)-len(old_line.lstrip())]+dump(f1)
    updated_sheet=raw_sheet.replace(old_line,new_line,1)
    note=next(t for t in children(sheet,"text") if str(t[1]).startswith("BATTERY INPUT AND MAIN PROTECTION"))
    assert NOTE.count("\n")+1<=12
    assert updated_sheet.count(dump(note[1]))==1
    updated_sheet=updated_sheet.replace(dump(note[1]),dump(Q(NOTE)),1)
    note[1]=Q(NOTE)
    assert parse(updated_sheet)==sheet, "Unexpected schematic change"
    native=parse(NATIVE.read_text(encoding="utf-8"))
    comp=next(c for c in children(child(native,"components"),"comp") if child(c,"ref")[1]=="F1")
    native_pin_names={}
    for net in children(child(native,"nets"),"net"):
        for node in children(net,"node"):
            if child(node,"ref")[1]=="F1": native_pin_names[str(child(node,"pin")[1])]=str(child(net,"name")[1])
    assert set(native_pin_names)=={"1","2"}
    assert native_pin_names["1"].endswith("PACK_RAW_POS") and native_pin_names["2"].endswith("PACK_FUSED_POS")
    assert not any("PACK_NEG" in n for n in native_pin_names.values())
    raw_board=BOARD.read_text(encoding="utf-8")
    board_nodes=parse(raw_board)
    existing=children(board_nodes,"footprint")
    assert len(existing)==189 and not any(p[2]=="F1" for f in existing for p in children(f,"property") if p[1]=="Reference")
    board_nets={str(n[2]):int(n[1]) for n in children(board_nodes,"net")}
    f1_map={pin:(board_nets[name],name) for pin,name in native_pin_names.items()}
    root=str(child(parse((PROJECT/"AMR_Power_Safety_A.kicad_sch").read_text(encoding="utf-8")),"uuid")[1])
    path="/"+"/".join([root]+[p for p in str(child(child(comp,"sheetpath"),"tstamps")[1]).split("/") if p]+[str(child(comp,"tstamps")[1])])
    assert path.endswith(str(child(f1,"uuid")[1])), "Native component and source UUID differ"
    mounted=pcbnew.FootprintLoad(str(HEADER.parent),HEADER.stem)
    mounted.Reference().SetText("F1"); mounted.Reference().SetVisible(True)
    mounted.Value().SetVisible(False)
    loaded_board=pcbnew.LoadBoard(str(BOARD))
    others=[(f.GetReference(),occupied(f)) for f in loaded_board.GetFootprints()]
    chosen=None
    candidates=[(220,60)]+[(x/2,y/2) for y in range(102,131) for x in range(416,473)]
    for x,y in candidates:
        mounted.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x),pcbnew.FromMM(y)))
        mounted.Reference().SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x+3.81),pcbnew.FromMM(y-10)))
        body=rect(mounted.GetBoundingBox(False,False))
        ref_box=rect(mounted.Reference().GetBoundingBox())
        # Marking lines lie between reference and body, centered X+3.81.
        bounds=[min(body[0],ref_box[0])-1,min(body[1],ref_box[1])-1,max(body[2],ref_box[2])+1,max(body[3],ref_box[3])+1]
        conflicts=[ref for ref,r in others if H["overlap"](bounds,[r[0]-.5,r[1]-.5,r[2]+.5,r[3]+.5])]
        if not conflicts and bounds[0]>=22 and bounds[1]>=22 and bounds[2]<=258 and bounds[3]<=198:
            chosen=dict(x=x,y=y,rotation=0,bounds_with_reference_margin=bounds,physical_body_bounds=body,overlap_refs=conflicts)
            break
    assert chosen, "No safe nominal header placement; return unsuitable"
    board_fp=copy.deepcopy(fp); board_fp[1]=Q(FPID)
    for key in ["version","generator","generator_version","embedded_fonts"]:
        board_fp[:]=[n for n in board_fp if not(isinstance(n,list) and n[0]==key)]
    H["remap_uuids"](board_fp,"F1")
    replace(board_fp,"uuid",["uuid",Q(uid("F1/footprint"))])
    replace(board_fp,"at",["at",str(chosen["x"]),str(chosen["y"]),"0"])
    replace(board_fp,"path",["path",Q(path)])
    for p in children(board_fp,"property"):
        if p[1]=="Reference": p[2]=Q("F1")
        if p[1]=="Value": p[2]=Q(str(props["Value"][2]))
    board_fp.extend([property_node("Sheetname","Pack Entry"),property_node("Sheetfile","01_pack_entry.kicad_sch"),
                     property_node("Description",DESCRIPTION),property_node("Manufacturer","Phoenix Contact"),property_node("Manufacturer Part Number","1720796")])
    for pad in children(board_fp,"pad"):
        if str(pad[1]):
            code,name=f1_map[str(pad[1])]
            replace(pad,"net",["net",str(code),Q(name)])
    assert len([p for p in children(board_fp,"pad") if str(p[1])])==6
    tail=raw_board.rfind("\n)")
    assert tail>=0 and raw_board[tail:].strip()==")"
    updated_board=raw_board[:tail]+"\n "+dump(board_fp)+raw_board[tail:]
    parsed_after=parse(updated_board)
    assert children(parsed_after,"footprint")[:-1]==existing, "Moved or changed another footprint"
    assert [n for n in parsed_after if not(isinstance(n,list) and n[0]=="footprint")]==[n for n in board_nodes if not(isinstance(n,list) and n[0]=="footprint")]
    assert children(parsed_after,"footprint")[-1]==board_fp
    patches=[]
    state=dict(initial)
    for index,(file,before,after,kind) in enumerate([(TARGET,None,library_text,"add_local_header_interface"),(SHEET,raw_sheet,updated_sheet,"F1_properties_and_short_note_only"),(BOARD,raw_board,updated_board,"append_F1_no_existing_board_changes")]):
        if before is None:
            patch="*** Begin Patch\n*** Add File: "+file.as_posix()+"\n"+"\n".join("+"+l for l in after.splitlines())+"\n*** End Patch\n"
        else:
            diff=list(difflib.unified_diff(before.splitlines(),after.splitlines(),n=0,lineterm=""))[2:]
            patch="*** Begin Patch\n*** Update File: "+file.as_posix()+"\n"+"\n".join("@@" if l.startswith("@@") else l for l in diff)+"\n*** End Patch\n"
        assert len(patch)<=20000
        asset=PACKET/("f1-interface-patch-"+format(index,"03d")+".txt")
        asset.write_text(patch,encoding="utf-8",newline="\n")
        before_state=dict(state); state[str(file)]=sha(after)
        patches.append(dict(index=index,file=str(asset),target=str(file),kind=kind,characters=len(patch),patch_sha256=digest(asset),
                            expected_sources_before=before_state,target_sha256_after=sha(after)))
    for p,expected in initial.items(): assert (digest(Path(p)) if Path(p).exists() else None)==expected, ("Source changed during generation",p)
    manifest=dict(proposal_only=True,native_writes=False,verified_backup_sha256=backups,original_sources_sha256=initial,patches=patches,
                  F1=dict(ref="F1",fp=FPID,path=path,source=str(TARGET),source_sha256=sha(library_text),
                          sheet="/Pack Entry/",stamps=[str(child(f1,"uuid")[1])],dnp=False,missing_nc={},
                          placement=dict(x=chosen["x"],y=chosen["y"],rotation=chosen["rotation"],zone="f1_external_loop",preferred_zone=True),
                          pads=[dict(number=str(p[1]),net_code=f1_map[str(p[1])][0],net_name=f1_map[str(p[1])][1],
                                     local_xy=child(p,"at")[1:3],pad_type=p[2]) for p in children(board_fp,"pad") if str(p[1])]),
                  placement=chosen,board_unit_path=path,physical_pad_net_map={pin:dict(code=code,name=name,repeated_pads=3) for pin,(code,name) in f1_map.items()},
                  header="Phoenix1720796",mate="Phoenix1777833",external_fuse="Littelfuse0498030.M",external_holder="Littelfuse04980900ZXT",
                  final_board_sha256=sha(updated_board),final_sheet_sha256=sha(updated_sheet),interface_footprint_sha256=sha(library_text),
                  checks=dict(backup_matches_current_sources=True,header_pad_geometry_unchanged=True,six_active_legs_two_positive_nodes=True,
                              source_electrical_graph_and_cached_library_unchanged=True,existing_189_board_footprints_identical=True,
                              other_board_nodes_net_codes_uuids_routing_unchanged=True,nominal_header_bounds_reference_collision_check=True,
                              no_dnp_bridge_or_negative_pole_added=True,source_note_lines=NOTE.count("\n")+1,
                              fresh_visual_and_saved_native_ERC_DRC="PRIMARY after application; not run on unapplied proposal"),
                  holds=["Crossmate/keying and electrically live connector contacts; NO HOT-PLUG",
                         "Unfused J1->PCB->holder path shielding, fuse coordination and battery fault current",
                         "Hot30A connector, mate, solder, copper, cable and lug thermal qualification",
                         "External holder mechanical support, cover access, harness bend/strain relief and mating-plug envelope",
                         "Manufacturer drawing/current delivery revision and assembly process reconciliation"])
    MANIFEST.write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(json.dumps(dict(patches=len(patches),placement=chosen,pin_map=manifest["physical_pad_net_map"],
                          final_board_sha256=manifest["final_board_sha256"],largest_patch_characters=max(p["characters"] for p in patches))))

if __name__=="__main__": main()
