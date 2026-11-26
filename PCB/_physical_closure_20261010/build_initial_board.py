"""Generate apply_patch for initial PCB-A placement; never write native files.
Run with KiCad9 bundled Python. JSON/CSV audits may be generated in this packet.
No traces/zones/current qualification. Deterministic packing and pad-net mapping.
"""
from pathlib import Path
import argparse, csv, difflib, hashlib, json, math, re, runpy, sys, uuid
import xml.etree.ElementTree as ET
import pcbnew

sys.stdout.reconfigure(encoding="utf-8")
ROOT = Path(__file__).resolve().parents[2]
PACKET = Path(__file__).resolve().parent
PROJECT = ROOT / "PCB/AMR_Power_Safety_A/AMR_Power_Safety_A"
H = runpy.run_path(str(ROOT / "PCB/_readability_cleanup_20261008/layout_tools.py"))
parse, dump, child, children, Q = (H[k] for k in ("parse","dump","child","children","Quoted"))
FP_BASE = Path("C:/Program Files/KiCad/9.0/share/kicad/footprints")
NS = uuid.UUID("03a5c1d0-1f04-4b65-a3fa-94a6292eb56d")

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def num(v):
    return format(float(v), ".6f").rstrip("0").rstrip(".") or "0"

def replace(a, key, node):
    a[:] = [v for v in a if not (isinstance(v,list) and v and v[0] == key)]
    a.append(node)

def uid(key):
    return str(uuid.uuid5(NS, key))

def compact_dump(node):
    """Remove optional whitespace ONLY; parentheses delimit KiCad lexer tokens."""
    if not isinstance(node,list): return dump(node)
    result=""
    for token in map(compact_dump,node):
        if result and not (result.endswith(")") or token.startswith("(")):
            result+=" "
        result+=token
    return "("+result+")"

def remap_uuids(a, key):
    for i,v in enumerate(a):
        if isinstance(v,list):
            if v and v[0] == "uuid":
                v[1] = Q(uid(key + "/" + str(i)))
            else:
                remap_uuids(v, key + "/" + str(i))

def property_node(name, value, x=0, y=0, layer="F.Fab", hide=True):
    p = ["property",Q(name),Q(value),["at",num(x),num(y),"0"],["layer",Q(layer)],
         ["effects",["font",["size","1","1"],["thickness","0.15"]]]]
    if hide:
        p.append(["hide","yes"])
    return p

def overlap(a,b):
    return a[0] < b[2]-1e-7 and b[0] < a[2]-1e-7 and a[1] < b[3]-1e-7 and b[1] < a[3]-1e-7

def canonical_net_map(xml,native_file):
    """Match exports by complete endpoint signature, NEVER by display-name escaping."""
    native=parse(Path(native_file).read_text(encoding="utf-8"))
    by_signature={}
    for net in children(child(native,"nets"),"net"):
        signature=tuple(sorted((str(child(n,"ref")[1]),str(child(n,"pin")[1])) for n in children(net,"node")))
        assert signature and signature not in by_signature, ("Ambiguous native endpoint signature",signature)
        by_signature[signature]=str(child(net,"name")[1])
    result={}
    used=set()
    for net in xml.findall("nets/net"):
        signature=tuple(sorted((n.get("ref"),n.get("pin")) for n in net.findall("node")))
        assert signature in by_signature, ("XML endpoint signature absent from native export",net.get("name"))
        assert signature not in used, ("Ambiguous XML endpoint signature",signature)
        used.add(signature)
        result[int(net.get("code"))]=by_signature[signature]
    assert used==set(by_signature), "Native/XML connectivity differs"
    return result

ZONES = {
 "converter": (25,159,255,198),
 "connector": (25,25,255,69),
 "fuse": (25,71,255,89),
 "master": (25,91,80,128),
 "drive": (82,91,138,127),
 "arm": (140,91,196,127),
 "measurement": (198,91,255,127),
 "logic": (25,129,158,156),
 "status_usb": (160,129,255,156),
}

def zone_for(comp):
    ref = comp["ref"]
    if ref.startswith("MOD"): return "converter"
    if ref.startswith("J"): return "connector"
    if ref.startswith("F"): return "fuse"
    sheet = comp["sheet"]
    if "Pack Entry" in sheet: return "master"
    if "Drive Safety" in sheet: return "drive"
    if "Arm Safety" in sheet: return "arm"
    if "Current" in sheet: return "measurement"
    if "Connector" in sheet: return "status_usb"
    if ref in {"U9","C30","C31","R43","R44","R45","R46","R47","R48","Q8","Q9","Q10","Q11"}:
        return "status_usb"
    return "logic"

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--netlist",type=Path,default=PACKET/"after.xml")
    ap.add_argument("--native-netlist",type=Path,default=PACKET/"pcb-native.net")
    ap.add_argument("--board",type=Path,default=PROJECT/"AMR_Power_Safety_A.kicad_pcb")
    ap.add_argument("--audit-prefix",type=Path,default=PACKET/"initial-board")
    ap.add_argument("--emit-chunks-only",action="store_true",help="Generate bounded patch assets; print compact manifest summary")
    ap.add_argument("--chunk",type=int,help="Print a previously generated chunk after checking current board/source hashes")
    args = ap.parse_args()
    assert args.audit_prefix.resolve().parent == PACKET.resolve(), "Audit outputs restricted to task packet"
    if args.chunk is not None:
        audit=json.loads(args.audit_prefix.with_suffix(".json").read_text(encoding="utf-8"))
        item=audit["patch_chunks"][args.chunk]
        assert item["index"] == args.chunk
        assert digest(args.board) == item["before_sha256"], "Board changed or chunks applied out of order"
        for p,expected in audit["sources_sha256"].items():
            if Path(p).resolve() != args.board.resolve():
                assert digest(Path(p)) == expected, ("Source changed; regenerate from original empty board",p)
        patch_file=Path(item["file"])
        assert digest(patch_file) == item["patch_sha256"], "Patch asset changed"
        print(patch_file.read_text(encoding="utf-8"),end="")
        return
    raw = args.board.read_text(encoding="utf-8")
    existing = parse(raw)
    assert not any(children(existing,k) for k in ("footprint","segment","via","zone","gr_line","gr_rect")), "Existing board is not empty; refuse overwrite"
    xml = ET.parse(args.netlist).getroot()
    canonical_names=canonical_net_map(xml,args.native_netlist)
    sch = Path(xml.findtext("design/source"))
    root_uuid = str(child(parse(sch.read_text(encoding="utf-8")),"uuid")[1])
    sources = {str(args.netlist):digest(args.netlist), str(args.native_netlist):digest(args.native_netlist),
               str(args.board):digest(args.board), str(sch):digest(sch)}
    for source in [Path(__file__).resolve(), PROJECT/"fp-lib-table",
                   ROOT/"PCB/_readability_cleanup_20261008/layout_tools.py",
                   ROOT/"PCB/_review_ui_controls/inspect_schematic.py",
                   PACKET/"connectors-UNCONNECTED.kicad_pcb", *PROJECT.glob("*.kicad_sch")]:
        sources[str(source)]=digest(source)
    pins, nets = {}, []
    for n in xml.findall("nets/net"):
        code=int(n.get("code"))
        name=canonical_names[code]
        nets.append((code,name))
        for p in n.findall("node"):
            key=(p.get("ref"),p.get("pin"))
            assert key not in pins or pins[key] == (code,name), key
            pins[key]=(code,name)
    assert xml.find("components/comp[@ref='F8']/property[@name='dnp']") is None, "Refresh netlist: F8 still DNP"
    libs = {"AMR_Power":PROJECT/"AMR_Power.pretty"}
    for l in children(parse((PROJECT/"fp-lib-table").read_text(encoding="utf-8")),"lib"):
        uri=str(child(l,"uri")[1]).replace("${KIPRJMOD}",str(PROJECT))
        libs[str(child(l,"name")[1])] = Path(uri)
    comps, omitted = [], []
    for c in xml.findall("components/comp"):
        ref, fp = c.get("ref"), c.findtext("footprint","").strip()
        props={p.get("name"):p.get("value","") for p in c.findall("property")}
        sheet=c.find("sheetpath")
        stamps=c.findtext("tstamps","").split()
        assert stamps, ref
        if not fp:
            omitted.append(dict(ref=ref,reason="blank footprint",dnp="dnp" in props,pins={p:n[1] for (r,p),n in pins.items() if r==ref}))
            continue
        lib,name=fp.split(":",1)
        folder=libs.get(lib,FP_BASE/(lib+".pretty"))
        file=folder/(name+".kicad_mod")
        assert file.is_file(), (ref, file)
        sources[str(file)] = digest(file)
        a=parse(file.read_text(encoding="utf-8"))
        a[1]=Q(fp)
        remap_uuids(a,ref)
        for k in ("version","generator","generator_version","embedded_fonts"):
            a[:]=[v for v in a if not (isinstance(v,list) and v and v[0]==k)]
        replace(a,"uuid",["uuid",Q(uid(ref+"/footprint"))])
        replace(a,"at",["at","0","0","0"])
        path="/"+"/".join([root_uuid]+[s for s in sheet.get("tstamps").split("/") if s]+[stamps[0]])
        replace(a,"path",["path",Q(path)])
        a[:]=[v for v in a if not (isinstance(v,list) and v and v[0]=="property" and v[1] in {"Reference","Value","Sheetname","Sheetfile"})]
        a.append(property_node("Value",c.findtext("value","")))
        a.append(property_node("Sheetname",props.get("Sheetname","")))
        a.append(property_node("Sheetfile",props.get("Sheetfile","")))
        attrs=child(a,"attr")
        # Symbol BOM intent wins over a stock footprint's library-only exclusion.
        if attrs is not None:
            attrs[:]=[v for v in attrs if v!="exclude_from_bom"]
        if "exclude_from_bom" in props:
            if attrs is None:
                attrs=["attr"]
                a.append(attrs)
            attrs.append("exclude_from_bom")
        if "dnp" in props:
            if attrs is None: a.append(["attr","dnp"])
            elif "dnp" not in attrs: attrs.append("dnp")
        physical_pads=[]
        active=set()
        for p in children(a,"pad"):
            padnum=str(p[1])
            if padnum:
                active.add(padnum)
                code,name=pins.get((ref,padnum),(0,""))
                replace(p,"net",["net",str(code),Q(name)])
                physical_pads.append(dict(number=padnum,net_code=code,net_name=name,
                                          local_xy=child(p,"at")[1:3],pad_type=p[2]))
        absent={p:n[1] for (r,p),n in pins.items() if r==ref and p not in active}
        permitted={p:n for p,n in absent.items() if ref=="MOD2" and p in {"5","6"} and n.startswith("unconnected-")}
        assert absent == permitted, ("Schematic pin missing footprint pad",ref,absent)
        loaded=pcbnew.FootprintLoad(str(folder),file.stem)
        assert loaded is not None, ref
        box=loaded.GetBoundingBox(False,False)
        body=[box.GetX()/1e6,box.GetY()/1e6,(box.GetX()+box.GetWidth())/1e6,(box.GetY()+box.GetHeight())/1e6]
        # Include explicit reference clearance ABOVE every actual physical drawing/pad box.
        # Full-body conservative rectangles also prevent copper and courtyard overlaps.
        ref_y=body[1]-1.6
        mid=(body[0]+body[2])/2
        ref_width=max(3, len(ref)*0.9)
        local=[min(body[0],mid-ref_width/2)-1.5,ref_y-1.0,
               max(body[2],mid+ref_width/2)+1.5,body[3]+1.5]
        a.append(property_node("Reference",ref,mid,ref_y,"F.SilkS",False))
        for g in children(a,"fp_text"):
            if g[1]=="reference":
                a.remove(g)
            elif g[1]=="value" and "hide" not in g:
                g.append("hide")
        comps.append(dict(ref=ref,fp=fp,a=a,source=str(file),sheet=sheet.get("names"),
                          stamps=stamps,path=path,pads=physical_pads,missing_nc=permitted,
                          dnp="dnp" in props,local=local,body=body))
    # Reserve broad connectors first, then branch power parts, then tiny support parts.
    order={"converter":0,"connector":1,"fuse":2,"master":3,"drive":4,"arm":5,"measurement":6,"logic":7,"status_usb":8}
    comps.sort(key=lambda c:(order[zone_for(c)],-(c["local"][2]-c["local"][0])*(c["local"][3]-c["local"][1]),c["ref"]))
    occupied=[]
    fallback=[]
    for c in comps:
        zone=zone_for(c)
        w,h=c["local"][2]-c["local"][0],c["local"][3]-c["local"][1]
        result=None
        regional_spill={"measurement":(82,112,196,128),"status_usb":(198,112,255,128)}
        regions=[ZONES[zone]]
        if zone in regional_spill: regions.append(regional_spill[zone])
        if zone!="converter": regions.append((24,24,256,157))
        for region_i,(x0,y0,x1,y1) in enumerate(regions):
            for row in range(int(math.ceil((y1-y0-h)*2))+1):
                y=y0+row/2
                for col in range(int(math.ceil((x1-x0-w)*2))+1):
                    x=x0+col/2
                    rect=[x,y,x+w,y+h]
                    if rect[2]>x1+1e-8 or rect[3]>y1+1e-8: continue
                    if not any(overlap(rect,r) for _,r in occupied):
                        result=(rect,region_i)
                        break
                if result: break
            if result: break
        assert result, ("No non-overlapping placement space",c["ref"],zone,w,h)
        rect,region_i=result
        tx,ty=rect[0]-c["local"][0],rect[1]-c["local"][1]
        replace(c["a"],"at",["at",num(tx),num(ty),"0"])
        c["placement"]=dict(x=tx,y=ty,rotation=0,zone=zone,packing_rect=rect,preferred_zone=region_i==0)
        if region_i: fallback.append(c["ref"])
        occupied.append((c["ref"],rect))
    board=["kicad_pcb",["version","20241229"],["generator",Q("pcbnew")],["generator_version",Q("9.0")],
           ["general",["thickness","1.6"]],["paper",Q("A3")]]
    layers=child(parse((PACKET/"connectors-UNCONNECTED.kicad_pcb").read_text(encoding="utf-8")),"layers")
    layers.insert(2,["4",Q("In1.Cu"),"signal"])
    layers.insert(3,["6",Q("In2.Cu"),"signal"])
    board.append(layers)
    stack=["stackup",["layer",Q("F.Mask"),["type",Q("Top Solder Mask")],["thickness","0.01"]],
           ["layer",Q("F.Cu"),["type",Q("copper")],["thickness","0.035"]]]
    for i,(thick,copper) in enumerate([(.18,"In1.Cu"),(1.08,"In2.Cu"),(.18,"B.Cu")],1):
        stack.append(["layer",Q("dielectric "+str(i)),["type",Q("core" if i==2 else "prepreg")],
                      ["thickness",num(thick)],["material",Q("FR4")],["epsilon_r","4.5"],["loss_tangent","0.02"]])
        stack.append(["layer",Q(copper),["type",Q("copper")],["thickness","0.035"]])
    stack.append(["layer",Q("B.Mask"),["type",Q("Bottom Solder Mask")],["thickness","0.01"]])
    board.append(["setup",stack,["pad_to_mask_clearance","0"]])
    board.append(["net","0",Q("")])
    board.extend(["net",str(code),Q(name)] for code,name in nets)
    for i,(p,q) in enumerate([((20,20),(260,20)),((260,20),(260,200)),((260,200),(20,200)),((20,200),(20,20))]):
        board.append(["gr_line",["start",*map(num,p)],["end",*map(num,q)],["stroke",["width","0.05"],["type","default"]],
                      ["layer",Q("Edge.Cuts")],["uuid",Q(uid("edge/"+str(i)))]])
    def serialize(nodes):
        return "(kicad_pcb\n "+"\n ".join(dump(n) for n in nodes[1:])+"\n)\n"
    def marker(stage):
        return ["gr_text",Q("INITIAL_PLACEMENT_STAGE_"+format(stage,"03d")),["at","255","197"],
                ["layer",Q("Cmts.User")],["uuid",Q(uid("placement-stage-marker"))],
                ["effects",["font",["size","0.7","0.7"],["thickness","0.1"]],["justify","right"]]]
    def make_patch(before,after):
        # Unique replaced staging marker anchors each update without repeating a
        # potentially huge preceding footprint as context.
        diff=list(difflib.unified_diff(before.splitlines(),after.splitlines(),n=0,lineterm=""))[2:]
        return "*** Begin Patch\n*** Update File: "+args.board.resolve().as_posix()+"\n"+"\n".join(
            "@@" if line.startswith("@@") else line for line in diff)+"\n*** End Patch\n"
    patch_chunks=[]
    def save_chunk(index,before,after,refs):
        patch=make_patch(before,after)
        assert len(patch)<=40000, ("Chunk exceeds bounded handoff",index,len(patch),refs)
        file=PACKET/(args.audit_prefix.name+"-patch-"+format(index,"03d")+".txt")
        file.write_text(patch,encoding="utf-8",newline="\n")
        patch_chunks.append(dict(index=index,file=str(file),characters=len(patch),refs=refs,
                                  patch_sha256=digest(file),before_sha256=digest(args.board) if index==0 else hashlib.sha256(before.encode("utf-8")).hexdigest(),
                                  after_sha256=hashlib.sha256(after.encode("utf-8")).hexdigest()))
    state=board+[marker(0)]
    current=serialize(state)
    save_chunk(0,raw,current,[])
    cursor=0
    while cursor<len(comps):
        index=len(patch_chunks)
        batch=[]
        while cursor+len(batch)<len(comps):
            trial=batch+[comps[cursor+len(batch)]]
            updated=serialize(state[:-1]+[c["a"] for c in trial]+[marker(index)])
            if len(make_patch(current,updated))>40000: break
            batch=trial
        assert batch, ("Single footprint exceeds patch size",comps[cursor]["ref"])
        state=state[:-1]+[c["a"] for c in batch]+[marker(index)]
        updated=serialize(state)
        save_chunk(index,current,updated,[c["ref"] for c in batch])
        current=updated
        cursor+=len(batch)
    candidate=current
    assert parse(candidate)==state
    for p,expected in sources.items():
        assert digest(Path(p))==expected, ("Source changed during generation",p)
    manifest=dict(netlist=str(args.netlist),sources_sha256=sources,source_components=len(xml.findall("components/comp")),
                  imported=len(comps),omitted=omitted,named_nets=len(nets),tracks=0,vias=0,zones=0,
                  envelope_mm=[20,20,260,200],stackup="PROVISIONAL4layer1.6mm4x35um copper, NOT current/rating-qualified",
                  packing="conservative actual-footprint rectangles +1.5mm margin + reference clearance;0.5mm grid",
                  preferred_zone_fallback_refs=fallback,
                  path_rule_source="https://raw.githubusercontent.com/KiCad/kicad-source-mirror/9.0/pcbnew/netlist_reader/pcb_netlist.cpp",
                  path_rule="root+sheetUUIDs+FIRSTsymbolUUID only; all multiunit UUIDs preserved in audit",
                  components=[{k:v for k,v in c.items() if k not in {"a","local","body"}} for c in comps],
                  patch_chunks=patch_chunks,
                  candidate_sha256=hashlib.sha256(candidate.encode("utf-8")).hexdigest(),
                  checks=dict(packing_no_overlap=True,inside_edge_clearance=True,pad_net_mapping=True,
                              raw_board_parser="NOT RUN by generator; primary must load generated patch board",
                              drc="NOT RUN; expect all connections unrouted"))
    args.audit_prefix.with_suffix(".json").write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    with args.audit_prefix.with_suffix(".csv").open("w",newline="",encoding="utf-8") as f:
        writer=csv.DictWriter(f,fieldnames=["ref","footprint","x_mm","y_mm","rotation","zone","preferred_zone","dnp","path"])
        writer.writeheader()
        for c in comps:
            p=c["placement"]
            writer.writerow(dict(ref=c["ref"],footprint=c["fp"],x_mm=p["x"],y_mm=p["y"],rotation=p["rotation"],zone=p["zone"],
                                 preferred_zone=p["preferred_zone"],dnp=c["dnp"],path=c["path"]))
    summary=dict(imported=len(comps),omitted=[o["ref"] for o in omitted],net_count=len(nets),zone_fallback=fallback,
                 chunks=len(patch_chunks),largest_chunk_characters=max(p["characters"] for p in patch_chunks),
                 final_sha256=manifest["candidate_sha256"])
    if args.emit_chunks_only: print(json.dumps(summary))
    else:
        print(make_patch(raw,candidate),end="")
        print(json.dumps(summary),file=sys.stderr)
if __name__=="__main__":
    main()
