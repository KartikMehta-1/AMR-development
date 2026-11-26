"""Generate guarded net-name/TP BOM corrections; NEVER write the native board.

Use KiCad bundled Python. Default generation writes audit/patch assets ONLY.
--chunk N checks the saved board/source/patch hashes, then prints that patch.
"""
from pathlib import Path
import argparse, copy, hashlib, json, re, runpy, sys
import xml.etree.ElementTree as ET

sys.stdout.reconfigure(encoding="utf-8")
PACKET=Path(__file__).resolve().parent
H=runpy.run_path(str(PACKET/"build_initial_board.py"))
parse,dump,child,children,Q,digest,canonical_net_map=(H[k] for k in
    ("parse","dump","child","children","Q","digest","canonical_net_map"))
EXPECTED_INITIAL="29735fe7f8632d0de68cee116b1b83f11bee6d47e4222d99fa978bd56179e6c3"
MAX_CHARS=65000  # One complete old+new detailed C12 line needs >40k characters.

def sha(text): return hashlib.sha256(text.encode("utf-8")).hexdigest()

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--board",type=Path,default=H["PROJECT"]/"AMR_Power_Safety_A.kicad_pcb")
    ap.add_argument("--chunk",type=int)
    args=ap.parse_args()
    manifest_file=PACKET/"initial-board-parity.json"
    if args.chunk is not None:
        m=json.loads(manifest_file.read_text(encoding="utf-8"))
        p=m["patch_chunks"][args.chunk]
        assert p["index"]==args.chunk
        assert digest(args.board)==p["before_sha256"], "Board changed or chunks applied out of order"
        for file,expected in m["sources_sha256"].items():
            if Path(file).resolve()!=args.board.resolve():
                assert digest(Path(file))==expected, ("Source changed",file)
        file=Path(p["file"])
        assert digest(file)==p["patch_sha256"], "Patch asset changed"
        print(file.read_text(encoding="utf-8"),end="")
        return
    assert digest(args.board)==EXPECTED_INITIAL, "Saved initial board changed; refuse correction regeneration"
    source_paths=[args.board,PACKET/"after.xml",PACKET/"pcb-native.net",
                  PACKET/"build_initial_board.py",Path(__file__).resolve(),
                  H["ROOT"]/"PCB/_readability_cleanup_20261008/layout_tools.py",
                  H["ROOT"]/"PCB/_review_ui_controls/inspect_schematic.py",
                  *H["PROJECT"].glob("*.kicad_sch")]
    sources={str(p):digest(p) for p in source_paths}
    xml=ET.parse(PACKET/"after.xml").getroot()
    names=canonical_net_map(xml,PACKET/"pcb-native.net")
    xml_names={int(n.get("code")):n.get("name") for n in xml.findall("nets/net")}
    changed_names={code:dict(before=xml_names[code],after=name) for code,name in names.items() if xml_names[code]!=name}
    source_bom={c.get("ref"):not any(p.get("name")=="exclude_from_bom" for p in c.findall("property"))
                for c in xml.findall("components/comp")}
    raw=args.board.read_text(encoding="utf-8")
    original=parse(raw)
    expected=copy.deepcopy(original)
    token_changes=0
    net_regex=re.compile(r'(\(net\s+(\d+)\s+)("(?:\\.|[^"\\])*")(\))')
    def replace_name(match):
        nonlocal token_changes
        code=int(match.group(2))
        old=json.loads(match.group(3))
        if code==0:
            assert old==""
            return match.group(0)
        assert old==xml_names[code], ("Unexpected existing net name",code,old)
        if old==names[code]: return match.group(0)
        token_changes+=1
        return match.group(1)+json.dumps(names[code],ensure_ascii=False)+match.group(4)
    renamed=net_regex.sub(replace_name,raw)
    tp_changes=[]
    lines=renamed.splitlines(keepends=True)
    for i,line in enumerate(lines):
        if not line.lstrip().startswith("(footprint "): continue
        fp=parse(line.strip())
        ref=str(next(p[2] for p in children(fp,"property") if p[1]=="Reference"))
        if not re.fullmatch(r"TP(?:[1-9]|1[0-9]|20)",ref): continue
        assert source_bom[ref], ("Source TP is excluded from BOM",ref)
        attr=child(fp,"attr")
        assert attr is not None and "exclude_from_bom" in attr, ("Unexpected TP attribute state",ref)
        after=[v for v in attr if v!="exclude_from_bom"]
        before_text,after_text=dump(attr),dump(after)
        assert line.count(before_text)==1
        lines[i]=line.replace(before_text,after_text,1)
        tp_changes.append(ref)
    assert set(tp_changes)=={"TP"+str(n) for n in range(1,21)}, tp_changes
    corrected="".join(lines)
    def transform(node):
        if not isinstance(node,list) or not node: return
        if node[0]=="net":
            code=int(node[1])
            if code: node[2]=Q(names[code])
        if node[0]=="footprint":
            ref=str(next(p[2] for p in children(node,"property") if p[1]=="Reference"))
            if ref in tp_changes:
                attr=child(node,"attr")
                attr[:]=[v for v in attr if v!="exclude_from_bom"]
        for n in node:
            if isinstance(n,list): transform(n)
    transform(expected)
    assert parse(corrected)==expected, "Changes extend beyond net name tokens and approved TP attribute removal"
    old_lines=raw.splitlines(keepends=True)
    assert len(old_lines)==len(lines), "No line-layout change permitted"
    edits=[(i,before,after) for i,(before,after) in enumerate(zip(old_lines,lines)) if before!=after]
    assert edits
    chunks=[]
    state=list(old_lines)
    cursor=0
    header="*** Begin Patch\n*** Update File: "+args.board.resolve().as_posix()+"\n"
    def patch_for(batch):
        return header+"".join("@@\n-"+before.rstrip("\n")+"\n+"+after.rstrip("\n")+"\n" for _,before,after in batch)+"*** End Patch\n"
    while cursor<len(edits):
        batch=[]
        while cursor+len(batch)<len(edits):
            trial=batch+[edits[cursor+len(batch)]]
            if len(patch_for(trial))>MAX_CHARS: break
            batch=trial
        assert batch, ("Correction line exceeds bounded patch size",edits[cursor][0])
        index=len(chunks)
        before="".join(state)
        for line_number,old,new in batch:
            assert state[line_number]==old
            state[line_number]=new
        after="".join(state)
        patch=patch_for(batch)
        file=PACKET/("initial-board-parity-patch-"+format(index,"03d")+".txt")
        file.write_text(patch,encoding="utf-8",newline="\n")
        chunks.append(dict(index=index,file=str(file),characters=len(patch),
                           changed_line_numbers_1based=[n+1 for n,_,_ in batch],patch_sha256=digest(file),
                           before_sha256=digest(args.board) if index==0 else sha(before),after_sha256=sha(after)))
        cursor+=len(batch)
    assert "".join(state)==corrected
    for p,expected_hash in sources.items():
        assert digest(Path(p))==expected_hash, ("Source changed during generation",p)
    audit=dict(sources_sha256=sources,original_board_sha256=EXPECTED_INITIAL,final_board_sha256=sha(corrected),
               exact_endpoint_signatures_matched=len(names),canonical_net_name_changes=changed_names,
               net_name_token_replacements=token_changes,tp_bom_attribute_removals=tp_changes,
               patch_chunks=chunks,max_chunk_characters=MAX_CHARS,
               checks=dict(only_net_name_tokens_and_tp_bom_attrs_changed=True,placements_and_uuids_unchanged=True,
                           net_codes_and_pad_endpoint_assignments_unchanged=True,source_bom_flags_preserved=True,
                           parse_roundtrip_pass=True,native_board_written=False,
                           saved_board_parser_and_drc="PRIMARY integration check; not run on unapplied patch"))
    manifest_file.write_text(json.dumps(audit,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(json.dumps(dict(chunks=len(chunks),largest_chunk_characters=max(p["characters"] for p in chunks),
                          net_names_changed=len(changed_names),net_name_tokens_changed=token_changes,
                          tp_bom_fixes=len(tp_changes),final_board_sha256=audit["final_board_sha256"])))

if __name__=="__main__": main()
