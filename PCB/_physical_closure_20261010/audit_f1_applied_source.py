"""Prove applied F1 sheet differs from planned result ONLY in line endings.

Native files are read-only. Repair only the generated chunk-2 guard after exact
backup+approved-patch reconstruction, normalized equality and parsed-scope proof.
"""
from pathlib import Path
import copy, hashlib, json, runpy

PACKET=Path(__file__).resolve().parent
H=runpy.run_path(str(PACKET/"propose_f1_interface.py"))
parse,child,children,digest=H["parse"],H["child"],H["children"],H["digest"]
MANIFEST=H["MANIFEST"]
SHEET=H["SHEET"]
AUDIT=PACKET/"f1-applied-sheet-normalization-audit.json"

def norm(data): return data.decode("utf-8").replace("\r\n","\n").replace("\r","\n")
def sha(text): return hashlib.sha256(text.encode("utf-8")).hexdigest()
def endings(data):
    return dict(bytes=len(data),crlf=data.count(b"\r\n"),bare_lf=data.count(b"\n")-data.count(b"\r\n"),
                bare_cr=data.count(b"\r")-data.count(b"\r\n"))

def main():
    m=json.loads(MANIFEST.read_text(encoding="utf-8"))
    sheet_key=str(SHEET)
    backup=H["BACKUP"]/SHEET.relative_to(H["PROJECT"])
    assert digest(backup)==m["verified_backup_sha256"][str(backup)]
    assert digest(backup)==m["original_sources_sha256"][sheet_key]
    assert digest(H["BOARD"])==m["original_sources_sha256"][str(H["BOARD"])], "Board changed before F1 application"
    p=m["patches"][1]
    patch=Path(p["file"])
    assert digest(patch)==p["patch_sha256"]
    lines=patch.read_text(encoding="utf-8").splitlines()
    assert lines[:2]==["*** Begin Patch","*** Update File: "+SHEET.as_posix()]
    assert lines[-1]=="*** End Patch"
    hunks=[]
    current=None
    for line in lines[2:-1]:
        if line=="@@":
            current={"before":[],"after":[]}; hunks.append(current)
        else:
            assert current is not None and line[:1] in {"-","+"}, "Unexpected patch context/action"
            current["before" if line[0]=="-" else "after"].append(line[1:])
    assert len(hunks)==2, "Expected only F1 property line and one existing note line"
    original_bytes=backup.read_bytes()
    intended=norm(original_bytes)
    for hunk in hunks:
        before="\n".join(hunk["before"])
        after="\n".join(hunk["after"])
        assert intended.count(before)==1, "Approved patch deletion does not uniquely match backup"
        intended=intended.replace(before,after,1)
    assert sha(intended)==p["target_sha256_after"]==m["final_sheet_sha256"], "Intended result differs from original manifest"
    actual_bytes=SHEET.read_bytes()
    actual=norm(actual_bytes)
    assert actual==intended, "Saved sheet has content differences beyond line-ending representation"
    original_nodes=parse(norm(original_bytes))
    actual_nodes=parse(actual)
    def f1(nodes):
        return next(s for s in children(nodes,"symbol") if any(p[1]=="Reference" and p[2]=="F1" for p in children(s,"property")))
    old_f1,new_f1=f1(original_nodes),f1(actual_nodes)
    assert [n for n in old_f1 if not(isinstance(n,list) and n[0]=="property")]==[n for n in new_f1 if not(isinstance(n,list) and n[0]=="property")]
    old_note=next(t for t in children(original_nodes,"text") if str(t[1]).startswith("BATTERY INPUT AND MAIN PROTECTION"))
    new_note=next(t for t in children(actual_nodes,"text") if str(t[1]).startswith("BATTERY INPUT AND EXTERNAL FUSE LOOP"))
    assert new_note[1]==H["NOTE"]
    assert old_note[2:]==new_note[2:], "Note placement/style/UUID changed"
    for nodes,fuse,note in [(original_nodes,old_f1,old_note),(actual_nodes,new_f1,new_note)]:
        nodes.remove(fuse); nodes.remove(note)
    assert original_nodes==actual_nodes, "Other sheet objects/cached library changed"
    old_props={str(p[1]):p for p in children(old_f1,"property")}
    new_props={str(p[1]):p for p in children(new_f1,"property")}
    changed=sorted(k for k in new_props if k not in old_props or new_props[k]!=old_props[k])
    assert set(old_props)<=set(new_props), "Existing property removed"
    allowed={"Footprint","Description","Manufacturer","Manufacturer Part Number","Datasheet",
             "External Fuse Manufacturer","External Fuse Part Number","External Holder Manufacturer","External Holder Part Number",
             "Mating Plug Manufacturer","Mating Plug Part Number","Assembly Inventory","Interface Pin Contract","Selection Status"}
    assert set(changed)==allowed
    assert old_props["Value"]==new_props["Value"] and old_props["Reference"]==new_props["Reference"]
    # Every other chunk-2 source guard must still pass unchanged.
    for path,expected in m["patches"][2]["expected_sources_before"].items():
        if path!=sheet_key:
            assert digest(Path(path))==expected, ("Other source changed",path)
    actual_hash=digest(SHEET)
    audit=dict(backup=str(backup),backup_sha256=digest(backup),approved_patch=str(patch),approved_patch_sha256=digest(patch),
               intended_normalized_sha256=sha(intended),actual_normalized_sha256=sha(actual),actual_byte_sha256=actual_hash,
               original_endings=endings(original_bytes),actual_endings=endings(actual_bytes),
               changed_property_names=changed,
               checks=dict(exact_backup_plus_approved_patch_reconstruction=True,actual_normalized_text_exactly_equals_intended=True,
                           parsed_changes_only_F1_property_values_and_one_note_text=True,reference_value_and_all_electrical_objects_unchanged=True,
                           cached_library_and_other_sheet_objects_unchanged=True,other_chunk2_guards_unchanged=True,native_writes=False),
               audit_helper_sha256=digest(Path(__file__).resolve()),emitter_sha256=digest(PACKET/"propose_f1_interface.py"))
    AUDIT.write_text(json.dumps(audit,indent=2)+"\n",encoding="utf-8")
    m["patches"][2]["expected_sources_before"][sheet_key]=actual_hash
    m["patches"][2]["expected_sources_before"][str(AUDIT)]=digest(AUDIT)
    m["patches"][2]["expected_sources_before"][str(Path(__file__).resolve())]=digest(Path(__file__).resolve())
    m["planned_final_sheet_normalized_sha256"]=m["final_sheet_sha256"]
    m["final_sheet_sha256"]=actual_hash
    m["applied_sheet_normalization_audit"]=dict(file=str(AUDIT),sha256=digest(AUDIT),
        reason="Exact intended normalized text and parsed scope proved; applied file preserves CRLF representation",
        original_predicted_normalized_sha256=sha(intended),verified_actual_byte_sha256=actual_hash)
    MANIFEST.write_text(json.dumps(m,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    print(json.dumps(audit,indent=2))

if __name__=="__main__": main()
