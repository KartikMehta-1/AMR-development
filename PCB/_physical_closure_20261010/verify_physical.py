"""Fresh source-only checks and rendered audit evidence; no native edits."""
from pathlib import Path
import csv, hashlib, json, runpy, subprocess, xml.etree.ElementTree as ET
import fitz
H=Path(__file__).resolve().parent
REPO=H.parents[1]
L=runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
G=runpy.run_path(str(REPO/'PCB/_relay_selection_20261009/audit_relay_selection.py'))['graph']
P=L['PROJECT'];CLI='C:/Program Files/KiCad/9.0/bin/kicad-cli.exe'
root=P/'AMR_Power_Safety_A.kicad_sch'
for cmd in [['sch','export','netlist','--format','kicadxml','-o',str(H/'after.xml'),str(root)],['sch','erc','--format','json','-o',str(H/'after-erc.json'),str(root)],['sch','export','pdf','-o',str(H/'schematics-current.pdf'),str(root)]]:
    subprocess.run([CLI,*cmd],check=True)
b,bn=G(REPO/'PCB/_design_completion_20261010/after.xml');a,an=G(H/'after.xml')
assert bn==an and set(b)==set(a),'Unexpected functional connectivity or component change'
erc=json.loads((H/'after-erc.json').read_text(encoding='utf-8'))
assert sum(len(s['violations']) for s in erc['sheets'])==0
backup=P.parent/'backup-before-physical-closure-20261010'
dnp=[];refs={}
for src in P.glob('*.kicad_sch'):
    before=L['parse']((backup/src.name).read_text(encoding='utf-8'))
    now=L['parse'](src.read_text(encoding='utf-8'))
    for kind in ['sheet','hierarchical_label','wire','junction','no_connect','label']:
        assert L['children'](before,kind)==L['children'](now,kind),(src.name,kind)
    for sym in L['children'](now,'symbol'):
        ref=str(L['prop'](sym,'Reference')[2])
        if ref.startswith('#'):continue
        refs[ref]=sym
        if L['child'](sym,'dnp')[1]=='yes' and ref not in dnp:dnp.append(ref)
assert sorted(dnp)==['J11','J7','K2','RPRE1'],dnp
assert L['child'](refs['F8'],'dnp')[1]=='no'
missing=[];mapped=[]
with (H/'assembly_inventory.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['Reference','Value','Footprint','MPN','DNP','Status','Additional physical assembly parts'])
    for ref,c in sorted(a.items()):
        fp=c['footprint'] or '';props=dict(c['properties'])
        if not fp:missing.append(ref)
        else:
            lib,n=fp.split(':',1)
            d=P/'AMR_Power.pretty' if lib=='AMR_Power' else Path('C:/Program Files/KiCad/9.0/share/kicad/footprints')/(lib+'.pretty')
            assert (d/(n+'.kicad_mod')).exists(),(ref,fp)
            mapped.append(ref)
        extra=''
        if ref.startswith('MOD'):extra='PCB-A2x1720796 headers+2x1777833 mates; external converter/card, cables and card-side connectors separately counted'
        elif ref=='F1':extra='PCB-A1x1720796 header+1x1777833 mate; external0498030.M fuse+04980900ZXT holder+supported two-POSITIVE harness/lugs separately counted; NOT a PCB fuse-body land'
        elif ref.startswith('F') and ref!='F1':extra='1xKeystone3568 holder plus named Eaton ATM element'
        w.writerow([ref,c['value'],fp,props.get('Manufacturer Part Number',props.get('MPN','')),ref in dnp,props.get('Selection Status',''),extra])
pdf=fitz.open(H/'schematics-current.pdf')
for i in [1,2,3,4,6,7]:
    pg=pdf[i];r=pg.rect
    pg.get_pixmap(matrix=fitz.Matrix(1.8,1.8),alpha=False).save(H/f'sheet-page-{i+1:02d}.png')
    if i in [1,3,4]:
        pg.get_pixmap(matrix=fitz.Matrix(2.3,2.3),clip=fitz.Rect(0,0,r.width*.95,r.height*.49),alpha=False).save(H/f'upper-page-{i+1:02d}.png')
    if i==6:
        pg.get_pixmap(matrix=fitz.Matrix(2.3,2.3),clip=fitz.Rect(r.width*.68,0,r.width,r.height*.9),alpha=False).save(H/'regulator-notes.png')
result={'components':len(a),'nets':len(an),'erc_violations':0,'exact_nets_unchanged':True,'hierarchy_wires_labels_unchanged':True,'assigned_footprints':len(mapped),'blank_footprints':missing,'dnp':sorted(dnp),'F8_intended_population':True,'source_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(P.glob('*.kicad_sch'))},'netlist_sha256':hashlib.sha256((H/'after.xml').read_bytes()).hexdigest(),'visual_gate':'PENDING final manual inspection','hardware':'NOT RUN','simulation':'NOT RUN','fabrication_release':False}
(H/'physical-verification.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps(result,indent=2))
