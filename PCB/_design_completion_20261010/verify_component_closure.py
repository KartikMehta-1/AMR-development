"""Read native sources; generate audit, BOM inventory and visual evidence."""
from pathlib import Path
import csv, hashlib, json, runpy, subprocess
import fitz

OUT=Path(__file__).resolve().parent
REPO=OUT.parents[1]
NATIVE=REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
CLI='C:/Program Files/KiCad/9.0/bin/kicad-cli.exe'
T=runpy.run_path(str(REPO/'PCB/_relay_selection_20261009/audit_relay_selection.py'))
L=runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
root=NATIVE/'AMR_Power_Safety_A.kicad_sch'
subprocess.run([CLI,'sch','export','netlist','--format','kicadxml','-o',str(OUT/'after.xml'),str(root)],check=True)
subprocess.run([CLI,'sch','erc','--format','json','-o',str(OUT/'after-erc.json'),str(root)],check=True)
b,bn=T['graph'](OUT/'before.xml');a,an=T['graph'](OUT/'after.xml')
expected={n:list(v) for n,v in bn.items()}
health='/Connectors/AUX_HEALTHY_NODE'
expected[health]=sorted([x for x in expected[health] if x not in [('R60','1'),('R71','1')]]+[('U13','2')])
expected['/Connectors/AUX_BUF_OUT']=[('R60','1'),('R71','1'),('U13','4')]
expected['/LOGIC_3V3']=sorted(expected['/LOGIC_3V3']+[('C36','1'),('U13','5')])
gnd=next(n for n,v in bn.items() if ('J1','2') in v)
expected[gnd]=sorted(expected[gnd]+[('C36','2'),('U13','3')])
expected['unconnected-(U13-NC-Pad1)']=[('U13','1')]
assert expected==an,'Unexpected functional connectivity delta'
assert set(a)==set(b)|{'U13','C36'}
assert a['U11']['libsource']['part']=='TLV803EA30DBZR'
assert a['U13']['libsource']['part']=='SN74LVC1G17DBVR'
assert a['R45']['value']=='33.2k 0.1% OVLO'
assert a['R63']['value']=='470 1% AUX FEED'
assert a['R68']['value']=='100k 1% HEALTH PULLUP'
assert a['D10']['value']=='SB560 5A 60V CATCH DIODE'
assert dict(a['D10']['properties'])['Manufacturer Part Number']=='SB560-E3/54'
assert a['RSH1']['footprint']=='AMR_Power:R_Shunt_Bourns_CSS4J_4026_DRAFT'
assert a['RSH1']['value']=='1m 1% 8W KELVIN'
assert a['RSH2']['value']=='5m 1% 1W KELVIN'
for ref in ['RSH2','RSH3','RSH4']:
    assert a[ref]['footprint']=='Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm'
    assert len([pin for nodes in an.values() for r,pin in nodes if r==ref])==4
# Hierarchy objects are entirely unchanged; functional changes are child-local.
backup=NATIVE.parent/'backup-before-component-closure-20261010'
for path in NATIVE.glob('*.kicad_sch'):
    before=L['parse']((backup/path.name).read_text(encoding='utf-8'))
    after=L['parse'](path.read_text(encoding='utf-8'))
    for kind in ['sheet','hierarchical_label']:
        assert L['children'](before,kind)==L['children'](after,kind),(path.name,kind)
errors=json.loads((OUT/'after-erc.json').read_text(encoding='utf-8'))
violations=sum(len(s['violations']) for s in errors['sheets'])
assert violations==0,violations
missing=[];dnp=[];mapped=[]
with (OUT/'component_inventory.csv').open('w',encoding='utf-8-sig',newline='') as f:
    writer=csv.writer(f);writer.writerow(['Reference','Value','Footprint','Manufacturer','MPN','Holder MPN','Holder Quantity','DNP','Status','Assembly Note'])
    for ref,c in sorted(a.items()):
        props=dict(c['properties']);fp=c['footprint'] or '';is_dnp=props.get('dnp') is not None
        if is_dnp:dnp.append(ref)
        if not fp:missing.append(ref)
        else:
            lib,name=fp.split(':',1)
            directory=NATIVE/'AMR_Power.pretty' if lib=='AMR_Power' else Path('C:/Program Files/KiCad/9.0/share/kicad/footprints')/(lib+'.pretty')
            assert (directory/(name+'.kicad_mod')).exists(),(ref,fp)
            mapped.append(ref)
        writer.writerow([ref,c['value'],fp,props.get('Manufacturer',''),props.get('Manufacturer Part Number',''),props.get('Holder Manufacturer Part Number',''),props.get('Holder Quantity',''),is_dnp,props.get('Selection Status',props.get('Procurement Specification','')),props.get('Assembly Note','')])
subprocess.run([CLI,'sch','export','pdf','-o',str(OUT/'current.pdf'),str(root)],check=True)
doc=fitz.open(OUT/'current.pdf')
for i,page in enumerate(doc):
    page.get_pixmap(matrix=fitz.Matrix(1.15,1.15),alpha=False).save(OUT/f'page-{i+1:02d}.png')
    if i in [1,3,4,6,7]:
        r=page.rect
        # Reference-resolution crops preserve field legibility.
        page.get_pixmap(matrix=fitz.Matrix(2,2),clip=fitz.Rect(0,r.height*.48,r.width*.75,r.height*.9),alpha=False).save(OUT/f'close-{i+1:02d}.png')
result=dict(components_before=len(b),components_after=len(a),nets_before=len(bn),nets_after=len(an),erc_violations=violations,
    intended_net_delta_only=True,hierarchical_interfaces_unchanged=True,assigned_footprints=len(mapped),blank_footprints=missing,
    changed_component_metadata=sum(a.get(r)!=b.get(r) for r in set(a)|set(b)),
    source_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in NATIVE.glob('*.kicad_sch')},
    package_source_hashes={str(p.relative_to(NATIVE)):hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in sorted(list(NATIVE.glob('*.kicad_sym'))+list(NATIVE.glob('fp-lib-table'))+list((NATIVE/'AMR_Power.pretty').glob('*.kicad_mod')))},
    netlist_sha256=hashlib.sha256((OUT/'after.xml').read_bytes()).hexdigest(),
    rendered_pdf_sha256=hashlib.sha256((OUT/'current.pdf').read_bytes()).hexdigest(),
    visual_review='PENDING manual inspection of final renders',simulation='NOT RUN',hardware='NOT RUN',fabrication_release=False)
(OUT/'verification.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k!='source_hashes'},indent=2))
