"""Emit scoped patches, never write native KiCad files."""
from pathlib import Path
import copy, runpy

HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]
L=runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
NATIVE=L['PROJECT']

def addition(path, content):
    assert not path.exists(), path
    return '*** Add File: '+path.as_posix()+'\n'+'\n'.join('+'+s for s in content.splitlines())+'\n'

parts=[]
mapping={
    'J2':'PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012',
    'J8':'Molex_90130-1120_2x10_P2.54mm_Vertical_CA4',
    'J10':'Molex_90130-1140_2x20_P2.54mm_Vertical_CA4',
    'K1':'Panasonic_CB1a_ACB36101_ROUND_DRAFT',
}
for name in list(mapping.values())[:3]:
    source=HERE/'Candidates.pretty'/f'{name}.kicad_mod'
    parts.append(addition(NATIVE/'AMR_Power.pretty'/source.name,source.read_text(encoding='utf-8')))
k1='''(footprint "Panasonic_CB1a_ACB36101_ROUND_DRAFT" (version 20241229) (generator "pcbnew")
 (layer "F.Cu") (attr through_hole)
 (descr "SOURCE PLACEMENT ONLY. Panasonic ASCTB220E202410 bottom map mirrored. Round3.2mm is engineering substitute, NOT maker rectangular opening. Finished-hole minimum3.1mm, sample/joint/process HOLD. Conservative envelope; body datum unknown. No current/thermal qualification.")
 (property "Reference" "REF**" (at -9 -17) (layer "F.SilkS") (effects (font (size 1 1) (thickness .15))))
 (property "Value" "ACB36101 DRAFT" (at -9 17) (layer "F.Fab") (effects (font (size 1 1) (thickness .15))))
 (fp_rect (start -26 -15) (end 6 15) (stroke (width .1) (type solid)) (fill none) (layer "F.Fab"))
 (fp_rect (start -27 -16) (end 7 16) (stroke (width .05) (type solid)) (fill none) (layer "F.CrtYd"))
 (fp_text user "BODY DATUM / FIT HOLD" (at -9 13) (layer "F.Fab") (effects (font (size 1 1) (thickness .15))))
 (pad "30" thru_hole rect (at 0 0) (size 5.2 5.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
 (pad "87" thru_hole circle (at -17.9 0) (size 5.2 5.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
 (pad "86" thru_hole circle (at -9.5 -8.4) (size 5.2 5.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
 (pad "85" thru_hole circle (at -9.5 8.4) (size 5.2 5.2) (drill 3.2) (layers "*.Cu" "*.Mask"))
)
'''
parts.append(addition(NATIVE/'AMR_Power.pretty'/f"{mapping['K1']}.kicad_mod",k1))
for filename in ['01_pack_entry.kicad_sch','07_connectors.kicad_sch']:
    raw, entries=L['load'](filename)
    for _,a in entries:
        if a[0]!='symbol': continue
        ref=str(L['prop'](a,'Reference')[2])
        if ref not in mapping:continue
        L['prop'](a,'Footprint')[2]=L['Quoted']('AMR_Power:'+mapping[ref])
        def hidden(name,value):
            found=next((p for p in L['children'](a,'property') if p[1]==name),None)
            if found: found[2]=L['Quoted'](value)
            else:
                p=copy.deepcopy(L['prop'](a,'Footprint'));p[1:3]=[L['Quoted'](name),L['Quoted'](value)];a.append(p)
        if ref=='K1':
            hidden('Manufacturer Part Number','ACB36101')
            hidden('Selection Status','DRAFT physical assignment; round-hole substitute, body datum/sample fit/process/current duty HOLD')
        else:
            hidden('Manufacturer','Phoenix Contact' if ref=='J2' else 'Molex')
            hidden('Manufacturer Part Number',{'J2':'1720796','J8':'90130-1120','J10':'90130-1140'}[ref])
            hidden('Selection Status','NOMINAL drawing-derived assignment; current revision, sample-fit and harness mapping HOLD')
            hidden('Assembly Note','Three solder legs per pole are all common; pad1 positive by PCB top-view contract. Verify mate polarity.' if ref=='J2' else 'CA4 maker drawing: CKT1 top-left, CKT2 lower-left. Odd/even continuation and wire-entry mirror require harness continuity verification. No generic IDC body/model.')
    parts.append(L['emit'](filename,raw,entries))
print('*** Begin Patch\n'+''.join(parts)+'*** End Patch')
