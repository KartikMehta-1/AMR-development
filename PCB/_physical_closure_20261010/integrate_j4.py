"""Emit an explicitly held J4 legacy geometry / project-polarity draft."""
from pathlib import Path
import copy, runpy
H=Path(__file__).resolve().parent
L=runpy.run_path(str(H.parents[1]/'PCB/_readability_cleanup_20261008/layout_tools.py'))
n='AMASS_XT30PW-M_J4_Pos1_Neg2_MAP_HOLD'
d=L['PROJECT']/'AMR_Power.pretty'/f'{n}.kicad_mod'
assert not d.exists()
parts=['*** Add File: '+d.as_posix()+'\n'+'\n'.join('+'+s for s in (H/'J4_Candidates.pretty'/d.name).read_text(encoding='utf-8').splitlines())+'\n']
f='07_connectors.kicad_sch'
raw,es=L['load'](f)
for _,a in es:
    if a[0]!='symbol' or L['prop'](a,'Reference')[2]!='J4':continue
    L['prop'](a,'Footprint')[2]=L['Quoted']('AMR_Power:'+n)
    for k,v in [('Manufacturer','AMASS'),('Manufacturer Part Number','XT30PW-M legacy V1.2 only; NOT M30'),('Selection Status','SOURCE PLACEMENT DRAFT; exact variant, factory polarity, fit and mate HOLD'),('Assembly Note','Project pad1 positive at(-5,0), pad2 negative at(0,0); IDs swapped from stock KiCad to preserve ORIN_PWR_POS/PACK_NEG. Stock geometry/silk are not manufacturer polarity proof. Verify molded +/- and exact sample before any connection. Recess/shroud powered male contacts; no live service mating.'),('Datasheet','https://store.comet.bg/download-file.php?id=30571')]:
        p=next((p for p in L['children'](a,'property') if p[1]==k),None)
        if p:p[2]=L['Quoted'](v)
        else:
            p=copy.deepcopy(L['prop'](a,'Footprint'));p[1:3]=[L['Quoted'](k),L['Quoted'](v)];a.append(p)
parts.append(L['emit'](f,raw,es))
print('*** Begin Patch\n'+''.join(parts)+'*** End Patch')
