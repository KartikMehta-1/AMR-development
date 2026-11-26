"""Resolve remaining rendered field collisions without moving any electrical anchor."""
from layout_tools import *

patches=[]
for f in ['07_connectors.kicad_sch','05_current_monitoring.kicad_sch']:
    raw,e=load(f)
    wireends=[]
    for _,a in e:
        if a[0]=='wire':
            wireends.append([tuple(map(float,p[1:3])) for p in children(child(a,'pts'),'xy')])
    for original,a in e:
        if f=='07_connectors.kicad_sch' and a[0]=='label':
            at=child(a,'at');pt=tuple(map(float,at[1:3]))
            others=[q if p==pt else p for p,q in wireends if pt in [p,q]]
            right=any(q[0]>pt[0] and q[1]==pt[1] for q in others)
            left=any(q[0]<pt[0] and q[1]==pt[1] for q in others)
            justify(a,'right' if right and not left else 'left','bottom')
            if a[1]=='OPTO_DRIVER_GATE' and pt==(276.86,229.87):
                # Rotate this repeated gate label, keeping its electrical anchor.
                set_at(a,*pt,90);justify(a,'right','bottom')
        elif f=='07_connectors.kicad_sch' and a[0]=='symbol':
            ref=str(prop(a,'Reference')[2])
            if ref.startswith('Q'):
                x,y=map(float,child(a,'at')[1:3])
                horizontal_field(a,'Reference',x+10.16,y-12.7,1.27)
        elif f=='05_current_monitoring.kicad_sch' and a[0]=='symbol' and prop(a,'Reference')[2]=='TP2':
            at=child(a,'at');set_at(a,float(at[1]),float(at[2]),270)
    for original,a in e:
        old=parse(original)
        if old[0] in ['wire','junction','hierarchical_label','no_connect']:assert a==old
        if old[0]=='symbol':
            assert child(a,'at')[1:3]==child(old,'at')[1:3]
            for name in ['Reference','Value','Footprint','Datasheet']:assert prop(a,name)[2]==prop(old,name)[2]
        if old[0]=='label':assert child(a,'at')[1:3]==child(old,'at')[1:3] and a[1]==old[1]
    patches.append(emit(f,raw,e))
print('*** Begin Patch\n'+''.join(patches)+'*** End Patch')
