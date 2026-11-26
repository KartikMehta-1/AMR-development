"""Guarded geometric spacing and redundant visual links on proven existing nets."""
import xml.etree.ElementTree as ET
from layout_tools import *

patches=[]
f='AMR_Power_Safety_A.kicad_sch'
raw,e=load(f)
def scale_coords(a):
    if not isinstance(a,list):return
    if a and a[0] in ['at','xy']:
        a[1:3]=[fmt(float(v)*2) for v in a[1:3]]
    elif a and a[0]=='size' and len(a)==3:
        # Sheet rectangle only; font sizes remain unchanged.
        pass
    else:
        for v in a:scale_coords(v)
for original,a in e:
    if a[0]=='paper':a[1]=Quoted('A2')
    elif a[0] in ['wire','junction','label','sheet']:
        scale_coords(a)
        if a[0]=='sheet':
            size=child(a,'size');size[1:3]=[fmt(float(v)*2) for v in size[1:3]]
            if prop(a,'Sheetname')[2]=='Connectors':
                set_at(prop(a,'Sheetname'),558.8,200.66,0)
    elif a[0]=='text':set_at(a,25.4,350.52,0)
    old=parse(original)
    if old[0]=='wire':
        op=children(child(old,'pts'),'xy');np=children(child(a,'pts'),'xy')
        assert all(float(n[1])==float(o[1])*2 and float(n[2])==float(o[2])*2 for o,n in zip(op,np))
    elif old[0]=='sheet':
        assert child(a,'instances')==child(old,'instances')
        assert prop(a,'Sheetfile')[2]==prop(old,'Sheetfile')[2]
        for o,n in zip(children(old,'pin'),children(a,'pin')):
            assert o[1:3]==n[1:3] and child(o,'uuid')==child(n,'uuid')
            assert [float(v)*2 for v in child(o,'at')[1:3]]==list(map(float,child(n,'at')[1:3]))
patches.append(emit(f,raw,e))

f='07_connectors.kicad_sch'
raw,e=load(f)
tree=ET.parse(Path(__file__).parent/'before.xml')
groups=[frozenset((n.get('ref'),n.get('pin')) for n in net.findall('node')) for net in tree.findall('./nets/net')]
links=[('Q7_BASE','R50','2','Q7','1',279.4,297.18,30.48),
 ('Q8_BASE','R52','2','Q8','1',279.4,297.18,59.69),
 ('Q9_BASE','R54','2','Q9','1',279.4,297.18,90.17),
 ('Q10_BASE','R56','2','Q10','1',279.4,297.18,119.38),
 ('ESTOP_LED_BASE','R58','2','Q11','1',279.4,297.18,154.94),
 ('OPTO_DRIVER_GATE','R60','2','Q12','1',269.24,276.86,229.87)]
adds=[]
for name,r,rp,q,qp,x1,x2,y in links:
    # These are redundant visible links, never inferred new connections.
    assert any({(r,rp),(q,qp)}<=g for g in groups),(r,q)
    found=[]
    for i,(original,a) in enumerate(e):
        if a and a[0]=='label' and a[1]==name:
            at=child(a,'at');x,py=map(float,at[1:3])
            if py==y and x in [x1,x2]:found.append((i,x))
    assert len(found)==2,(name,found)
    for i,x in found:
        if x==x2:e[i]=(e[i][0],None)
    adds.append(wire((x1,y),(x2,y)))
patches.append(emit(f,raw,e,adds))
print('*** Begin Patch\n'+''.join(patches)+'*** End Patch')
