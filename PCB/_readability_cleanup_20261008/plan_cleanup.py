"""Generate the requested presentation-only KiCad patch from the verified backup."""
import collections
import copy
import math
import textwrap
import xml.etree.ElementTree as ET
from layout_tools import *

def reflow(content, width=78):
    paras = re.split(r'\n\s*\n', str(content))
    return '\n\n'.join('\n'.join(textwrap.wrap(' '.join(p.splitlines()), width,
        break_long_words=False, break_on_hyphens=False)) for p in paras)

def notes_column(entries):
    y = 20.32
    bottom_x = 25.4
    for _, a in entries:
        if not a or a[0] != 'text': continue
        content = reflow(a[1])
        a[1] = Quoted(content)
        h = len(content.splitlines()) * 2.12 + 7.62
        if y+h <= 247.65:
            set_at(a, 300.99, y, 0)
            y += h
        else:
            set_at(a, bottom_x, 213.36, 0)
            bottom_x += 116.84
        font(a, 1.27)
        justify(a,'left','top')

def basic(filename):
    raw, entries = load(filename, True)
    for _, a in entries:
        if a[0] == 'paper' and a[1] == 'A4': a[1] = Quoted('A3')
    normalize_labels(entries)
    return raw, entries

patches=[]
for f in ['01_pack_entry.kicad_sch','02_branch_fuses.kicad_sch',
          '03_drive_safety.kicad_sch','04_arm_safety.kicad_sch',
          '05_current_monitoring.kicad_sch','06_regulators_logic.kicad_sch']:
    raw,e=basic(f)
    additions=[]
    if f != '02_branch_fuses.kicad_sch':
        # The compact local indicator already has an unambiguous direct wire.
        # Keep its small heading beside the circuit; relocate detailed notes.
        local=[]
        for pair in e:
            a=pair[1]
            if a[0]=='text' and str(a[1]).startswith('PCB-A LOCAL '):
                local.append(pair); e.remove(pair)
        notes_column(e)
        for _,a in local:
            font(a,1.0)
            set_at(a,205.74,101.6,0);justify(a,'left','top')
        e.extend(local)
    if f=='05_current_monitoring.kicad_sch':
        for _,a in e:
            if a[0]!='symbol':continue
            ref=str(prop(a,'Reference')[2])
            if ref in ['C24','C25']:
                x,y=map(float,child(a,'at')[1:3])
                horizontal_field(a,'Reference',x+7.62,y-2.54,1.27)
                horizontal_field(a,'Value',x+7.62,y,1.0)
            elif ref=='U2':
                effects=child(prop(a,'Value'),'effects')
                effects.append(['hide','yes'])
                horizontal_field(a,'Reference',102.4733,133.35,1.27)
                additions.append(text('INA226 ARM 0x41 provisional',102.4733,135.89,1.0))
            elif ref=='TP2':
                set_at(a,130.81,158.75,90)
                horizontal_field(a,'Reference',133.35,160.02,1.27)
                horizontal_field(a,'Value',133.35,162.56,1.0)
        for _,a in e:
            if a[0]=='wire':
                for p in children(child(a,'pts'),'xy'):
                    if p[1:]==['118.11','157.48']:p[1:]=['130.81','158.75']
    if f=='06_regulators_logic.kicad_sch':
        for _,a in e:
            if a[0]=='symbol' and prop(a,'Reference')[2]=='D10':
                horizontal_field(a,'Reference',116.84,42.418,1.27,'right')
                horizontal_field(a,'Value',116.84,50.8,1.0,'right')
    patches.append(emit(f,raw,e,additions))

# Root: equivalently connect the original wire groups using clear labelled stubs.
raw,e=basic('AMR_Power_Safety_A.kicad_sch')
parent={}
def point(p):return tuple(round(float(v),5) for v in p)
def find(p):
    parent.setdefault(p,p)
    if parent[p]!=p:parent[p]=find(parent[p])
    return parent[p]
def union(a,b):parent[find(a)]=find(b)
segments=[]; pin_groups=[]; existing_labels=[]
for _,a in e:
    if a[0]=='wire':
        p,q=[point(x[1:3]) for x in children(child(a,'pts'),'xy')]
        union(p,q);segments.append((p,q))
    elif a[0]=='sheet':
        for p in children(a,'pin'):
            pt=point(child(p,'at')[1:3]); find(pt);pin_groups.append((a,p,pt))
    elif a[0]=='junction':find(point(child(a,'at')[1:3]))
    elif a[0]=='label':
        pt=point(child(a,'at')[1:3]);find(pt);existing_labels.append((str(a[1]),pt))
for p,q in segments:
    for v in list(parent):
        if p[0]==q[0]==v[0] and min(p[1],q[1])<=v[1]<=max(p[1],q[1]):union(p,v)
        if p[1]==q[1]==v[1] and min(p[0],q[0])<=v[0]<=max(p[0],q[0]):union(p,v)
aliases={}
for name,p in existing_labels:
    if name in aliases:union(p,aliases[name])
    else:aliases[name]=p
group_names={};members=collections.defaultdict(list)
for s,p,old in pin_groups:members[find(old)].append(str(p[1]))
for name,p in existing_labels:group_names.setdefault(find(p),name)
used=set(group_names.values())
for group,names in members.items():
    if group not in group_names:
        name=collections.Counter(names).most_common(1)[0][0]
        if name in used:name='ROOT_'+name+'_'+str(len(used))
        group_names[group]=name;used.add(name)
port_net={id(p):group_names[find(pt)] for s,p,pt in pin_groups}
positions={'Pack Entry':(50.8,30.48),'Branch Fuses':(190.5,30.48),
 'Drive Safety':(190.5,88.9),'Arm Safety':(190.5,137.16),
 'Regulators Logic':(50.8,101.6),'Current Monitoring':(320.04,30.48),
 'Connectors':(320.04,134.62)}
adds=[]
for i,(original,a) in enumerate(e):
    if a[0] in ['wire','junction','label']:e[i]=(original,None)
    elif a[0]=='text':
        a[1]=Quoted(reflow(a[1],88));set_at(a,25.4,230.0,0);font(a,1.27);justify(a,'left','top')
    elif a[0]=='sheet':
        x,y=positions[str(prop(a,'Sheetname')[2])]
        left=[];right=[]
        for p in children(a,'pin'):
            angle=float(child(p,'at')[3])
            (right if angle==0 else left).append(p)
        h=max(len(left),len(right))*3.81+5.08;w=63.5
        set_at(a,x,y);child(a,'size')[1:]=[fmt(w),fmt(h)]
        set_at(prop(a,'Sheetname'),x,y-5.08,0)
        set_at(prop(a,'Sheetfile'),x,y+h+5.08,0)
        for side,ps in [('left',left),('right',right)]:
            for k,p in enumerate(ps):
                px=x if side=='left' else x+w;py=y+3.81*(k+1)
                set_at(p,px,py,180 if side=='left' else 0)
                end=(px-5.08 if side=='left' else px+5.08,py)
                adds.append(wire((px,py),end))
                l=label(port_net[id(p)],end,size=1.0)
                justify(l,'right' if side=='left' else 'left','bottom')
                adds.append(l)
adds.append(text('ROOT CONNECTION LEGEND\nIdentical local net names connect these sheet ports.\nShort stubs replace the previous crossing wire bundle.\nHierarchical ports and electrical membership are unchanged.\nThis is a schematic draft, not a fabrication/safety release.',190.5,230,1.27))
patches.append(emit('AMR_Power_Safety_A.kicad_sch',raw,e,adds))

# Sheet 07: keep connector/hierarchical interfaces, redraw the added local circuits.
raw,e=load('07_connectors.kicad_sch',True)
for _,a in e:
    if a[0]=='paper':a[1]=Quoted('A2')
normalize_labels(e)
newrefs={'Q7','Q8','Q9','Q10','Q11','Q12','Q13','U10','U11','U12','C33','C34','C35'} | {'R'+str(n) for n in list(range(50,61))+list(range(63,75))}
syms={str(prop(a,'Reference')[2]):a for _,a in e if a[0]=='symbol'}
for i,(original,a) in enumerate(e):
    u=child(a,'uuid')
    if a[0] in ['wire','label'] and u and str(u[1]).startswith('e1ec'):
        if a[0]=='wire':
            pts=[tuple(map(float,p[1:3])) for p in children(child(a,'pts'),'xy')]
            keep=all(x<235 and y<160 for x,y in pts) or int(str(u[1])[-3:]) in [317,320]
        else:
            x,y=map(float,child(a,'at')[1:3]);keep=(x<235 and y<160) or int(str(u[1])[-3:]) in [318,321]
        if not keep:e[i]=(original,None)
for ref in newrefs:
    a=syms[ref]
    if ref in ['Q7','Q8','Q9','Q10','Q11']:
        pass
    elif ref in ['R51','R53','R55','R57','R59']:
        number=int(ref[1:]);q=syms['Q'+str(7+(number-51)//2)]
        qx,qy=map(float,child(q,'at')[1:3]);set_at(a,289.56,qy+15.24,0)
    elif ref=='Q13':set_at(a,388.62,165.1,0)
    elif ref=='R71':set_at(a,350.52,165.1,90)
    elif ref=='R72':set_at(a,345.44,139.7,90)
    elif ref=='R74':set_at(a,373.38,180.34,0)
    else:
        # Make room for direct local detector and opto wiring below the connectors.
        at=child(a,'at');move(a,0,60.96)
    x,y=map(float,child(a,'at')[1:3])
    if ref.startswith('R') and float(child(a,'at')[3])%180==90:
        horizontal_field(a,'Reference',x,y-7.62,1.27,'center')
        horizontal_field(a,'Value',x,y-4.445,1.0,'center')
    elif ref.startswith(('R','C')):
        horizontal_field(a,'Reference',x+5.08,y-2.54,1.27)
        horizontal_field(a,'Value',x+5.08,y+1.27,1.0)
    elif ref.startswith('U'):
        horizontal_field(a,'Reference',x+7.62,y-17.78,1.27)
        horizontal_field(a,'Value',x+7.62,y-14.605,1.0)
    else:
        horizontal_field(a,'Reference',x+10.16,y-7.62,1.27)
        horizontal_field(a,'Value',x+10.16,y-4.445,1.0)

lib=libraries(e)
pinpos={ref:pins(syms[ref],lib) for ref in newrefs}
nettree=ET.parse(Path(__file__).parent/'before.xml')
net_for={}
for net in nettree.findall('./nets/net'):
    name=net.get('name').rsplit('/',1)[-1]
    for n in net.findall('node'):net_for[(n.get('ref'),n.get('pin'))]=name
adds=[];handled=set()
def p(ref,pin):return pinpos[ref][str(pin)][0]
def path(*ps):
    for a,b in zip(ps,ps[1:]):
        if a!=b:adds.append(wire(a,b))
def junction(pt):adds.append(['junction',['at',*map(fmt,pt)],['diameter','0'],['color','0','0','0','0'],['uuid',Quoted(uid())]])
def local(ref,pin,other,otherpin,via=()):
    path(p(ref,pin),*via,p(other,otherpin));handled.update([(ref,str(pin)),(other,str(otherpin))])
def stub(ref,pin,length=5.08):
    pt,angle=pinpos[ref][str(pin)]
    dx=-math.cos(math.radians(angle))*length;dy=math.sin(math.radians(angle))*length
    end=(round(pt[0]+dx,5),round(pt[1]+dy,5));path(pt,end)
    l=label(net_for[(ref,str(pin))],end,size=1.0)
    justify(l,'right' if dx<0 else 'left','bottom');adds.append(l)
    handled.add((ref,str(pin)))

for q,rin,rpd in [('Q7','R50','R51'),('Q8','R52','R53'),('Q9','R54','R55'),('Q10','R56','R57'),('Q11','R58','R59')]:
    base=p(q,1);rp=p(rin,2);tap=(289.56,base[1])
    local(rin,2,q,1)
    local(rpd,1,q,1,via=(tap,));junction(tap)
    for ref,pin in [(rin,1),(rpd,2),(q,2),(q,3)]:stub(ref,pin)
local('R71',2,'Q13',1)
tap=(373.38,p('Q13',1)[1]);local('R74',1,'Q13',1,via=(tap,));junction(tap)
for ref,pin in [('R71',1),('R72',1),('R72',2),('R74',2),('Q13',2),('Q13',3)]:stub(ref,pin)

# Auxiliary divider, input filter and local decoupling.
local('R63',2,'R64',1)
pt=p('R63',2);stub('R63',2,7.62) # labelled contact-loop junction retained
local('R64',2,'C33',1,via=((85.09,p('R64',2)[1]),))
stub('R64',2,7.62)
local('R65',2,'R66',1);stub('R65',2,5.08)
local('R66',2,'R67',1);stub('R66',2,5.08)
# Shared comparator outputs and supervisor output visibly join one healthy node.
out1=p('U10',1);out2=p('U10',7);joinx=182.88
path(out1,(joinx,out1[1]),(joinx,out2[1]),out2)
handled.update([('U10','1'),('U10','7')]);junction((joinx,out2[1]))
adds.append(label('AUX_HEALTHY_NODE',(joinx,out2[1]),size=1.0))
local('R60',2,'Q12',1)
tap=(275.59,p('Q12',1)[1]);local('R73',1,'Q12',1,via=(tap,));junction(tap)
for ref in sorted(newrefs):
    for pin in pinpos[ref]:
        if (ref,pin) not in handled:stub(ref,pin)

# Notes occupy dedicated margins rather than pin rows or circuit fields.
note_y=20.32
for original,a in e:
    if not a or a[0]!='text':continue
    c=str(a[1]);head=c.splitlines()[0]
    if head.startswith('LED COMMON ANODE'):
        set_at(a,142.24,64.77,0);font(a,1.0);justify(a,'left','top')
    elif head.startswith('P17 AUX_SENSE') or head.startswith('PROVISIONAL LOW-CURRENT'):
        set_at(a,139.7,57.15 if head.startswith('P17') else 60.96,0);font(a,1.0);justify(a,'left','top')
    elif head in ['RESERVED','STM_ALIVE','ORIN_POWER_REQ','ORIN_SHUTDOWN_COMPLETE','USB_HUB_PGOOD - OPTIONAL / DEFERRED']:
        # Reserved pin notes stay beside their original connector row.
        font(a,0.9)
    else:
        content=reflow(c,75);a[1]=Quoted(content)
        set_at(a,449.58,note_y,0);font(a,1.27);justify(a,'left','top')
        note_y+=len(content.splitlines())*2.12+10.16
adds.append(text('PANEL LED SINKS - PCB-A\nLEDs and individual series resistors remain on PCB-C.',261.62,203.2,1.27))
adds.append(text('AUXILIARY EMERGENCY-STATUS DETECTOR - PCB-A\nProvisional circuitry; qualification warnings remain at right.',25.4,241.3,1.27))
patches.append(emit('07_connectors.kicad_sch',raw,e,adds))

print('*** Begin Patch\n'+''.join(patches)+'*** End Patch')
