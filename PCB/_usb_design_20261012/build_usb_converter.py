"""Emit NEW standalone USB converter native files via apply_patch only.

No writes, no main-project edits. Nominal maker land, process/rating HOLD.
"""
import copy
import difflib
import json
import math
from pathlib import Path
import sys
import uuid

BASE=Path(__file__).resolve().parent
REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,dump,kid,kids,Q,standard,effects,f
DEST=REPO/'PCB/AMR_USB_Converter'
NAME='USB_5V_Daughtercard_DRAFT'
NS=uuid.UUID('95c84e0c-262b-4347-ae17-65e627a2240a')
def uid(s): return Q(str(uuid.uuid5(NS,s)))
def prop(n,v,x,y,hide=False,size=1):
    return ['property',Q(n),Q(v),['at',f(x),f(y),'0'],effects(size,hide)]
def pin(n,name,x,y,a,kind):
    return ['pin',kind,'line',['at',f(x),f(y),str(a)],['length','5.08'],
            ['name',Q(name),effects(1)],['number',Q(str(n)),effects(1)]]

rawpins=[]
left=[(1,'VIN1','power_in'),(18,'VIN2','power_in'),(17,'EN','input'),
      (2,'RBOOT','passive'),(3,'CBOOT','passive'),(6,'VCC','power_out'),
      (15,'SYNC_MODE','input'),(12,'RT','input')]
right=[(9,'VOUT1','power_out'),(10,'VOUT2','passive'),(5,'VLDOIN','power_in'),
       (8,'FB','input'),(13,'PG','open_collector'),(4,'SW','output'),
       (16,'NC','no_connect'),(14,'SPSP','input')]
for i,(n,name,kind) in enumerate(left): rawpins.append(pin(n,name,-22.86,15.24-i*5.08,0,kind))
for i,(n,name,kind) in enumerate(right): rawpins.append(pin(n,name,22.86,15.24-i*5.08,180,kind))
for i,n in enumerate((7,11,21,22,19,20)):
    rawpins.append(pin(n,'AGND' if n in (7,11,21,22) else 'PGND',-10.16+i*5.08,-35.56,90,'power_in'))
raw=['symbol',Q('USB_Candidates:TPSM63610RDFR_RAW'),['pin_names',['offset','1.016']],
     ['in_bom','yes'],['on_board','yes'],prop('Reference','U',0,33.02),
     prop('Value','TPSM63610RDFR_RAW',0,30.48),
     prop('Footprint','USB_Candidates:TI_RDF0022A_MakerLand_DRAFT',0,0,True),
     prop('Datasheet','https://www.ti.com/lit/ds/symlink/tpsm63610.pdf',0,0,True),
     ['symbol',Q('TPSM63610RDFR_RAW_0_1'),['rectangle',['start','-17.78','22.86'],['end','17.78','-30.48'],['stroke',['width','.254'],['type','default']],['fill',['type','background']]]],
     ['symbol',Q('TPSM63610RDFR_RAW_1_1'),*rawpins]]
oldlib=parse((REPO/'PCB/AMR_Orin_Converter/Orin_Candidates.kicad_sym').read_text())
headers=[]
for old,new in [('IN_1720796','POWER_IN_1720796'),('OUT_1720796','POWER_OUT_1720796')]:
    s=copy.deepcopy(next(v for v in kids(oldlib,'symbol') if v[1]==old))
    s[1]=Q('USB_Candidates:'+new)
    for sub in kids(s,'symbol'): sub[1]=Q(str(sub[1]).replace(old,new))
    headers.append(s)
libs=[raw,*headers,standard('Device','C'),standard('Device','C_Polarized'),
      standard('Device','R'),standard('power','PWR_FLAG')]
rootid=uid('root')
doc=['kicad_sch',['version','20250114'],['generator',Q('eeschema')],['generator_version',Q('9.0')],
     ['uuid',rootid],['paper',Q('A3')],['title_block',['title',Q('MOD3 USB 5V CONVERTER - SOURCE CANDIDATE')],
     ['date',Q('2026-10-12')],['rev',Q('DRAFT')],['comment','1',Q('UNROUTED / PRIMARY OV REQUIRED / NOT FOR FABRICATION')]],['lib_symbols',*libs]]
endpoints={}
def instance(libid,ref,value,x,y,fp='',mpn='',angle=0,physical=True):
    lib=next(v for v in libs if v[1]==libid)
    s=['symbol',['lib_id',Q(libid)],['at',f(x),f(y),str(angle)],['unit','1'],
       ['exclude_from_sim','no'],['in_bom','yes' if physical else 'no'],
       ['on_board','yes' if physical else 'no'],['dnp','no'],['uuid',uid(ref)]]
    if ref.startswith(('C','R')):
        fields=[prop('Reference',ref,x+7.62,y-2.54),prop('Value',value,x+10.16,y+2.54)]
    else: fields=[prop('Reference',ref,x,y-35.56 if ref=='U1' else y-17.78),
                  prop('Value',value,x,y-31.75 if ref=='U1' else y-13.97)]
    if ref=='R5': fields=[prop('Reference',ref,x-7.62,y-2.54),prop('Value',value,x-10.16,y+2.54)]
    if ref=='#FLG01': fields=[prop('Reference',ref,41.91,55.88),prop('Value',value,41.91,60.96)]
    s+=fields+[prop('Footprint',fp,x,y,True),prop('MPN',mpn,x,y,True),
               prop('Selection Status','SOURCE CANDIDATE; hot/physical/process qualification HOLD',x,y,True)]
    a=math.radians(angle)
    for sub in kids(lib,'symbol'):
        for p in kids(sub,'pin'):
            n=str(kid(p,'number')[1]);at=kid(p,'at');px,py=map(float,at[1:3])
            endpoints[(ref,n)]=(round(x+px*math.cos(a)-py*math.sin(a),5),
                                round(y-px*math.sin(a)-py*math.cos(a),5))
            s.append(['pin',Q(n),['uuid',uid(ref+'pin'+n)]])
    s.append(['instances',['project',Q(NAME),['path',Q('/'+str(rootid)),['reference',Q(ref)],['unit','1']]]])
    doc.append(s)

headerfp='USB_Candidates:PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012'
instance('USB_Candidates:POWER_IN_1720796','J1','INPUT F8 + / -',35.56,73.66,headerfp,'1720796')
instance('USB_Candidates:POWER_OUT_1720796','J2','OUTPUT TO PCB-A U9',386.08,73.66,headerfp,'1720796')
instance(str(raw[1]),'U1','TPSM63610RDFR',190.5,81.28,'USB_Candidates:TI_RDF0022A_MakerLand_DRAFT','TPSM63610RDFR')
capfp='Capacitor_SMD:C_1210_3225Metric'
instance('Device:C_Polarized','C1','100uF 50V',60.96,88.9,'Capacitor_THT:CP_Radial_D8.0mm_P3.50mm','UPW1H101MPD')
for ref,x in [('C2',88.9),('C3',116.84)]: instance('Device:C',ref,'10uF 50V',x,88.9,capfp,'GRM32ER71H106KA12L')
for ref,x in [('C4',243.84),('C5',271.78),('C6',299.72),('C7',327.66)]:
    instance('Device:C',ref,'47uF 10V',x,96.52,capfp,'GRM32ER71A476ME15L')
instance('Device:C','C8','100nF 50V',243.84,147.32,'Capacitor_SMD:C_0805_2012Metric')
instance('Device:C','C9','22pF C0G',317.5,149.86,'Capacitor_SMD:C_0805_2012Metric')
resfp='Resistor_SMD:R_0805_2012Metric'
for ref,value,x,y,mpn in [('R1','100k 0.1%',284.48,139.7,'TNPU0805100KBZEA00'),
    ('R2','249R 0.1%',284.48,154.94,'TNPU0805249RBZEA00'),
    ('R3','24.6k 0.1%',284.48,180.34,'TNPU080524K6BZEA00'),
    ('R4','15.8k 1MHz',139.7,110.49,''),('R5','100R BOOT',142.24,83.82,'')]:
    instance('Device:R',ref,value,x,y,resfp,mpn)
instance('power:PWR_FLAG','#FLG01','PWR_FLAG',48.26,66.04,physical=False)
instance('power:PWR_FLAG','#FLG02','PWR_FLAG',48.26,121.92,physical=False)
counter=0
def wire(*points):
    global counter
    for a,b in zip(points,points[1:]):
        assert a[0]==b[0] or a[1]==b[1],(a,b)
        assert a!=b
        doc.append(['wire',['pts',['xy',*map(f,a)],['xy',*map(f,b)]],['stroke',['width','0'],['type','default']],['uuid',uid('w'+str(counter))]])
        counter+=1
def ep(ref,n): return endpoints[(ref,str(n))]
def label(name,x,y): doc.append(['label',Q(name),['at',f(x),f(y),'0'],effects(1,False,['left','bottom']),['uuid',uid(name+str(x)+str(y))]])
def junction(x,y): doc.append(['junction',['at',f(x),f(y)],['diameter','0'],['color','0','0','0','0'],['uuid',uid('j'+str(x)+str(y))]])
def text(value,x,y,size=1): doc.append(['text',Q(value),['at',f(x),f(y),'0'],effects(size,False,['left','top']),['uuid',uid('t'+value)]])
wire(ep('J1',1),(48.26,71.12),(48.26,66.04),(167.64,66.04))
wire((160.02,66.04),(160.02,76.2));junction(160.02,66.04)
for n,y in [(18,71.12),(17,76.2)]: wire(ep('U1',n),(160.02,y))
junction(160.02,71.12)
wire(ep('J1',2),(48.26,76.2),(48.26,121.92),(375.92,121.92),(375.92,76.2),ep('J2',2))
wire(ep('U1',9),(375.92,66.04),(375.92,71.12),ep('J2',1))
wire((223.52,66.04),(223.52,76.2));junction(223.52,66.04)
for n,y in [(10,71.12),(5,76.2)]: wire(ep('U1',n),(223.52,y))
junction(223.52,71.12)
for ref in ('C1','C2','C3','C4','C5','C6','C7'):
    x=ep(ref,1)[0];wire((x,66.04),ep(ref,1));wire(ep(ref,2),(x,121.92));junction(x,66.04);junction(x,121.92)
for n in (7,11,21,22,19,20):
    x,y=ep('U1',n);wire((x,y),(x,121.92));junction(x,121.92)
wire(ep('U1',2),(160.02,81.28),(160.02,80.01),ep('R5',1))
wire(ep('R5',2),(160.02,87.63),(160.02,86.36),ep('U1',3))
wire(ep('U1',6),(154.94,91.44),(154.94,96.52),ep('U1',15))
wire(ep('U1',12),(139.7,101.6),ep('R4',1));wire(ep('R4',2),(139.7,121.92));junction(139.7,121.92)
wire(ep('U1',14),(220.98,101.6),(220.98,121.92));junction(220.98,121.92)
wire(ep('U1',8),(220.98,81.28));label('FB_LOCAL',220.98,81.28)
for n in (13,4,16): doc.append(['no_connect',['at',*map(f,ep('U1',n))],['uuid',uid('NC'+str(n))]])
wire((243.84,130.81),(317.5,130.81),(317.5,146.05))
wire((243.84,130.81),ep('C8',1));wire(ep('C8',2),(243.84,194.31),(284.48,194.31))
wire((284.48,130.81),ep('R1',1));junction(284.48,130.81)
wire(ep('R1',2),ep('R2',1));wire(ep('R2',2),(284.48,165.1),ep('R3',1))
wire(ep('C9',2),(317.5,165.1),(284.48,165.1));junction(284.48,165.1)
wire(ep('R3',2),(284.48,194.31));junction(284.48,194.31)
label('FB_LOCAL',284.48,165.1);label('USB_5V_LOCAL',243.84,130.81);label('COMMON_RETURN',243.84,194.31)
label('VIN_FUSED',48.26,66.04);label('USB_5V_LOCAL',353.06,66.04);label('COMMON_RETURN',48.26,121.92)
text('SUPPORTED MOD3 SUBCARD / NON-ISOLATED / PRIMARY OV REQUIRED',25.4,20.32,2)
text('F8 on PCB-A supplies J1. Output J2 feeds PCB-A U9 then RSH4/hub. Never bypass the protection path.',25.4,27.94)
text('8A module reserve is not 8A hub entitlement. U9 remains nominal6A with tolerance/hot qualification HOLD.',25.4,34.29)
text('RBOOT-CBOOT100R; SYNC=VCC (FPWM), SPSP=GND; EN=VIN. No external VCC load or remote sense.',25.4,41.91)
text('LOCAL INPUT CAPS',50.8,50.8)
text('LOCAL OUTPUT CAPS',243.84,50.8)
text('LOCAL FB / BIAS',243.84,124.46)
text('R1+R2 / R3 sets nominal5.07516V. C9 is across the entire upper chain; not remote compensation.',25.4,208.28)
text('Input2x10uF plus100uF damping. Output4x47uF must provide >=75uF EFFECTIVE at actual voltage/temp.',25.4,214.63)
text('Raw maker RDF0022A land assigned. Solder/paste/thermal-via process, hot current, ripple/EMC and fit HOLD.',25.4,220.98)
text('No battery undervoltage protection inferred from EN=VIN. Startup/dropout/fault overshoot remain HOLD.',25.4,227.33)
text('No routing or qualification. Do not fabricate, energize or connect the USB hub from this candidate.',25.4,233.68)

# Native wires must explicitly terminate at every branch and label attachment.
# Do not rely on KiCad repairing hand-authored long wires across junctions.
breaks=set(endpoints.values())
for obj in doc:
    if isinstance(obj,list) and obj[0]=='wire':
        breaks.update(tuple(map(float,p[1:3])) for p in kid(obj,'pts')[1:])
    elif isinstance(obj,list) and obj[0] in {'junction','label'}:
        breaks.add(tuple(map(float,kid(obj,'at')[1:3])))
normalized=[]
for obj in doc:
    if not isinstance(obj,list) or obj[0]!='wire': normalized.append(obj);continue
    a,b=[tuple(map(float,p[1:3])) for p in kid(obj,'pts')[1:]]
    points=sorted((p for p in breaks if (a[0]==b[0]==p[0] and min(a[1],b[1])<=p[1]<=max(a[1],b[1]))
                   or (a[1]==b[1]==p[1] and min(a[0],b[0])<=p[0]<=max(a[0],b[0]))),
                  key=lambda p:abs(p[0]-a[0])+abs(p[1]-a[1]))
    for j,(p,q) in enumerate(zip(points,points[1:])):
        out=copy.deepcopy(obj)
        kid(out,'pts')[1:]=[['xy',*map(f,p)],['xy',*map(f,q)]]
        kid(out,'uuid')[1]=uid(str(kid(obj,'uuid')[1])+'segment'+str(j))
        normalized.append(out)
doc=normalized

def rounded_polygon(points,r=.05):
    out=[]
    for i,p in enumerate(points):
        before=points[i-1];after=points[(i+1)%len(points)]
        inc=[p[j]-before[j] for j in range(2)];ex=[after[j]-p[j] for j in range(2)]
        inc=[v/math.hypot(*inc) for v in inc];ex=[v/math.hypot(*ex) for v in ex]
        a=[p[j]-inc[j]*r for j in range(2)];c=[a[j]+ex[j]*r for j in range(2)]
        start=math.atan2(a[1]-c[1],a[0]-c[0]);turn=1 if inc[0]*ex[1]-inc[1]*ex[0]>0 else -1
        for k in range(6):
            ang=start+turn*math.pi/2*k/5
            out.append((c[0]+r*math.cos(ang),c[1]+r*math.sin(ang)))
    return out
fp=['footprint',Q('TI_RDF0022A_MakerLand_DRAFT'),['version','20241229'],['generator',Q('pcbnew')],
    ['layer',Q('F.Cu')],['descr',Q('TI RDF0022A4226290/A09/2020 nominal top land; stencil/process/current HOLD')],
    ['attr','smd'],prop('Reference','U',0,-4.6),prop('Value','TPSM63610RDFR',0,4.6)]
for p in kids(fp,'property'): p.insert(4,['layer',Q('F.SilkS' if p[1]=='Reference' else 'F.Fab')])
def rect(a,b,layer,width=.1):
    fp.append(['fp_rect',['start',*map(f,a)],['end',*map(f,b)],['stroke',['width',f(width)],['type','default']],['fill','none'],['layer',Q(layer)]])
rect((-3.25,-3.75),(3.25,3.75),'F.Fab');rect((-3.7,-4.05),(3.7,4.05),'F.CrtYd',.05)
for y in (-3.9,3.9): fp.append(['fp_line',['start','-2.5',f(y)],['end','2.5',f(y)],['stroke',['width','.12'],['type','default']],['layer',Q('F.SilkS')]])
for i in range(7):
    y=-1.95+i*.65
    for n,x in [(i+2,-2.85),(17-i,2.85)]:
        fp.append(['pad',Q(str(n)),'smd','roundrect',['at',f(x),f(y)],['size','1.2','.25'],
                   ['layers',Q('F.Cu'),Q('F.Paste'),Q('F.Mask')],['roundrect_rratio','.2'],['solder_mask_margin','.05']])
shape=[(-.7,-.45),(.7,-.45),(.7,.45),(-.7,.45),(-.7,.2),(-.375,.2),(-.375,-.2),(-.7,-.2)]
for n,x,y in [(1,-2.75,-2.925),(9,-2.75,2.925),(18,2.75,-2.925),(10,2.75,2.925)]:
    points=shape if x<0 else [(-a,b) for a,b in reversed(shape)]
    poly=rounded_polygon(points)
    fp.append(['pad',Q(str(n)),'smd','custom',['at',f(x),f(y)],['size','.1','.1'],
        ['layers',Q('F.Cu'),Q('F.Paste'),Q('F.Mask')],['solder_mask_margin','.05'],
        ['options',['clearance','outline'],['anchor','rect']],
        ['primitives',['gr_poly',['pts',*(['xy',f(a),f(b)] for a,b in poly)],['width','0'],['fill','yes']]]])
for n,y in [(19,-2.25),(20,-.75),(21,.75),(22,2.25)]:
    fp.append(['pad',Q(str(n)),'smd','roundrect',['at','0',f(y)],['size','3.3','1'],
               ['layers',Q('F.Cu'),Q('F.Mask')],['roundrect_rratio','.05'],['solder_mask_margin','.05']])
    for x in (-1.15,0,1.15):
        points=rounded_polygon([(x-.475,y-.475),(x+.475,y-.475),(x+.475,y+.475),(x-.475,y+.475)])
        fp.append(['fp_poly',['pts',*(['xy',f(a),f(b)] for a,b in points)],
                   ['stroke',['width','0'],['type','default']],['fill','solid'],['layer',Q('F.Paste')]])
fp.append(['fp_circle',['center','-3.6','-3.6'],['end','-3.5','-3.6'],['stroke',['width','.1'],['type','default']],['fill','solid'],['layer',Q('F.SilkS')]])
symbolfile=['kicad_symbol_lib',['version','20231120'],['generator',Q('kicad_symbol_editor')],*copy.deepcopy(libs[:3])]
for s in kids(symbolfile,'symbol'): s[1]=Q(str(s[1]).split(':')[-1])
src=REPO/'PCB/AMR_Orin_Converter/Orin_Candidates.pretty/PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012.kicad_mod'
targets=[(DEST/(NAME+'.kicad_sch'),dump(doc)+'\n'),(DEST/(NAME+'.kicad_pro'),json.dumps({'meta':{'filename':NAME+'.kicad_pro','version':1}},indent=2)+'\n'),
         (DEST/'USB_Candidates.kicad_sym',dump(symbolfile)+'\n'),(DEST/'USB_Candidates.pretty/TI_RDF0022A_MakerLand_DRAFT.kicad_mod',dump(fp)+'\n'),
         (DEST/'USB_Candidates.pretty'/src.name,src.read_text()),
         (DEST/'sym-lib-table','(sym_lib_table (version 7) (lib (name "USB_Candidates") (type "KiCad") (uri "${KIPRJMOD}/USB_Candidates.kicad_sym") (options "") (descr "USB nominal source candidates")))\n'),
         (DEST/'fp-lib-table','(fp_lib_table (version 7) (lib (name "USB_Candidates") (type "KiCad") (uri "${KIPRJMOD}/USB_Candidates.pretty") (options "") (descr "Maker nominal land; process/rating HOLD")))\n')]
if __name__=='__main__':
    mode=sys.argv[1]
    assert mode in {'--chunk','--review-chunk'}
    if mode=='--chunk':
        assert all(not p.exists() for p,c in targets),'Refuse overwrite/concurrent native work'
        packet='*** Begin Patch\n'+''.join('*** Add File: '+p.as_posix()+'\n'+'\n'.join('+'+s for s in c.splitlines())+'\n' for p,c in targets)+'*** End Patch\n'
    else:
        packet='*** Begin Patch\n'
        for p,c in targets:
            diff=list(difflib.unified_diff(p.read_text().splitlines(),c.splitlines(),n=2,lineterm=''))[2:]
            if diff: packet+='*** Update File: '+p.as_posix()+'\n'+'\n'.join('@@' if s.startswith('@@') else s for s in diff)+'\n'
        packet+='*** End Patch\n'
    i=int(sys.argv[2]);size=16000
    sys.stdout.reconfigure(encoding='utf-8')
    if i==-1: print((len(packet)+size-1)//size)
    else:
        assert i>=0 and i*size<len(packet)
        sys.stdout.write(packet[i*size:(i+1)*size])
