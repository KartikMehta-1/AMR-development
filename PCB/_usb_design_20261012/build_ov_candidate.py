"""Emit a NEW primary-OV schematic, with non-BOM existing-circuit context.

No native writes or PCB-A edits. Eleven added monitor parts, not another PCB.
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
from build_orin_candidate import parse,dump,kid,kids,Q,effects,standard,f
DEST=BASE/'OV_Candidate'
NAME='PCB_A_USB_OV_Candidate'
NS=uuid.UUID('5dc9d2d4-5d23-447a-818a-d5be404d51fa')
def uid(v): return Q(str(uuid.uuid5(NS,v)))
def prop(n,v,x,y,hide=False): return ['property',Q(n),Q(v),['at',f(x),f(y),'0'],effects(1,hide)]
def pin(n,name,x,y,angle,kind):
    return ['pin',kind,'line',['at',f(x),f(y),str(angle)],['length','5.08'],
            ['name',Q(name),effects(1)],['number',Q(str(n)),effects(1)]]
def custom(name,pins,box):
    return ['symbol',Q('OV_Candidate:'+name),['pin_names',['offset','1.016']],['in_bom','yes'],['on_board','yes'],
        prop('Reference','U',0,20.32),prop('Value',name,0,17.78),
        ['symbol',Q(name+'_0_1'),['rectangle',['start',f(box[0]),f(box[1])],['end',f(box[2]),f(box[3])],['stroke',['width','.254'],['type','default']],['fill',['type','background']]]],
        ['symbol',Q(name+'_1_1'),*pins]]
ref=custom('REF5025EIDR',[pin(2,'VIN',-15.24,7.62,0,'power_in'),pin(6,'VOUT_2V5',15.24,7.62,180,'power_out'),
    pin(1,'EN',-15.24,0,0,'input'),pin(3,'TEMP',-15.24,-7.62,0,'output'),pin(5,'NR',15.24,0,180,'input'),
    pin(7,'NC',15.24,-7.62,180,'no_connect'),pin(8,'DNC',15.24,-15.24,180,'no_connect'),pin(4,'GND',0,-22.86,90,'power_in')],(-10.16,12.7,10.16,-17.78))
cmp=custom('TLV1821DBVR',[pin(3,'IN+',-10.16,2.54,0,'input'),pin(4,'IN-',-10.16,-2.54,0,'input'),
    pin(1,'OUT_OD',10.16,0,180,'open_collector'),pin(5,'V+',0,15.24,270,'power_in'),pin(2,'V-',0,-15.24,90,'power_in')],(-5.08,10.16,5.08,-10.16))
ext=custom('EXTERNAL_STM_GPIO',[pin(1,'GPIO_3V3',5.08,0,180,'output')],(-17.78,5.08,0,-5.08))
env=custom('U9_EN_CONTEXT',[pin(1,'EN_UVLO',-5.08,0,0,'input')],(0,5.08,17.78,-5.08))
main=parse((REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/06_regulators_logic.kicad_sch').read_text())
q=copy.deepcopy(next(v for v in kids(kid(main,'lib_symbols'),'symbol') if v[1]=='Transistor_FET:2N7002'))
q[1]=Q('OV_Candidate:BSS138BK_CONTEXT')
for sub in kids(q,'symbol'): sub[1]=Q(str(sub[1]).replace('2N7002','BSS138BK_CONTEXT'))
libs=[ref,cmp,ext,env,q,standard('Device','R'),standard('Device','C'),standard('power','PWR_FLAG')]
root=uid('root')
doc=['kicad_sch',['version','20250114'],['generator',Q('eeschema')],['generator_version',Q('9.0')],['uuid',root],['paper',Q('A3')],
    ['title_block',['title',Q('PCB-A USB PRIMARY OV MONITOR - CANDIDATE ONLY')],['date',Q('2026-10-12')],['rev',Q('DRAFT')],
    ['comment','1',Q('11 ADDITIONS / EXISTING-CIRCUIT CONTEXT NOT BOM / MAIN R45 UNCHANGED')]],['lib_symbols',*libs]]
eps={}
def instance(libid,reference,value,x,y,fp='',mpn='',angle=0,physical=True):
    lib=next(s for s in libs if s[1]==libid)
    obj=['symbol',['lib_id',Q(libid)],['at',f(x),f(y),str(angle)],['unit','1'],['exclude_from_sim','no'],
        ['in_bom','yes' if physical else 'no'],['on_board','yes' if physical else 'no'],['dnp','no'],['uuid',uid(reference)]]
    if reference.startswith(('R','C')) and angle==0:
        fields=[prop('Reference',reference,x+7.62,y-2.54),prop('Value',value,x+10.16,y+2.54)]
    elif reference.startswith('R'):
        fields=[prop('Reference',reference,x,y-5.08),prop('Value',value,x,y+5.08)]
        # KiCad keeps field angle relative to the horizontal resistor instance.
        for field in fields: kid(field,'at')[3]='90'
    else:
        fields=[prop('Reference',reference,x,y-22.86),prop('Value',value,x,y-19.05)]
    if reference=='X1': fields=[prop('Reference',reference,x-5.08,y-10.16),prop('Value',value,x-5.08,y-6.35)]
    if reference=='U9': fields=[prop('Reference',reference,x+10.16,y-11.43),prop('Value',value,x+10.16,y-7.62)]
    if reference=='U2': fields=[prop('Reference',reference,x,45.72),prop('Value',value,x,49.53)]
    if reference=='R6': kid(next(p for p in fields if p[1]=='Value'),'at')[2]='66.04'
    obj+=fields+[prop('Footprint',fp,x,y,True),prop('MPN',mpn,x,y,True),
        prop('Selection Status','CANDIDATE ADDITION' if physical else 'NON-BOM EXISTING CIRCUIT CONTEXT ONLY',x,y,True)]
    a=math.radians(angle)
    for sub in kids(lib,'symbol'):
        for p in kids(sub,'pin'):
            n=str(kid(p,'number')[1]);v=kid(p,'at');px,py=map(float,v[1:3])
            eps[(reference,n)]=(round(x+px*math.cos(a)-py*math.sin(a),5),round(y-px*math.sin(a)-py*math.cos(a),5))
            obj.append(['pin',Q(n),['uuid',uid(reference+'pin'+n)]])
    obj.append(['instances',['project',Q(NAME),['path',Q('/'+str(root)),['reference',Q(reference)],['unit','1']]]])
    doc.append(obj)
instance(str(ref[1]),'U1','REF5025EIDR',76.2,86.36,'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm','REF5025EIDR')
instance(str(cmp[1]),'U2','TLV1821DBVR',238.76,81.28,'Package_TO_SOT_SMD:SOT-23-5','TLV1821DBVR')
rFP='Resistor_SMD:R_0805_2012Metric';cFP='Capacitor_SMD:C_0805_2012Metric'
for r,val,x,y,a,mpn in [('R1','10k 0.1%',353.06,96.52,0,'TNPU080510K0BZEA00'),
    ('R2','1k 0.1%',353.06,111.76,0,'TNPU08051K00BZEA00'),('R3','10k 0.1%',353.06,137.16,0,'TNPU080510K0BZEA00'),
    ('R4','4.99k 0.1%',152.4,78.74,90,''),('R5','1M 0.1%',182.88,101.6,0,''),('R6','2.21M 0.1%',284.48,58.42,90,'')]:
    instance('Device:R',r,val,x,y,rFP,mpn,a)
for r,val,x,y in [('C1','100nF 50V',40.64,88.9),('C2','1uF 25V',111.76,91.44),('C3','100nF 50V',325.12,101.6)]:
    instance('Device:C',r,val,x,y,cFP)
instance(str(q[1]),'Q6','BSS138BK,215 CONTEXT',160.02,190.5,mpn='BSS138BK,215',physical=False)
for r,val,x,y,a in [('R43','27.4k 0.1%',203.2,170.18,0),('R44','10k 0.1%',203.2,200.66,0),
                   ('R47','330R 1%',88.9,190.5,90),('R48','10k 1%',132.08,208.28,0)]:
    instance('Device:R',r,val,x,y,angle=a,physical=False)
instance(str(ext[1]),'X1','STM GPIO, CONTEXT',45.72,190.5,physical=False)
instance(str(env[1]),'U9','EXISTING U9.1',254,181.61,physical=False)
for r,x,y in [('#FLG01',35.56,78.74),('#FLG02',35.56,116.84),('#FLG03',353.06,76.2)]:
    instance('power:PWR_FLAG',r,'PWR_FLAG',x,y,physical=False)
count=0
def wire(*pts):
    global count
    for a,b in zip(pts,pts[1:]):
        assert a!=b and (a[0]==b[0] or a[1]==b[1]),(a,b)
        doc.append(['wire',['pts',['xy',*map(f,a)],['xy',*map(f,b)]],['stroke',['width','0'],['type','default']],['uuid',uid('w'+str(count))]])
        count+=1
def ep(r,n): return eps[(r,str(n))]
def label(name,x,y): doc.append(['label',Q(name),['at',f(x),f(y),'0'],effects(1,False,['left','bottom']),['uuid',uid(name+str(x)+str(y))]])
def junction(x,y): doc.append(['junction',['at',f(x),f(y)],['diameter','0'],['color','0','0','0','0'],['uuid',uid('j'+str(x)+str(y))]])
def text(t,x,y,size=1): doc.append(['text',Q(t),['at',f(x),f(y),'0'],effects(size,False,['left','top']),['uuid',uid(t)]])
wire((35.56,78.74),ep('U1',2));wire((40.64,78.74),ep('C1',1));junction(40.64,78.74)
wire(ep('C1',2),(40.64,116.84),(182.88,116.84));wire((35.56,116.84),(40.64,116.84));junction(40.64,116.84)
wire(ep('U1',4),(76.2,116.84));junction(76.2,116.84)
wire(ep('U1',6),(111.76,78.74),ep('R4',1));wire((111.76,78.74),ep('C2',1));junction(111.76,78.74)
wire(ep('C2',2),(111.76,116.84));junction(111.76,116.84)
wire(ep('R4',2),ep('U2',3));wire((182.88,78.74),ep('R5',1));junction(182.88,78.74)
wire(ep('R5',2),(182.88,116.84))
wire((182.88,78.74),(182.88,58.42),ep('R6',1));wire(ep('R6',2),(309.88,58.42),(309.88,81.28));junction(309.88,81.28)
wire(ep('U2',1),(309.88,81.28));label('USB_EN_UVLO',309.88,81.28)
wire(ep('U2',4),(215.9,83.82));label('USB_OV_SENSE',215.9,83.82)
wire(ep('U2',5),(238.76,63.5),(325.12,63.5),ep('C3',1));label('USB_AUX_FUSED_POS',238.76,63.5)
wire(ep('U2',2),(238.76,116.84),(325.12,116.84),ep('C3',2));label('PACK_NEG',238.76,116.84)
for n in (1,3,5,7,8): doc.append(['no_connect',['at',*map(f,ep('U1',n))],['uuid',uid('REF_NC'+str(n))]])
wire((353.06,76.2),ep('R1',1));wire(ep('R1',2),ep('R2',1));wire(ep('R2',2),(353.06,121.92),ep('R3',1));wire(ep('R3',2),(353.06,151.13))
label('USB_5V',353.06,76.2);label('USB_OV_SENSE',353.06,121.92);label('PACK_NEG',353.06,151.13)
label('USB_AUX_FUSED_POS',35.56,78.74);label('PACK_NEG',35.56,116.84)
wire(ep('X1',1),ep('R47',1));wire(ep('R47',2),ep('Q6',1));wire((132.08,190.5),ep('R48',1));junction(132.08,190.5)
wire(ep('R48',2),(132.08,219.71),(203.2,219.71));wire(ep('Q6',2),(ep('Q6',2)[0],219.71));junction(ep('Q6',2)[0],219.71)
wire(ep('Q6',3),(ep('Q6',3)[0],181.61),(203.2,181.61),ep('U9',1));junction(203.2,181.61)
wire((203.2,160.02),ep('R43',1));wire(ep('R43',2),(203.2,181.61),ep('R44',1));wire(ep('R44',2),(203.2,219.71))
label('USB_5V',203.2,160.02);label('USB_EN_UVLO',203.2,181.61);label('PACK_NEG',132.08,219.71)
text('PRIMARY USB OV CANDIDATE / 11 NEW PCB-A PARTS / NO NATIVE INTEGRATION',25.4,20.32,2)
text('Both ICs powered from fused PACK input, NOT converter output. Common PACK_NEG; no galvanic isolation.',25.4,27.94)
text('REF E-grade pin1 EN open defaults enabled; pin8 DNC open. TLV1821 uses standard V+5 / V-2 pinout.',25.4,34.29)
text('Overvoltage: IN- exceeds IN+, OUT_OD sinks EN. Either Q6 or comparator can request OFF without STM decision.',25.4,40.64)
text('REFERENCE / HYSTERESIS',35.56,50.8)
text('RAW USB SENSE',335.28,58.42)
text('EXISTING PCB-A CONTEXT BELOW: excluded from BOM/board. Candidate R47/R48/Q6 changes NOT in main project.',25.4,147.32)
text('U9 symbol shows EN pin1 ONLY; its load/OVLO/current/fault circuit remains in the unchanged PCB-A source.',25.4,153.67)
text('Candidate mapping: U1/U2 -> U14/U15; R1-R6 -> R72-R77; C1-C3 -> C37-C39. No extra connector required.',25.4,231.14)
text('Main R45 remains33.2k. Proposed36.5k backup requires complete monitor integration/review, not just a resistor change.',25.4,237.49)
text('BSS138BK hot VGS0 leakage screen included; nonzero-gate/HiZ/brownout and hot2.5V sink capability remain HOLD.',25.4,243.84)
text('Comparator HiZ leakage is TYP, not max. Tight static margins do not guarantee fault delay/peaks or a5.25V clamp.',25.4,250.19)
text('No fabrication/energizing/hardware approval. Normally-ON reset behavior remains a qualified integration requirement.',25.4,256.54)

# Explicit native split points at every branch/label, as required by saved netlist.
breaks=set(eps.values())
for obj in doc:
    if isinstance(obj,list) and obj[0]=='wire': breaks.update(tuple(map(float,p[1:3])) for p in kid(obj,'pts')[1:])
    elif isinstance(obj,list) and obj[0] in {'junction','label'}: breaks.add(tuple(map(float,kid(obj,'at')[1:3])))
normalized=[]
for obj in doc:
    if not isinstance(obj,list) or obj[0]!='wire': normalized.append(obj);continue
    a,b=[tuple(map(float,p[1:3])) for p in kid(obj,'pts')[1:]]
    points=sorted((p for p in breaks if (a[0]==b[0]==p[0] and min(a[1],b[1])<=p[1]<=max(a[1],b[1])) or
        (a[1]==b[1]==p[1] and min(a[0],b[0])<=p[0]<=max(a[0],b[0]))),key=lambda p:abs(p[0]-a[0])+abs(p[1]-a[1]))
    for i,(p,q0) in enumerate(zip(points,points[1:])):
        out=copy.deepcopy(obj);kid(out,'pts')[1:]=[['xy',*map(f,p)],['xy',*map(f,q0)]]
        kid(out,'uuid')[1]=uid(str(kid(obj,'uuid')[1])+'s'+str(i));normalized.append(out)
doc=normalized
symbols=['kicad_symbol_lib',['version','20231120'],['generator',Q('kicad_symbol_editor')],*copy.deepcopy(libs[:5])]
for s in kids(symbols,'symbol'): s[1]=Q(str(s[1]).split(':')[-1])
targets=[(DEST/(NAME+'.kicad_sch'),dump(doc)+'\n'),(DEST/(NAME+'.kicad_pro'),json.dumps({'meta':{'filename':NAME+'.kicad_pro','version':1}},indent=2)+'\n'),
    (DEST/'OV_Candidate.kicad_sym',dump(symbols)+'\n'),(DEST/'sym-lib-table','(sym_lib_table (version 7) (lib (name "OV_Candidate") (type "KiCad") (uri "${KIPRJMOD}/OV_Candidate.kicad_sym") (options "") (descr "Primary OV draft and explicit non-BOM context")))\n')]
assert sys.argv[1] in {'--chunk','--review-chunk'}
packet='*** Begin Patch\n'
for p,c in targets:
    if sys.argv[1]=='--chunk':
        assert not p.exists(),'Refuse overwrite'
        packet+='*** Add File: '+p.as_posix()+'\n'+'\n'.join('+'+s for s in c.splitlines())+'\n'
    else:
        diff=list(difflib.unified_diff(p.read_text().splitlines(),c.splitlines(),n=2,lineterm=''))[2:]
        if diff: packet+='*** Update File: '+p.as_posix()+'\n'+'\n'.join('@@' if s.startswith('@@') else s for s in diff)+'\n'
packet+='*** End Patch\n'
i=int(sys.argv[2]);size=16000
sys.stdout.reconfigure(encoding='utf-8')
if i==-1: print((len(packet)+size-1)//size)
else:
    assert i>=0 and i*size<len(packet)
    sys.stdout.write(packet[i*size:(i+1)*size])
