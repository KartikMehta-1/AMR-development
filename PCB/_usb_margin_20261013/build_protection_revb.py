"""Emit isolated native RevB candidate via apply_patch; no native writes."""
import copy
import json
import math
from pathlib import Path
import sys
import uuid
BASE=Path(__file__).resolve().parent;REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,dump,kid,kids,Q,effects,standard,f
DEST=BASE/'OV_Revision_B';NAME='PCB_A_USB_Protection_RevB_DRAFT'
NS=uuid.UUID('1f720921-9042-4bd2-a2f6-338391aa31cb')
def uid(v):return Q(str(uuid.uuid5(NS,v)))
def prop(n,v,x,y,hide=False):return ['property',Q(n),Q(v),['at',f(x),f(y),'0'],effects(1,hide)]
def pin(n,name,x,y,a,kind):return ['pin',kind,'line',['at',f(x),f(y),str(a)],['length','5.08'],['name',Q(name),effects(1)],['number',Q(str(n)),effects(1)]]
def custom(name,pins,box):
 return ['symbol',Q('USB_Protection:'+name),['pin_names',['offset','1.016']],['in_bom','yes'],['on_board','yes'],prop('Reference','U',0,45.72),prop('Value',name,0,41.91),
 ['symbol',Q(name+'_0_1'),['rectangle',['start',f(box[0]),f(box[1])],['end',f(box[2]),f(box[3])],['stroke',['width','.254'],['type','default']],['fill',['type','background']]]],['symbol',Q(name+'_1_1'),*pins]]
old=parse((REPO/'PCB/_usb_design_20261012/OV_Candidate/PCB_A_USB_OV_Candidate.kicad_sch').read_text())
ref=copy.deepcopy(next(s for s in kids(kid(old,'lib_symbols'),'symbol') if str(s[1]).endswith(':REF5025EIDR')));ref[1]=Q('USB_Protection:REF5025EIDR')
cmp=custom('TLV1812DR',[pin(3,'OV_IN+',-22.86,20.32,0,'input'),pin(2,'OV_IN-',-22.86,15.24,0,'input'),pin(5,'OFF_IN+',-22.86,-20.32,0,'input'),pin(6,'OFF_IN-',-22.86,-25.4,0,'input'),pin(1,'OV_OUT',22.86,17.78,180,'output'),pin(7,'SERVICE_OUT',22.86,-22.86,180,'output'),pin(8,'VDD',0,35.56,270,'power_in'),pin(4,'GND',0,-40.64,90,'power_in')],(-17.78,30.48,17.78,-35.56))
logic=custom('SN74LVC1G97DBVR',[pin(3,'In0_OV_OK',-15.24,5.08,0,'input'),pin(6,'In2_SERVICE_OK',-15.24,-5.08,0,'input'),pin(1,'In1_MODE_GND',-15.24,-12.7,0,'input'),pin(4,'Y_ALLOW',15.24,0,180,'output'),pin(5,'VCC',0,22.86,270,'power_in'),pin(2,'GND',0,-25.4,90,'power_in')],(-10.16,17.78,10.16,-20.32))
ext=custom('GPIO_CONTEXT',[pin(1,'OFF_REQ',10.16,0,180,'output')],(-5.08,5.08,5.08,-5.08))
env=custom('U9_EN_CONTEXT',[pin(1,'EN_UVLO',-15.24,0,0,'input')],(-10.16,5.08,10.16,-5.08))
libs=[ref,cmp,logic,ext,env,standard('Device','R'),standard('Device','C'),standard('power','PWR_FLAG')]
root=uid('root')
doc=['kicad_sch',['version','20250114'],['generator',Q('eeschema')],['generator_version',Q('9.0')],['uuid',root],['paper',Q('A2')],['title_block',['title',Q('USB OV + SERVICE CONTROL REVB - ISOLATED CANDIDATE')],['date',Q('2026-10-13')],['rev',Q('B-DRAFT')],['comment','1',Q('SOURCE SCREEN ONLY / NOT INTEGRATED / MAIN R45 UNCHANGED')]],['lib_symbols',*libs]]
eps={}
def instance(lid,r,value,x,y,fp='',mpn='',a=0,physical=True):
 lib=next(s for s in libs if s[1]==lid)
 s=['symbol',['lib_id',Q(lid)],['at',f(x),f(y),str(a)],['unit','1'],['exclude_from_sim','no'],['in_bom','yes' if physical else 'no'],['on_board','yes' if physical else 'no'],['dnp','no'],['uuid',uid(r)]]
 if r.startswith(('R','C')) and a==0:fields=[prop('Reference',r,x+7.62,y-2.54),prop('Value',value,x+10.16,y+2.54)]
 elif r.startswith('R'):
  fields=[prop('Reference',r,x,y-5.08),prop('Value',value,x,y+5.08)]
  for p in fields:kid(p,'at')[3]='90'
 else:
  dy=45.72 if r=='U2' else 38.1 if r=='U3' else 22.86
  fields=[prop('Reference',r,x,y-dy),prop('Value',value,x,y-dy+3.81)]
 if r=='U2':
  for p in fields:kid(p,'at')[1]='304.8'
 if r.startswith('#'):
  fields=[prop('Reference',r,x,y,True),prop('Value',value,x,y,True)]
 s+=fields+[prop('Footprint',fp,x,y,True),prop('MPN',mpn,x,y,True),prop('Selection Status','ISOLATED CANDIDATE; rating/POR/CM/physical HOLD' if physical else 'NON-BOM EXISTING ENDPOINT CONTEXT',x,y,True)]
 for sub in kids(lib,'symbol'):
  for p in kids(sub,'pin'):
   n=str(kid(p,'number')[1]);px,py=map(float,kid(p,'at')[1:3]);ang=math.radians(a)
   eps[(r,n)]=(round(x+px*math.cos(ang)-py*math.sin(ang),5),round(y-px*math.sin(ang)-py*math.cos(ang),5))
   s.append(['pin',Q(n),['uuid',uid(r+'pin'+n)]])
 s.append(['instances',['project',Q(NAME),['path',Q('/'+str(root)),['reference',Q(r)],['unit','1']]]]);doc.append(s)
instance(str(ref[1]),'U1','REF5025EIDR',76.2,114.3,'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm','REF5025EIDR')
instance(str(cmp[1]),'U2','TLV1812DR',327.66,144.78,'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm','TLV1812DR')
instance(str(logic[1]),'U3','SN74LVC1G97DBVR',485.14,193.04,'Package_TO_SOT_SMD:SOT-23-6','SN74LVC1G97DBVR')
rfp='Resistor_SMD:R_0805_2012Metric';cfp='Capacitor_SMD:C_0805_2012Metric'
rows=[('R1','10k 0.1%',226.06,91.44,0,'TNPU080510K0BZEA00'),('R2','1k 0.1%',226.06,106.68,0,'TNPU08051K00BZEA00'),('R3','10k 0.1%',226.06,137.16,0,'TNPU080510K0BZEA00'),
('R4','499R 0.1%',175.26,205.74,90,'TNPU0805499RBZEA00'),('R5','100k 0.1%',203.2,226.06,0,'TNPU0805100KBZEA00'),('R6','1M 0.1%',246.38,205.74,90,'TNPW08051M00BEEA'),
('R7','34.8k 1%',381,139.7,0,'CRCW080534K8FKEA'),('R8','10k 1%',381,165.1,0,'CRCW080510K0FKEA'),('R9','34.8k 1%',431.8,193.04,0,'CRCW080534K8FKEA'),('R10','10k 1%',431.8,218.44,0,'CRCW080510K0FKEA'),
('R11','10k 0.1%',76.2,218.44,0,'TNPW080510K0BEEA'),('R12','10k 0.1%',76.2,248.92,0,'TNPW080510K0BEEA'),('R13','4.7k 1%',170.18,302.26,90,'CRCW08054K70FKEA'),('R14','10k 1%',203.2,320.04,0,'CRCW080510K0FKEA'),
('R15','100R 1%',528.32,193.04,90,'CRCW0805100RFKEA'),('R16','33k 1%',548.64,208.28,0,'CRCW080533K0FKEA')]
for r,v,x,y,a,mpn in rows:instance('Device:R',r,v,x,y,rfp,mpn,a)
for r,v,x,y,mpn in [('C1','100nF 50V',40.64,119.38,'GRM21BR71H104KA01L'),('C2','1uF 25V',111.76,125.73,'C2012X7R1E105K125AB'),('C3','100nF 50V',360.68,104.14,'GRM21BR71H104KA01L'),('C4','100nF 50V',515.62,175.26,'GRM21BR71H104KA01L')]:instance('Device:C',r,v,x,y,cfp,mpn)
instance(str(ext[1]),'X1','STM OFF REQ CONTEXT',129.54,302.26,physical=False)
instance(str(env[1]),'U9','U9 EN CONTEXT',568.96,193.04,physical=False)
for r,x,y in [('#FLG01',30.48,106.68),('#FLG02',30.48,149.86),('#FLG03',226.06,78.74)]:instance('power:PWR_FLAG',r,'PWR_FLAG',x,y,physical=False)
counter=0
def ep(r,n):return eps[(r,str(n))]
def wire(*pts):
 global counter
 for a,b in zip(pts,pts[1:]):
  assert a!=b and (a[0]==b[0] or a[1]==b[1]),(a,b)
  doc.append(['wire',['pts',['xy',*map(f,a)],['xy',*map(f,b)]],['stroke',['width','0'],['type','default']],['uuid',uid('w'+str(counter))]]);counter+=1
def label(t,x,y,side='right'):doc.append(['label',Q(t),['at',f(x),f(y),'0'],effects(1,False,[side,'bottom']),['uuid',uid(t+str(x)+str(y))]])
def jun(x,y):doc.append(['junction',['at',f(x),f(y)],['diameter','0'],['color','0','0','0','0'],['uuid',uid('j'+str(x)+str(y))]])
def text(t,x,y,size=1.27):doc.append(['text',Q(t),['at',f(x),f(y),'0'],effects(size,False,['left','top']),['uuid',uid(t)]])
# Local reference/bypass. Unused E-grade pins intentionally open.
wire((30.48,106.68),ep('U1',2));wire((40.64,106.68),ep('C1',1));jun(40.64,106.68);label('USB_AUX_FUSED_POS',30.48,106.68,'left')
wire(ep('U1',6),(111.76,106.68),ep('C2',1));label('REF_2V5',111.76,106.68,'left')
wire(ep('C1',2),(40.64,149.86),(111.76,149.86),ep('C2',2));wire((30.48,149.86),(40.64,149.86));jun(40.64,149.86)
wire(ep('U1',4),(76.2,149.86));jun(76.2,149.86);label('PACK_NEG',30.48,149.86,'left')
for n in (1,3,5,7,8):doc.append(['no_connect',['at',*map(f,ep('U1',n))],['uuid',uid('refNC'+str(n))]])
# Sensing and reference/hysteresis are far blocks: explicit common-net labels.
wire((226.06,78.74),ep('R1',1));wire(ep('R1',2),ep('R2',1));wire(ep('R2',2),(226.06,121.92),ep('R3',1));wire(ep('R3',2),(226.06,152.4))
label('USB_5V',226.06,78.74);label('USB_SENSE',226.06,121.92);label('PACK_NEG',226.06,152.4)
wire((162.56,205.74),ep('R4',1));wire(ep('R4',2),(203.2,205.74),ep('R6',1));wire((203.2,205.74),ep('R5',1));jun(203.2,205.74)
wire(ep('R5',2),(203.2,241.3));wire(ep('R6',2),(261.62,205.74));label('REF_2V5',162.56,205.74);label('OV_REF',203.2,205.74);label('USB_ALLOW',261.62,205.74,'left');label('PACK_NEG',203.2,241.3)
# Both comparator sections and local PACK bypass; no joined PP outputs.
for n,t in [(3,'OV_REF'),(2,'USB_SENSE'),(5,'OFF_REF'),(6,'OFF_SENSE')]:
 x,y=ep('U2',n);wire((x-10.16,y),(x,y));label(t,x-10.16,y)
wire(ep('U2',8),(327.66,96.52),(360.68,96.52),ep('C3',1));label('USB_AUX_FUSED_POS',327.66,96.52)
wire(ep('U2',4),(327.66,195.58));label('PACK_NEG',327.66,195.58)
wire(ep('C3',2),(360.68,116.84));label('PACK_NEG',360.68,116.84)
wire(ep('U2',1),(381,127),ep('R7',1));wire(ep('R7',2),(381,149.86),ep('R8',1));wire(ep('R8',2),(381,177.8));label('OV_OK_LV',381,149.86);label('PACK_NEG',381,177.8)
wire(ep('U2',7),(355.6,167.64),(355.6,152.4));label('SERVICE_OK_HV',355.6,152.4,'left')
wire((431.8,177.8),ep('R9',1));label('SERVICE_OK_HV',431.8,177.8)
wire(ep('R9',2),(431.8,203.2),ep('R10',1));wire(ep('R10',2),(431.8,231.14));label('SERVICE_OK_LV',431.8,203.2);label('PACK_NEG',431.8,231.14)
# Service reference and request release.
wire((76.2,203.2),ep('R11',1));wire(ep('R11',2),(76.2,233.68),ep('R12',1));wire(ep('R12',2),(76.2,261.62));label('REF_2V5',76.2,203.2);label('OFF_REF',76.2,233.68);label('PACK_NEG',76.2,261.62)
wire(ep('X1',1),ep('R13',1));wire(ep('R13',2),(203.2,302.26),ep('R14',1));wire(ep('R14',2),(203.2,340.36));label('OFF_SENSE',203.2,302.26);label('PACK_NEG',203.2,340.36)
# Schmitt AND mode and 33k EN default. Hysteresis takes USB_ALLOW before R15.
for n,t in [(3,'OV_OK_LV'),(6,'SERVICE_OK_LV'),(1,'PACK_NEG')]:
 x,y=ep('U3',n);wire((x-10.16,y),(x,y));label(t,x-10.16,y)
wire(ep('U3',5),(485.14,162.56),(515.62,162.56),ep('C4',1));label('REF_2V5',485.14,162.56)
wire(ep('C4',2),(515.62,187.96));label('PACK_NEG',515.62,187.96)
wire(ep('U3',2),(485.14,233.68));label('PACK_NEG',485.14,233.68)
wire(ep('U3',4),ep('R15',1));label('USB_ALLOW',510.54,193.04)
wire(ep('R15',2),ep('U9',1));wire((548.64,193.04),ep('R16',1));jun(548.64,193.04);label('USB_EN_UVLO',548.64,193.04)
wire(ep('R16',2),(548.64,226.06));label('PACK_NEG',548.64,226.06)
text('USB PRIMARY OV + SERVICE CONTROL - REV B ISOLATED CANDIDATE',25.4,20.32,2.54)
text('23 physical parts / two existing endpoint context symbols excluded from BOM and board. No PCB-A integration.',25.4,30.48)
text('Pack-powered dual PUSH-PULL comparator. Reference-powered Schmitt gate: In1=GND selects AND; outputs are NOT wired together.',25.4,38.1)
text('Nominal healthy supply: OV_OK AND SERVICE_OK allows U9. Active HIGH OFF_REQ stops hub; HiZ request releases after reset.',25.4,45.72)
text('U9 current path, F8 and RSH4 remain outside this detail. Main R45=33.2k and all main circuits remain unchanged.',25.4,53.34)
text('REFERENCE / BYPASS',35.56,76.2);text('RAW USB SENSE',205.74,66.04);text('PACK COMPARATOR + LEVEL DIVIDERS',294.64,83.82)
text('PRECISION OV REFERENCE + HYSTERESIS',154.94,180.34);text('SERVICE THRESHOLD',35.56,187.96);text('GPIO CONTEXT + RELEASE',124.46,271.78)
text('Conditional static model only. Common-mode/supply translation and exact2.5V Schmitt/input-current bounds remain HOLD.',25.4,360.68)
text('Ref ramp/partial brownout, powered-off-A/live-B backfeed, zero-rail margins and dynamic overshoot are not certified by ERC.',25.4,368.3)
text('No instant5.25V clamp, no6Acontinuous guarantee, no fabrication or energizing. Quiet return/aging/noise/physical tests required.',25.4,375.92)
# Explicitly segment every branch/label/pin attachment, no hand-authored long-wire ambiguity.
breaks=set(eps.values())
for o in doc:
 if isinstance(o,list) and o[0]=='wire':breaks.update(tuple(map(float,p[1:3])) for p in kid(o,'pts')[1:])
 elif isinstance(o,list) and o[0] in {'junction','label'}:breaks.add(tuple(map(float,kid(o,'at')[1:3])))
normalized=[]
for o in doc:
 if not isinstance(o,list) or o[0]!='wire':normalized.append(o);continue
 a,b=[tuple(map(float,p[1:3])) for p in kid(o,'pts')[1:]]
 points=sorted((p for p in breaks if (a[0]==b[0]==p[0] and min(a[1],b[1])<=p[1]<=max(a[1],b[1])) or (a[1]==b[1]==p[1] and min(a[0],b[0])<=p[0]<=max(a[0],b[0]))),key=lambda p:abs(p[0]-a[0])+abs(p[1]-a[1]))
 for i,(p,q) in enumerate(zip(points,points[1:])):
  out=copy.deepcopy(o);kid(out,'pts')[1:]=[['xy',*map(f,p)],['xy',*map(f,q)]];kid(out,'uuid')[1]=uid(str(kid(o,'uuid')[1])+str(i));normalized.append(out)
doc=normalized
sym=['kicad_symbol_lib',['version','20231120'],['generator',Q('kicad_symbol_editor')],*copy.deepcopy(libs[:5])]
for s in kids(sym,'symbol'):s[1]=Q(str(s[1]).split(':')[-1])
targets=[(DEST/(NAME+'.kicad_sch'),dump(doc)+'\n'),(DEST/(NAME+'.kicad_pro'),json.dumps({'meta':{'filename':NAME+'.kicad_pro','version':1}},indent=2)+'\n'),(DEST/'USB_Protection.kicad_sym',dump(sym)+'\n'),(DEST/'sym-lib-table','(sym_lib_table (version 7) (lib (name "USB_Protection") (type "KiCad") (uri "${KIPRJMOD}/USB_Protection.kicad_sym") (options "") (descr "RevB isolated source candidate, not integrated")))\n')]
assert sys.argv[1] in {'--chunk','--repair-chunk'}
if sys.argv[1]=='--chunk':
 assert all(not p.exists() for p,t in targets),'Refuse overwrite'
 packet='*** Begin Patch\n'+''.join('*** Add File: '+p.as_posix()+'\n'+'\n'.join('+'+s for s in t.splitlines())+'\n' for p,t in targets)+'*** End Patch\n'
else:
 import difflib
 packet='*** Begin Patch\n'
 for p,t in targets:
  diff=list(difflib.unified_diff(p.read_text().splitlines(),t.splitlines(),n=2,lineterm=''))[2:]
  if diff:packet+='*** Update File: '+p.as_posix()+'\n'+'\n'.join('@@' if s.startswith('@@') else s for s in diff)+'\n'
 packet+='*** End Patch\n'
i=int(sys.argv[2]);size=16000;sys.stdout.reconfigure(encoding='utf-8')
if i==-1:print((len(packet)+size-1)//size)
else:
 assert i>=0 and i*size<len(packet);sys.stdout.write(packet[i*size:(i+1)*size])
