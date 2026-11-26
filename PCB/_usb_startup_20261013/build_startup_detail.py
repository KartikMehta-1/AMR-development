"""Emit a new isolated KiCad startup-detail patch; never write native files."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import uuid

BASE=Path(__file__).resolve().parent
REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,dump,kid,kids,Q,effects,standard,f
DEST=BASE/'Startup_Detail'
NAME='PCB_A_USB_Startup_DRAFT'
NS=uuid.UUID('fe70bf23-0ac2-43ab-905e-6cba817cde5c')
def uid(s): return Q(str(uuid.uuid5(NS,s)))
def prop(n,v,x,y,hidden=False): return ['property',Q(n),Q(v),['at',f(x),f(y),'0'],effects(1,hidden)]
def pin(n,name,x,y,a,kind):
    return ['pin',kind,'line',['at',f(x),f(y),str(a)],['length','5.08'],['name',Q(name),effects(1)],['number',Q(str(n)),effects(1)]]
def custom(name,pins,box):
    return ['symbol',Q('USB_Startup:'+name),['pin_names',['offset','1.016']],['in_bom','yes'],['on_board','yes'],prop('Reference','U',0,25.4),prop('Value',name,0,21.59),
        ['symbol',Q(name+'_0_1'),['rectangle',['start',f(box[0]),f(box[1])],['end',f(box[2]),f(box[3])],['stroke',['width','.254'],['type','default']],['fill',['type','background']]]],['symbol',Q(name+'_1_1'),*pins]]
sup=custom('TLV803EA24DCKR',[pin(1,'GND',0,-20.32,90,'power_in'),pin(2,'RESET_N',20.32,0,180,'open_collector'),pin(3,'VDD',0,20.32,270,'power_in')],(-15.24,15.24,15.24,-15.24))
buf=custom('74AUP1G07GW',[pin(1,'NC',-20.32,-10.16,0,'no_connect'),pin(2,'A_ALLOW',-20.32,0,0,'input'),pin(3,'GND',0,-20.32,90,'power_in'),pin(4,'Y_OD',20.32,0,180,'open_collector'),pin(5,'VCC',0,20.32,270,'power_in')],(-15.24,15.24,15.24,-15.24))
ctx=custom('REV_B_ALLOW_CONTEXT',[pin(1,'ALLOW',10.16,0,180,'output')],(-5.08,5.08,5.08,-5.08))
end=custom('U9_EN_CONTEXT',[pin(1,'EN_UVLO',-20.32,0,0,'input')],(-15.24,5.08,15.24,-5.08))
libs=[sup,buf,ctx,end,standard('Device','R'),standard('Device','C'),standard('power','PWR_FLAG')]
root=uid('root')
doc=['kicad_sch',['version','20250114'],['generator',Q('eeschema')],['generator_version',Q('9.0')],['uuid',root],['paper',Q('A4')],
    ['title_block',['title',Q('USB STARTUP GUARD - ISOLATED PROPOSAL')],['date',Q('2026-10-13')],['rev',Q('DRAFT')],['comment','1',Q('NOT SOURCE-CLOSED / NOT IN MAIN PCB-A / DO NOT FABRICATE')]],['lib_symbols',*libs]]
eps={}
def inst(lid,ref,val,x,y,fp='',mpn='',physical=True,fields=None,ds=''):
    lib=next(s for s in libs if str(s[1])==lid)
    s=['symbol',['lib_id',Q(lid)],['at',f(x),f(y),'0'],['unit','1'],['exclude_from_sim','no'],['in_bom','yes' if physical else 'no'],['on_board','yes' if physical else 'no'],['dnp','no'],['uuid',uid(ref)]]
    if ref.startswith('#'):fields=[(x,y),(x,y)]
    elif fields is None:fields=[(x+7.62,y-2.54),(x+10.16,y+2.54)]
    s.extend([prop('Reference',ref,*fields[0],ref.startswith('#')),prop('Value',val,*fields[1],ref.startswith('#')),prop('Footprint',fp,x,y,True),prop('MPN',mpn,x,y,True),prop('Datasheet',ds,x,y,True),prop('Selection Status','PROPOSAL; startup/leakage/dynamic qualification HOLD' if physical else 'EXCLUDED EXISTING ENDPOINT CONTEXT',x,y,True)])
    for sub in kids(lib,'symbol'):
        for p in kids(sub,'pin'):
            n=str(kid(p,'number')[1]);px,py=map(float,kid(p,'at')[1:3]);eps[ref,n]=(round(x+px,5),round(y-py,5));s.append(['pin',Q(n),['uuid',uid(ref+'pin'+n)]])
    s.append(['instances',['project',Q(NAME),['path',Q('/'+str(root)),['reference',Q(ref)],['unit','1']]]]);doc.append(s)
inst(str(sup[1]),'U4','TLV803EA24DCKR',76.2,81.28,'Package_TO_SOT_SMD:SOT-323_SC-70','TLV803EA24DCKR',fields=[(111.76,55.88),(111.76,59.69)],ds='https://www.ti.com/lit/ds/symlink/tlv803e.pdf')
inst(str(buf[1]),'U5','74AUP1G07GW',76.2,134.62,'Package_TO_SOT_SMD:SOT-353_SC-70-5','74AUP1G07GW,125',fields=[(111.76,109.22),(111.76,113.03)],ds='https://assets.nexperia.com/documents/data-sheet/74AUP1G07.pdf')
for ref,val,x,y,mpn in [('R15','150k 1%',167.64,81.28,'CRCW0805150KFKEA'),('R16','220k 1%',167.64,154.94,'CRCW0805220KFKEA')]:
    inst('Device:R',ref,val,x,y,'Resistor_SMD:R_0805_2012Metric',mpn,ds='https://www.vishay.com/docs/20035/dcrcwe3.pdf')
for ref,x in [('C1',220.98),('C2',254)]:inst('Device:C',ref,'100nF 50V',x,48.26,'Capacitor_SMD:C_0805_2012Metric','C0805C104K5RACTU',ds='https://yageogroup.com/download/specsheet/C0805C104K5RACTU')
inst(str(ctx[1]),'X1','RevB ALLOW',22.86,134.62,physical=False,fields=[(22.86,121.92),(22.86,125.73)])
inst(str(end[1]),'U9','Existing U9 EN',228.6,104.14,physical=False,fields=[(228.6,86.36),(228.6,90.17)])
for ref,x,y in [('#FLG01',76.2,50.8),('#FLG02',76.2,172.72)]:inst('power:PWR_FLAG',ref,'PWR_FLAG',x,y,physical=False)
counter=0
def ep(ref,n):return eps[ref,str(n)]
def wire(*pts):
    global counter
    for a,b in zip(pts,pts[1:]):
        assert a!=b and (a[0]==b[0] or a[1]==b[1]),(a,b)
        doc.append(['wire',['pts',['xy',*map(f,a)],['xy',*map(f,b)]],['stroke',['width','0'],['type','default']],['uuid',uid('wire'+str(counter))]]);counter+=1
def label(t,x,y,side='right'):doc.append(['label',Q(t),['at',f(x),f(y),'0'],effects(1,False,[side,'bottom']),['uuid',uid(t+str(x)+str(y))]])
def jun(x,y):doc.append(['junction',['at',f(x),f(y)],['diameter','0'],['color','0','0','0','0'],['uuid',uid('j'+str(x)+str(y))]])
def note(t,x,y,size=1.27):doc.append(['text',Q(t),['at',f(x),f(y),'0'],effects(size,False,['left','top']),['uuid',uid(t)]])
wire(ep('U4',3),(76.2,50.8),(167.64,50.8),ep('R15',1));label('REF_2V5',76.2,50.8,'left')
wire(ep('U4',1),(76.2,106.68));label('PACK_NEG',76.2,106.68,'left')
wire(ep('U4',2),(137.16,81.28),(137.16,104.14),(167.64,104.14))
wire(ep('R15',2),(167.64,104.14),(167.64,134.62),ep('R16',1));wire((167.64,104.14),ep('U9',1));jun(167.64,104.14);label('GUARDED_EN',190.5,104.14)
wire(ep('U5',4),(167.64,134.62));jun(167.64,134.62)
wire(ep('U5',5),(76.2,109.22));label('REF_2V5',76.2,109.22,'left')
wire(ep('X1',1),ep('U5',2));label('USB_ALLOW',50.8,134.62)
wire(ep('U5',3),(76.2,172.72),(167.64,172.72),ep('R16',2));label('PACK_NEG',76.2,172.72,'left')
doc.append(['no_connect',['at',*map(f,ep('U5',1))],['uuid',uid('U5NC')]])
for ref,x in [('C1',220.98),('C2',254)]:
    wire((x,35.56),ep(ref,1));label('REF_2V5',x,35.56,'left');wire(ep(ref,2),(x,60.96));label('PACK_NEG',x,60.96,'left')
note('USB STARTUP GUARD - SEPARATE ENGINEERING PROPOSAL',20.32,12.7,2.03)
note('Healthy REF + RevB ALLOW releases U9; supervisor or low ALLOW pulls EN down.',20.32,22.86)
note('Never leave RevB 100ohm push-pull path in parallel. Feedback stays on USB_ALLOW.',20.32,29.21)
note('LOCAL NEW-IC BYPASS',215.9,22.86,1)
note('Six physical parts: four additions + two replacements. No new PCB / no main edit.',20.32,175.26,1)
note('HOLD: arbitrary-input leakage; exact-rail RESET leakage; low/open rail; timing.',20.32,180.34,1)
note('Conditional HIGH >=1.354V; RESET LOW <=0.3V. These are NOT all-ramp guarantees.',20.32,185.42,1)
note('No routing, 6A assembly guarantee, 5.25V clamp, energizing or fabrication.',20.32,190.5,1)
# Split wire runs at every pin/branch/label anchor before export.
breaks=set(eps.values())
for o in doc:
    if isinstance(o,list) and o[0]=='wire':breaks.update(tuple(map(float,p[1:3])) for p in kid(o,'pts')[1:])
    elif isinstance(o,list) and o[0] in ('label','junction'):breaks.add(tuple(map(float,kid(o,'at')[1:3])))
out=[]
for o in doc:
    if not isinstance(o,list) or o[0]!='wire':out.append(o);continue
    a,b=[tuple(map(float,p[1:3])) for p in kid(o,'pts')[1:]]
    points=sorted((p for p in breaks if (a[0]==b[0]==p[0] and min(a[1],b[1])<=p[1]<=max(a[1],b[1])) or (a[1]==b[1]==p[1] and min(a[0],b[0])<=p[0]<=max(a[0],b[0]))),key=lambda p:abs(p[0]-a[0])+abs(p[1]-a[1]))
    for i,(p,q) in enumerate(zip(points,points[1:])):
        w=copy.deepcopy(o);kid(w,'pts')[1:]=[['xy',*map(f,p)],['xy',*map(f,q)]];kid(w,'uuid')[1]=uid(str(kid(o,'uuid')[1])+str(i));out.append(w)
doc=out
sym=['kicad_symbol_lib',['version','20231120'],['generator',Q('kicad_symbol_editor')],*copy.deepcopy(libs[:4])]
for s in kids(sym,'symbol'):s[1]=Q(str(s[1]).split(':')[-1])
targets=[(DEST/(NAME+'.kicad_sch'),dump(doc)+'\n'),(DEST/(NAME+'.kicad_pro'),json.dumps({'meta':{'filename':NAME+'.kicad_pro','version':1}},indent=2)+'\n'),(DEST/'USB_Startup.kicad_sym',dump(sym)+'\n'),(DEST/'sym-lib-table','(sym_lib_table (version 7) (lib (name "USB_Startup") (type "KiCad") (uri "${KIPRJMOD}/USB_Startup.kicad_sym") (options "") (descr "Startup proposal only; source qualification HOLD")))\n')]
assert sys.argv[1]=='--patch'
assert all(not p.exists() for p,t in targets),'Refuse to overwrite native work'
packet='*** Begin Patch\n'+''.join('*** Add File: '+p.as_posix()+'\n'+'\n'.join('+'+s for s in t.splitlines())+'\n' for p,t in targets)+'*** End Patch\n'
sys.stdout.reconfigure(encoding='utf-8');sys.stdout.write(packet)
