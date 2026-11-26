"""Emit NEW unrouted USB daughtercard placement board; no native writes."""
import copy
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
BASE=Path(__file__).resolve().parent
REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,dump,kid,kids,Q,f
sys.path.insert(0,str(BASE))
from build_usb_converter import DEST,NAME,uid,rootid
KICAD=Path('C:/Program Files/KiCad/9.0/share/kicad')
xml=ET.parse(BASE/'usb-converter.xml').getroot()
comps={c.attrib['ref']:c for c in xml.findall('./components/comp')}
codes={n.attrib['name']:i+1 for i,n in enumerate(xml.findall('./nets/net'))}
nodes={(v.attrib['ref'],v.attrib['pin']):(codes[n.attrib['name']],n.attrib['name'])
       for n in xml.findall('./nets/net') for v in n.findall('node')}
locations={'J1':(14,15,0),'J2':(48,15,0),'U1':(35,62,0),'C1':(12,59,0),
    'C2':(28.65,59.075,180),'C3':(41.35,59.075,0),
    'C4':(28.65,64.925,180),'C5':(41.35,64.925,0),
    'C6':(29.35,68.4,180),'C7':(40.65,68.4,0),'C8':(35,68.4,0),
    'C9':(26,71.8,0),'R1':(22.5,60,0),'R2':(22.5,64,0),
    'R3':(22.5,68,0),'R4':(45.72,61.4,0),'R5':(29.35,61.95,0)}
old=parse((REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb').read_text())
board=['kicad_pcb',['version','20241229'],['generator',Q('pcbnew')],['generator_version',Q('9.0')],
    ['general',['thickness','1.6']],['paper',Q('A4')],copy.deepcopy(kid(old,'layers')),
    ['setup',['pad_to_mask_clearance','0']],['net','0',Q('')]]
for name,code in codes.items(): board.append(['net',str(code),Q(name)])
for ref,comp in comps.items():
    fpname=comp.findtext('footprint');lib,name=fpname.split(':',1)
    directory=DEST/'USB_Candidates.pretty' if lib=='USB_Candidates' else KICAD/'footprints'/(lib+'.pretty')
    fp=copy.deepcopy(parse((directory/(name+'.kicad_mod')).read_text()))
    fp[1]=Q(fpname)
    fp[:]=[v for v in fp if not isinstance(v,list) or v[0] not in {'at','path','uuid','sheetname','sheetfile'}]
    x,y,a=locations[ref]
    fp.extend([['at',f(x),f(y),str(a)],['uuid',uid('board'+ref)],
        ['path',Q('/'+str(rootid)+'/'+str(uid(ref)))],['sheetname',Q('')],['sheetfile',Q(NAME+'.kicad_sch')]])
    for p in kids(fp,'property'):
        if p[1]=='Reference':
            p[2]=Q(ref)
            e=kid(p,'effects');font=kid(e,'font');kid(font,'size')[1:]=['.8','.8']
            at=kid(p,'at')
            if ref in {'C2','C4','C6'}: at[1:]=['3.3','0','180']
            if ref in {'C3','C5','C7'}: at[1:]=['3.3','0','0']
            if ref=='C8': at[1:]=['0','2','0']
            if ref=='R5': at[1:]=['-3.1','0','0']
            if ref=='R4': at[1:]=['3.1','0','0']
        if p[1]=='Value': p[2]=Q(comp.findtext('value'))
    for pad in kids(fp,'pad'):
        pad[:]=[v for v in pad if not isinstance(v,list) or v[0] not in {'net','uuid'}]
        n=str(pad[1])
        if n:
            code,net=nodes[(ref,n)];pad.append(['net',str(code),Q(net)])
        pad.append(['uuid',uid('board'+ref+n+dump(kid(pad,'at')))])
    board.append(fp)
for i,(x,y) in enumerate(((4,4),(66,4),(4,91),(66,91)),1):
    fp=copy.deepcopy(parse((KICAD/'footprints/MountingHole.pretty/MountingHole_3.2mm_M3.kicad_mod').read_text()))
    fp[1]=Q('MountingHole:MountingHole_3.2mm_M3');kid(fp,'attr').append('board_only')
    fp.extend([['at',f(x),f(y)],['uuid',uid('mount'+str(i))]])
    for p in kids(fp,'property'):
        if p[1]=='Reference':
            p[2]=Q('H'+str(i))
            if i in (1,2): kid(p,'at')[2]='4'
    board.append(fp)
for i,(a,b) in enumerate((((0,0),(70,0)),((70,0),(70,95)),((70,95),(0,95)),((0,95),(0,0)))):
    board.append(['gr_line',['start',*map(f,a)],['end',*map(f,b)],['stroke',['width','.05'],['type','default']],['layer',Q('Edge.Cuts')],['uuid',uid('edge'+str(i))]])
for i,(text,y) in enumerate((('NOMINAL USB PLACEMENT / UNROUTED',4),('NOT FOR FABRICATION / KEEP HUB OFF',7),('PRIMARY OV + HOT LOOP QUALIFICATION HOLD',48))):
    board.append(['gr_text',Q(text),['at','35',f(y)],['layer',Q('Dwgs.User')],['uuid',uid('note'+str(i))],['effects',['font',['size','1','1'],['thickness','.15']]]])
target=DEST/(NAME+'.kicad_pcb')
assert sys.argv[1] in {'--chunk','--review-chunk'}
if sys.argv[1]=='--chunk':
    assert not target.exists(),'Refuse overwrite'
    packet='*** Begin Patch\n*** Add File: '+target.as_posix()+'\n+'+dump(board)+'\n*** End Patch\n'
else:
    before=target.read_text().rstrip('\n')
    packet='*** Begin Patch\n*** Update File: '+target.as_posix()+'\n@@\n-'+before+'\n+'+dump(board)+'\n*** End Patch\n'
i=int(sys.argv[2]);size=16000
sys.stdout.reconfigure(encoding='utf-8')
if i==-1: print((len(packet)+size-1)//size)
else:
    assert i>=0 and i*size<len(packet)
    sys.stdout.write(packet[i*size:(i+1)*size])
