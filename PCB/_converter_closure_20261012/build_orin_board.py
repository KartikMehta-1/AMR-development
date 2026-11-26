"""Emit an apply_patch packet for an isolated unrouted nominal placement board.

No native writes, no parent project edits. Package geometry is nominal only.
No trace/current/thermal/fabrication claim. Run with --emit-patch only once.
"""
import copy
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from build_orin_candidate import AUDIT,KICAD,Q,parse,dump,kid,kids,uid,f,rootid

root=ET.parse(AUDIT/'orin-candidate.xml').getroot()
comps={c.attrib['ref']:c for c in root.findall('./components/comp')}
def canonical_net(name):
    # Native netlists escape slash inside auto-generated pin names, not sheet paths.
    return name.replace('/', '{slash}') if name.startswith('Net-(') else name

netnames=[canonical_net(n.attrib['name']) for n in root.findall('./nets/net')]
codes={name:i+1 for i,name in enumerate(netnames)}
nodes={(p.attrib['ref'],p.attrib['pin']):(codes[canonical_net(n.attrib['name'])],canonical_net(n.attrib['name']))
       for n in root.findall('./nets/net') for p in n.findall('node')}
locations={'J1':(12,15),'J2':(46,15),'U1':(24.79,52.79),
           'C1':(8,51),'C2':(18,62),'C3':(18,70),'R1':(19,57),
           'C4':(54,82),'C5':(52,73),'C6':(54,65)}
board=['kicad_pcb',['version','20241229'],['generator',Q('pcbnew')],
       ['generator_version',Q('9.0')],['general',['thickness','1.6']],['paper',Q('A4')],
       ['layers',['0',Q('F.Cu'),'signal'],['2',Q('B.Cu'),'signal'],
        ['13',Q('F.Paste'),'user'],['15',Q('B.Paste'),'user'],
        ['5',Q('F.SilkS'),'user'],['7',Q('B.SilkS'),'user'],
        ['1',Q('F.Mask'),'user'],['3',Q('B.Mask'),'user'],
        ['17',Q('Dwgs.User'),'user',Q('User.Drawings')],
        ['19',Q('Cmts.User'),'user',Q('User.Comments')],
        ['25',Q('Edge.Cuts'),'user'],['27',Q('Margin'),'user'],
        ['31',Q('F.CrtYd'),'user',Q('F.Courtyard')],['29',Q('B.CrtYd'),'user',Q('B.Courtyard')],
        ['35',Q('F.Fab'),'user'],['33',Q('B.Fab'),'user']],
       ['setup',['pad_to_mask_clearance','0']],['net','0',Q('')]]
for name,code in codes.items(): board.append(['net',str(code),Q(name)])
for ref,comp in comps.items():
    fpname=comp.findtext('footprint'); lib,name=fpname.split(':',1)
    directory=AUDIT/'Orin_Candidates.pretty' if lib=='Orin_Candidates' else KICAD/'footprints'/(lib+'.pretty')
    footprint=copy.deepcopy(parse((directory/(name+'.kicad_mod')).read_text(encoding='utf-8')))
    footprint[1]=Q(fpname)
    footprint[:]=[x for x in footprint if not isinstance(x,list) or x[0] not in {'at','path','uuid','sheetname','sheetfile'}]
    x,y=locations[ref]
    footprint.extend([['at',f(x),f(y)],['uuid',uid('board-'+ref)],
                      ['path',Q('/'+str(rootid)+'/'+str(uid(ref)))],
                      ['sheetname',Q('')],['sheetfile',Q('Orin_12V_Daughtercard_DRAFT.kicad_sch')]])
    for prop in kids(footprint,'property'):
        if prop[1]=='Reference': prop[2]=Q(ref)
        if prop[1]=='Value': prop[2]=Q(comp.findtext('value'))
    for pad in kids(footprint,'pad'):
        pad[:]=[x for x in pad if not isinstance(x,list) or x[0] not in {'net','uuid'}]
        if str(pad[1]):
            code,name=nodes[(ref,str(pad[1]))]
            pad.append(['net',str(code),Q(name)])
        pad.append(['uuid',uid('board-'+ref+'-'+str(pad[1])+'-'+dump(kid(pad,'at')))])
    board.append(footprint)
for i,(x,y) in enumerate(((4,4),(66,4),(4,91),(66,91)),1):
    fp=copy.deepcopy(parse((KICAD/'footprints/MountingHole.pretty/MountingHole_3.2mm_M3.kicad_mod').read_text()))
    fp[1]=Q('MountingHole:MountingHole_3.2mm_M3')
    kid(fp,'attr').append('board_only')  # Mechanical-only NPTH, not a source component.
    fp.extend([['at',f(x),f(y)],['uuid',uid('mount'+str(i))]])
    for prop in kids(fp,'property'):
        if prop[1]=='Reference':
            prop[2]=Q('H'+str(i))
            if i in (1,2): kid(prop,'at')[2]='4'  # Keep top references inside outline.
    board.append(fp)
for i,(a,b) in enumerate((((0,0),(70,0)),((70,0),(70,95)),((70,95),(0,95)),((0,95),(0,0)))):
    board.append(['gr_line',['start',*map(f,a)],['end',*map(f,b)],['stroke',['width','.05'],['type','default']],['layer',Q('Edge.Cuts')],['uuid',uid('edge'+str(i))]])
for i,(text,y) in enumerate((('NOMINAL PLACEMENT ONLY - UNROUTED',7),('12V ONLY / KEEP ORIN DISCONNECTED',4),('RAW DRILL/JOIN/FIT + THERMAL HOLD',46))):
    board.append(['gr_text',Q(text),['at','35',f(y)],['layer',Q('Dwgs.User')],['uuid',uid('note'+str(i))],['effects',['font',['size','1','1'],['thickness','.15']]]])
target=AUDIT/'Orin_12V_Daughtercard_DRAFT.kicad_pcb'
assert sys.argv[1:]==['--emit-patch'] and not target.exists()
print('*** Begin Patch\n*** Add File: '+target.as_posix()+'\n+'+dump(board)+'\n*** End Patch')
