"""Read-only metadata delta and fresh native source check; no physical approval."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
BASE=Path(__file__).resolve().parent
REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,dump,kid,kids
NAME='USB_5V_Daughtercard_DRAFT'
USB=REPO/'PCB/AMR_USB_Converter'
before=parse((BASE/'backup-before-passive-metadata'/(NAME+'.kicad_sch')).read_text())
after=parse((USB/(NAME+'.kicad_sch')).read_text())
expected={'C8':'GRM21BR71H104KA01L','C9':'C0805C220J5GACTU',
          'R4':'CRCW080515K8FKEA','R5':'CRCW0805100RFKEA'}
def normalized(doc):
 doc=copy.deepcopy(doc)
 for s in kids(doc,'symbol'):
  ref=next(p[2] for p in kids(s,'property') if p[1]=='Reference')
  if ref not in expected: continue
  p=next(p for p in kids(s,'property') if p[1]=='MPN');p[2]='METADATA_ONLY'
  s[:]=[v for v in s if not isinstance(v,list) or v[0]!='property' or v[1] not in {'Datasheet','Procurement specification'}]
 return dump(doc)
assert normalized(before)==normalized(after),'Unexpected native functional/display edit'
for s in kids(after,'symbol'):
 ref=next(p[2] for p in kids(s,'property') if p[1]=='Reference')
 if ref not in expected: continue
 assert next(p[2] for p in kids(s,'property') if p[1]=='MPN')==expected[ref]
 for p in kids(s,'property'):
  if p[1] in {'Datasheet','Procurement specification'}:
   assert kid(kid(p,'effects'),'hide')[1]=='yes','Hidden metadata should remain hidden'
def graph(path):
 x=ET.parse(path).getroot()
 comps={c.attrib['ref']:c for c in x.findall('./components/comp')}
 nets={n.attrib['name']:sorted((v.attrib['ref'],v.attrib['pin']) for v in n.findall('node')) for n in x.findall('./nets/net')}
 return comps,nets
bc,bn=graph(BASE/'backup-before-passive-metadata/usb-converter.xml')
ac,an=graph(BASE/'usb-converter.xml')
assert len(ac)==17 and len(an)==12 and bn==an and set(bc)==set(ac)
for ref,c in ac.items():
 for field in ('value','footprint','tstamps','libsource'):
  b=bc[ref].find(field);a=c.find(field)
  assert ET.tostring(a)==ET.tostring(b),(ref,field)
 assert c.find("./fields/field[@name='MPN']").text,'Every electrical part needs selected MPN'
for report in ('usb-converter-erc.json',):
 x=json.loads((BASE/report).read_text());assert sum(len(s.get('violations',[])) for s in x['sheets'])==0
drc=json.loads((BASE/'usb-board-drc.json').read_text())
assert not drc['violations'] and not drc['schematic_parity'] and len(drc['unconnected_items'])==50
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(USB/(NAME+'.kicad_pcb'))==sha(BASE/'backup-before-passive-metadata'/(NAME+'.kicad_pcb'))=='76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820'
assert sha(REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/06_regulators_logic.kicad_sch')=='87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab'
assert sha(REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb')=='910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4'
print(json.dumps({'status':'PASS','changed_hidden_MPNs':expected,'components':17,'nets':12,
 'all_17_MPNs_selected':True,'graph_values_footprints_UUIDs_preserved':True,
 'board_and_main_preserved':True,'ERC':0,'DRC_geometry':0,'parity':0,'unconnected':50,
 'schematic_sha256':sha(USB/(NAME+'.kicad_sch')),'qualification':'NOT physical/fabrication approval'},indent=2))
