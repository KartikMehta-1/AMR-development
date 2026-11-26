"""Read-only exact graph/part/pin check; not analogue or hardware certification."""
import ast
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
BASE=Path(__file__).resolve().parent;REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,kid,kids
source=BASE/'OV_Revision_B/PCB_A_USB_Protection_RevB_DRAFT.kicad_sch'
x=ET.parse(BASE/'protection-revb.xml').getroot()
comps={c.attrib['ref']:c for c in x.findall('./components/comp')}
graph={n.attrib['name']:{(p.attrib['ref'],p.attrib['pin']) for p in n.findall('node')} for n in x.findall('./nets/net')}
expected={
 '/OFF_REF':'R11.2 R12.1 U2.5','/OFF_SENSE':'R13.2 R14.1 U2.6',
 '/OV_OK_LV':'R7.2 R8.1 U3.3','/OV_REF':'R4.2 R5.1 R6.1 U2.3',
 '/PACK_NEG':'C1.2 C2.2 C3.2 C4.2 R10.2 R12.2 R14.2 R16.2 R3.2 R5.2 R8.2 U1.4 U2.4 U3.1 U3.2',
 '/REF_2V5':'C2.1 C4.1 R11.1 R4.1 U1.6 U3.5',
 '/SERVICE_OK_HV':'R9.1 U2.7','/SERVICE_OK_LV':'R10.1 R9.2 U3.6',
 '/USB_5V':'R1.1','/USB_ALLOW':'R15.1 R6.2 U3.4',
 '/USB_AUX_FUSED_POS':'C1.1 C3.1 U1.2 U2.8','/USB_EN_UVLO':'R15.2 R16.1 U9.1',
 '/USB_SENSE':'R2.2 R3.1 U2.2','Net-(R1-Pad2)':'R1.2 R2.1',
 'Net-(R13-Pad1)':'R13.1 X1.1','Net-(U2-OV_OUT)':'R7.1 U2.1',
 'unconnected-(U1-DNC-Pad8)':'U1.8','unconnected-(U1-EN-Pad1)':'U1.1',
 'unconnected-(U1-NC-Pad7)':'U1.7','unconnected-(U1-NR-Pad5)':'U1.5','unconnected-(U1-TEMP-Pad3)':'U1.3'}
assert graph=={n:{tuple(p.split('.')) for p in v.split()} for n,v in expected.items()}
assert len(comps)==25 and len(graph)==21
values=['10k 0.1%','1k 0.1%','10k 0.1%','499R 0.1%','100k 0.1%','1M 0.1%',
 '34.8k 1%','10k 1%','34.8k 1%','10k 1%','10k 0.1%','10k 0.1%','4.7k 1%','10k 1%','100R 1%','33k 1%']
for i,value in enumerate(values,1):assert comps['R'+str(i)].findtext('value')==value
for ref,mpn,fp in [('U1','REF5025EIDR','Package_SO:SOIC-8_3.9x4.9mm_P1.27mm'),
                  ('U2','TLV1812DR','Package_SO:SOIC-8_3.9x4.9mm_P1.27mm'),
                  ('U3','SN74LVC1G97DBVR','Package_TO_SOT_SMD:SOT-23-6')]:
 assert comps[ref].findtext('footprint')==fp
 assert comps[ref].find("./fields/field[@name='MPN']").text==mpn
native=parse(source.read_text());physical=[];context=[]
for s in kids(native,'symbol'):
 ref=next(p[2] for p in kids(s,'property') if p[1]=='Reference')
 if ref.startswith('#'):continue
 assert kid(s,'in_bom')[1]==kid(s,'on_board')[1]
 if kid(s,'on_board')[1]=='yes':
  physical.append(ref);assert comps[ref].findtext('footprint');assert comps[ref].find("./fields/field[@name='MPN']").text
 else:context.append(ref)
assert len(physical)==23 and set(context)=={'X1','U9'}
cached={str(s[1]):s for s in kids(kid(native,'lib_symbols'),'symbol')}
def pinmap(s):
 return {str(kid(p,'number')[1]):str(kid(p,'name')[1]) for unit in kids(s,'symbol') for p in kids(unit,'pin')}
assert pinmap(cached['USB_Protection:TLV1812DR'])=={'1':'OV_OUT','2':'OV_IN-','3':'OV_IN+','4':'GND','5':'OFF_IN+','6':'OFF_IN-','7':'SERVICE_OUT','8':'VDD'}
assert pinmap(cached['USB_Protection:SN74LVC1G97DBVR'])=={'1':'In1_MODE_GND','2':'GND','3':'In0_OV_OK','4':'Y_ALLOW','5':'VCC','6':'In2_SERVICE_OK'}
assert sum(len(s.get('violations',[])) for s in json.loads((BASE/'protection-revb-erc.json').read_text())['sheets'])==0
for helper in BASE.glob('*.py'):ast.parse(helper.read_text(),filename=str(helper))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
assert sha(REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/06_regulators_logic.kicad_sch')=='87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab'
assert sha(REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb')=='910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4'
print(json.dumps({'status':'PASS','scope':'exact native graph/identity only',
 'components':25,'physical':23,'excluded_context':context,'nets':21,'ERC':0,
 'sch_sha256':sha(source),'main_unchanged':True,'full_error_POR_dynamic_physical':'HOLD'},indent=2))
