"""Read-only candidate checks; JSON to stdout, no runtime or native writes."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

BASE=Path(__file__).resolve().parent
root=ET.parse(BASE/'orin-candidate.xml').getroot()
comps={c.attrib['ref']:c for c in root.findall('./components/comp')}
assert set(comps)=={'U1','J1','J2','R1','C1','C2','C3','C4','C5','C6'}
nets={n.attrib['name']:{(p.attrib['ref'],p.attrib['pin']) for p in n.findall('node')} for n in root.findall('./nets/net')}
assert nets['/VIN_FUSED']=={('J1','1'),('U1','1'),('C1','1'),('C2','1'),('C3','1')}
assert nets['/VOUT_12V']=={('J2','1'),('U1','6'),('C4','1'),('C5','1'),('C6','1')}
assert nets['/COMMON_RETURN']=={('J1','2'),('J2','2'),('U1','2'),('U1','4'),('R1','2'),*((f'C{i}','2') for i in range(1,7))}
assert nets['Net-(U1-ON/OFF_N)']=={('R1','1'),('U1','3')}
assert nets['unconnected-(U1-TRIM-Pad5)']=={('U1','5')}
assert len(nets)==5
assert comps['R1'].findtext('value')=='0R FIT = ON'
assert comps['U1'].findtext('footprint')=='Orin_Candidates:TDK_i1C_6Pin_TOP_rev6_DRAFT'
assert root.find("./nets/net[@name='unconnected-(U1-TRIM-Pad5)']/node").attrib['pintype']=='input+no_connect'
expected={'C1':'UPW1H221MPD6','C4':'UPW1H331MPD',**{f'C{i}':'C3225X7R2A106K250AC' for i in (2,3,5,6)}}
for ref,mpn in expected.items():
    fields={f.attrib['name']:f.text for f in comps[ref].findall('./fields/field')}
    assert fields['MPN']==mpn,(ref,fields)
violations=[v for sheet in json.loads((BASE/'orin-erc.json').read_text())['sheets'] for v in sheet['violations']]
assert not violations,violations
assert all(not p.name.endswith('.lck') for p in BASE.iterdir())
source=BASE.parents[1]/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power.pretty/PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012.kicad_mod'
candidate=BASE/'Orin_Candidates.pretty'/source.name
assert source.read_bytes()==candidate.read_bytes()
raw=(BASE/'Orin_Candidates.pretty/TDK_i1C_6Pin_TOP_rev6_DRAFT.kicad_mod').read_text()
from build_orin_candidate import parse,kid,kids
land=parse(raw)
expected_raw={'1':(0,12.7),'2':(0,7.62),'3':(0,0),'4':(20.32,0),'5':(20.32,10.16),'6':(20.32,20.32)}
for p in kids(land,'pad'):
    assert tuple(map(float,kid(p,'at')[1:3]))==expected_raw[str(p[1])]
    assert float(kid(p,'drill')[1])==1.6
    assert tuple(map(float,kid(p,'size')[1:3]))==(3,3)
assert len(kids(land,'pad'))==6
print(json.dumps({'result':'PASS','components':len(comps),'nets':len(nets),'assigned_footprints':10,'raw_footprint':'Maker rev6 TOP-view nominal6-pad map; engineer1.6mm drill/3mm pad DRAFT; fit/process HOLD','erc_violations':0,'trim_pin5':'intentional NC,12V default','enable_pin3':'R1 populated0R to local common return','exact_header_copy':'PASS','native_sha256':hashlib.sha256((BASE/'Orin_12V_Daughtercard_DRAFT.kicad_sch').read_bytes()).hexdigest(),'netlist_sha256':hashlib.sha256((BASE/'orin-candidate.xml').read_bytes()).hexdigest(),'hardware':'NOT RUN','routing':'NOT STARTED'},indent=2))
