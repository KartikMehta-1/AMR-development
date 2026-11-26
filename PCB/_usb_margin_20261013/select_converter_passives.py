"""Emit guarded apply_patch only: four hidden MPN/data fields, no graph changes."""
import copy
from pathlib import Path
import sys
BASE=Path(__file__).resolve().parent
REPO=BASE.parents[1]
sys.path.insert(0,str(REPO/'PCB/_converter_closure_20261012'))
from build_orin_candidate import parse,dump,kid,kids,Q
target=REPO/'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch'
before=target.read_text().rstrip('\n')
doc=parse(before)
selected={
 'C8':('GRM21BR71H104KA01L','https://pim.murata.com/asset/pim4/ceramicCapacitorSMD/GRM21BR71H104KA01-01-EN_PDF_CERAMICCAPACITORSMD?lastModifiedDatetime=20250707233810','100nF 50V X7R 10% 0805; effective capacitance/process HOLD'),
 'C9':('C0805C220J5GACTU','https://search.kemet.com/component-documentation/download/specsheet/C0805C220J5GACTU','22pF 50V C0G 5% 0805; stability/process HOLD'),
 'R4':('CRCW080515K8FKEA','https://www.vishay.com/docs/20035/dcrcwe3.pdf','15.8k 1% 100ppm/K 0805; RT frequency qualification HOLD'),
 'R5':('CRCW0805100RFKEA','https://www.vishay.com/docs/20035/dcrcwe3.pdf','100ohm 1% 100ppm/K 0805; BOOT stress qualification HOLD'),
}
changed=[]
for s in kids(doc,'symbol'):
 ref=next(p[2] for p in kids(s,'property') if p[1]=='Reference')
 if ref not in selected: continue
 p=next(p for p in kids(s,'property') if p[1]=='MPN')
 assert not p[2], 'Refuse overwriting selected MPN'
 p[2]=Q(selected[ref][0])
 for name,value in [('Datasheet',selected[ref][1]),('Procurement specification',selected[ref][2])]:
  assert not any(x[1]==name for x in kids(s,'property'))
  n=copy.deepcopy(p);n[1]=Q(name);n[2]=Q(value);s.append(n)
 changed.append(ref)
assert set(changed)==set(selected)
packet='*** Begin Patch\n*** Update File: '+target.as_posix()+'\n@@\n-'+before+'\n+'+dump(doc)+'\n*** End Patch\n'
assert sys.argv[1]=='--chunk'
size=16000;i=int(sys.argv[2]);sys.stdout.reconfigure(encoding='utf-8')
if i==-1: print((len(packet)+size-1)//size)
else:
 assert i>=0 and i*size<len(packet)
 sys.stdout.write(packet[i*size:(i+1)*size])
