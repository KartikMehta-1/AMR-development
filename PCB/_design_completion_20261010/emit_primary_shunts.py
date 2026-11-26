"""Emit manufacturer-backed shunt updates; no native writes."""
from pathlib import Path
import runpy,copy
REPO=Path(__file__).resolve().parents[2]
T=runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
def hidden(s,k,v):
 p=next((p for p in T['children'](s,'property') if p[1]==k),None)
 if p is None:p=copy.deepcopy(T['prop'](s,'Footprint'));p[1]=T['Quoted'](k);s.append(p)
 p[2]=T['Quoted'](v)
parts=[]
for f,ref,mpn,value,fp,url,maker,spec in [
 ('01_pack_entry.kicad_sch','RSH1','CSS4J-4026R-1L00F','1m 1% 8W KELVIN','AMR_Power:R_Shunt_Bourns_CSS4J_4026_DRAFT','https://www.bourns.com/docs/product-datasheets/css4j-4026.pdf','Bourns','MakerRev01/26:8W at70C TERMINAL; 30A30mV0.9W; nominalINA226FS81.92A. Changes0.75m->1m: updatecalibrationbeforeuse. Four independent force/sense copper lands; thermal/process/revision qualification required.'),
 ('04_arm_safety.kicad_sch','RSH2','WSK25125L000FEA','5m 1% 1W KELVIN','Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm','https://www.vishay.com/docs/30108/wsk2512.pdf','Vishay','5mohm1%1W fourterminal,1currentL2senseL3senseR4currentR; 7.5A37.5mV0.28125W; nominalINA226FS16.384A. Changes3.75m->5m: updatecalibrationbeforeuse. SameexactpartasUSB RSH4; thermal/peaks qualification required.')]:
 r,e=T['load'](f);s=next(a for _,a in e if a[0]=='symbol' and T['prop'](a,'Reference')[2]==ref)
 for k,v in [('Value',value),('Footprint',fp),('Datasheet',url)]:T['prop'](s,k)[2]=T['Quoted'](v)
 for k,v in [('Manufacturer',maker),('Manufacturer Part Number',mpn),('Selection Status','DESIGN SELECTED; calibration and physical/thermal qualification before commissioning'),('Procurement Specification',spec)]:hidden(s,k,v)
 if ref=='RSH1':
  fuse=next(a for _,a in e if a[0]=='symbol' and T['prop'](a,'Reference')[2]=='F1')
  hidden(fuse,'Manufacturer','Littelfuse');hidden(fuse,'Manufacturer Part Number','0498030.M');hidden(fuse,'Selection Status','30A provisional ELEMENT selected; mounting/holder and fusecoordination still unresolved')
 parts.append(T['emit'](f,r,e))
print('*** Begin Patch\n'+''.join(parts)+'*** End Patch')
