"""Emit source-only diode selection patch; never write native files."""
import copy, runpy
from pathlib import Path
REPO=Path(__file__).resolve().parents[2]
T=runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
r,e=T['load']('06_regulators_logic.kicad_sch')
s=next(a for _,a in e if a[0]=='symbol' and T['prop'](a,'Reference')[2]=='D10')
T['prop'](s,'Value')[2]=T['Quoted']('SB560 5A 60V CATCH DIODE')
T['prop'](s,'Datasheet')[2]=T['Quoted']('https://www.vishay.com/docs/88721/sb520.pdf')
for k,v in {
 'Manufacturer':'Vishay',
 'Manufacturer Part Number':'SB560-E3/54',
 'Selection Status':'DESIGN SELECTED; replaces provisional30V1N5824; thermal/switching qualification still required',
 'Procurement Specification':'60V5A Schottky DO201AD; maxVf0.65V at5A pulse; leads1.22-1.32mm/body4.8-5.3mm dia,length7.2-9.5mm; P15.24 drill1.6 nominal; cathodepad1 toLM2596_SW/anodepad2 PACK_NEG',
 'Assembly Note':'Banded cathodepad1; keep hot-loop short. Manufacturer5A/thermal data use9.5mm lead length; horizontalPCB mount requires separate loss/temperature qualification. Diode60V rating does not qualify LM2596/capacitors/TVS bus.'
}.items():
 p=next((x for x in T['children'](s,'property') if x[1]==k),None)
 if p is None:p=copy.deepcopy(T['prop'](s,'Footprint'));p[1]=T['Quoted'](k);s.append(p)
 p[2]=T['Quoted'](v)
print('*** Begin Patch\n'+T['emit']('06_regulators_logic.kicad_sch',r,e)+'*** End Patch')
