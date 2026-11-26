"""Emit additional known-package assignments; never overwrite native files."""
import runpy,copy
from pathlib import Path
REPO=Path(__file__).resolve().parents[2]
T=runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
def hidden(s,key,val):
 p=next((p for p in T['children'](s,'property') if p[1]==key),None)
 if p is None:p=copy.deepcopy(T['prop'](s,'Footprint'));p[1]=T['Quoted'](key);s.append(p)
 p[2]=T['Quoted'](val)
def assign(s,mpn,fp,ds=None):
 hidden(s,'Manufacturer Part Number',mpn);T['prop'](s,'Footprint')[2]=T['Quoted'](fp)
 hidden(s,'Selection Status','DESIGN SELECTED; physical/thermal qualification before release')
 if ds:T['prop'](s,'Datasheet')[2]=T['Quoted'](ds)
parts=[]
for file in ['01_pack_entry','02_branch_fuses','03_drive_safety','04_arm_safety','06_regulators_logic']:
 r,e=T['load'](file+'.kicad_sch')
 for _,s in e:
  if s[0]!='symbol':continue
  ref=str(T['prop'](s,'Reference')[2])
  if ref in ['F2','F3','F4','F5','F6','F7','F8','F9']:
   fuse={'F2':'ATM-1','F3':'ATM-15','F4':'ATM-7-1/2','F5':'ATM-7-1/2','F6':'ATM-15','F7':'ATM-3','F8':'ATM-5','F9':'ATM-2'}[ref]
   assign(s,fuse,'Fuse:Fuseholder_Blade_Mini_Keystone_3568','https://www.eaton.com/content/dam/eaton/products/electrical-circuit-protection/fuses/data-sheets/bus-ele-ds-2048-atm-series.pdf')
   hidden(s,'Manufacturer','Eaton Bussmann');hidden(s,'Holder Manufacturer Part Number','Keystone 3568 (black)');hidden(s,'Holder Quantity','1 per fuse')
   hidden(s,'Assembly Note','Fuse symbol represents fuse + holder assembly; BOM must order BOTH. Holder duplicate pads1/1 and2/2 are common clips. 30A holder catalog rating not assembled-board capacity; fuse/derating/coordination remains provisional.')
  if ref=='D2':
   assign(s,'SMCJ18CA','Diode_SMD:D_SMC','https://www.littelfuse.com/assetdocs/tvs-diodes-smcj-datasheet?assetguid=9859b0d4-fdfa-44f8-af68-7d1f0a0b25a6');hidden(s,'Manufacturer','Littelfuse')
  if ref=='J1':
   assign(s,'XT60PW-M','Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal');hidden(s,'Manufacturer','AMASS');hidden(s,'Assembly Note','Unenergized PCB male input mates insulated female battery harness by design convention; verify actual battery sex/polarity and footprint numbering before connection, use adapter if necessary. Positivepin1/returnpin2 must match housing mark.')
  if ref in ['K3','K5']:assign(s,'ACP331','AMR_Power:Panasonic_CP1a_ACP331_DRAFT');hidden(s,'Footprint Status','Nominal manufacturer pin locations mirrored bottom->top; draft drill/courtyard copper/process requires physical review')
  if ref=='L4':
   assign(s,'SRP1265A-330M','AMR_Power:L_Bourns_SRP1265A','https://www.bourns.com/docs/Product-Datasheets/SRP1265A.pdf');hidden(s,'Manufacturer','Bourns');T['prop'](s,'Value')[2]=T['Quoted']('33uH SRP1265A-330M')
  if ref=='C14':
   assign(s,'UPW1C221MPD','Capacitor_THT:CP_Radial_D8.0mm_P3.50mm','https://www.nichicon.co.jp/english/series_items/catalog_pdf/e-upw.pdf');hidden(s,'Manufacturer','Nichicon');hidden(s,'Procurement Specification','220uF16V +/-20%,8x11.5mm,pitch3.5mm,impedance max0.117ohm20C100kHz,ripple555mA105C100kHz; LM2596 ESR/load stability still to qualify')
  if ref in ['C16','C17']:
   T['prop'](s,'Value')[2]=T['Quoted']('4.7uF 25V X7R');hidden(s,'Procurement Specification','4.7uF25V X7R +/-10% 1206; effectivecapacitance>=1uF at input5V/output3.3V overtemp/tolerance; sample/model qualification required')
 parts.append(T['emit'](file+'.kicad_sch',r,e))
candidate=REPO/'PCB/_physical_maps_20261009/Candidates_REVIEW_ONLY.pretty/Panasonic_CP1a_ACP331_REVIEW_ONLY.kicad_mod'
content=candidate.read_text(encoding='utf-8').replace('Panasonic_CP1a_ACP331_REVIEW_ONLY','Panasonic_CP1a_ACP331_DRAFT')
parts.append('*** Add File: '+(T['PROJECT']/'AMR_Power.pretty/Panasonic_CP1a_ACP331_DRAFT.kicad_mod').as_posix()+'\n'+'\n'.join('+'+x for x in content.splitlines())+'\n')
print('*** Begin Patch\n'+''.join(parts)+'*** End Patch')
