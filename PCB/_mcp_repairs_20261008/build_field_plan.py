"""Explicit field and label moves; all native changes go through MCP."""
import json
from pathlib import Path
out=Path(__file__).resolve().parent; ops=[]
def fields(sheet,ref,spec):
    ops.append({'name':'edit_schematic_component','sheet':sheet+'.kicad_sch','args':{'reference':ref,'fieldPositions':{k:{'x':x,'y':y,'angle':a,'justify':j} for k,x,y,a,j in spec}}})
fields('01_pack_entry','R1',[('Reference',35.56,117.475,90,'center'),('Value',35.56,120.015,90,'center')])
for ref,x,y in [('C5',43.18,86.995),('C6',38.1,177.8),('C26',165.1,69.85),('C27',152.4,170.18)]:
    fields('05_current_monitoring',ref,[('Value',x,y,0,'left')])
fields('05_current_monitoring','TP1',[('Reference',132.08,76.2,0,'left'),('Value',132.08,78.74,0,'left')])
fields('05_current_monitoring','R26',[('Value',114.3,91.44,0,'left')])
fields('05_current_monitoring','U8',[('Reference',211.6933,162.56,0,'left'),('Value',211.6933,165.1,0,'left')])
for ref,y in [('R24',104.14),('R25',111.76)]:
    fields('05_current_monitoring',ref,[('Reference',147.32,y,0,'left'),('Value',147.32,y+2.54,0,'left')])
fields('06_regulators_logic','RSH3',[('Reference',96.52,160.02,90,'center'),('Value',96.52,162.56,90,'center')])
fields('06_regulators_logic','MOD2',[('Reference',124.46,160.02,0,'left'),('Value',124.46,162.56,0,'left')])
for name,x,y in [('USB_5V',176.53,82.55),('PACK_NEG',176.53,91.44),('USB_5V',176.53,105.41),('PACK_NEG',176.53,114.3)]:
    ops.extend([{'name':'delete_schematic_net_label','sheet':'06_regulators_logic.kicad_sch','args':{'netName':name,'position':{'x':x,'y':y}}},{'name':'add_schematic_net_label','sheet':'06_regulators_logic.kicad_sch','args':{'netName':name,'position':[x,y],'orientation':180}}])
fields('07_connectors','R66',[('Value',115.57,222.25,0,'left')])
fields('07_connectors','Q12',[('Value',299.72,239,0,'left')])
for sheet,name,box in [
('01_pack_entry','after-01-gate',[20,106,95,144]),
('05_current_monitoring','after-05-upper',[25,12,262,119]),
('05_current_monitoring','after-05-lower',[25,110,262,191]),
('06_regulators_logic','after-06-modules-2',[15,145,230,211]),
('07_connectors','after-07-aux',[15,170,410,275])]:
    x1,y1,x2,y2=box
    ops.append({'name':'get_schematic_view_region','sheet':sheet+'.kicad_sch','args':{'x1':x1,'y1':y1,'x2':x2,'y2':y2,'width':2000,'height':1000},'image':name+'.png'})
(out/'field-repairs.json').write_text(json.dumps({'id':'field-repairs','operations':ops},indent=2),encoding='utf8')
print(f'Prepared {len(ops)} MCP calls')
