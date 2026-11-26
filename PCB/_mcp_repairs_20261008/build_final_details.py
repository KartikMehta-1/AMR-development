import json
from pathlib import Path
out=Path(__file__).resolve().parent; ops=[]
def call(sheet,name,args): ops.append({'sheet':sheet+'.kicad_sch','name':name,'args':args})
def fields(ref,x,y,a=0):
    call('06_regulators_logic','edit_schematic_component',{'reference':ref,'fieldPositions':{'Reference':{'x':x,'y':y-2.54,'angle':a,'justify':'left'},'Value':{'x':x,'y':y,'angle':a,'justify':'left'}}})
fields('C13',66.04,50.8); fields('C12',66.04,55.88)
fields('L4',140.97,50.8); fields('C15',140.97,55.88)
fields('C16',20.32,97.79); fields('C17',20.32,105.41)
fields('C19',62.23,113.03); fields('C18',203.2,50.8)
call('06_regulators_logic','edit_schematic_component',{'reference':'D10','fieldPositions':{'Value':{'x':100.33,'y':60.96,'angle':90,'justify':'left'}}})
call('03_drive_safety','delete_schematic_wire',{'start':{'x':212.09,'y':88.9},'end':{'x':212.09,'y':143.51}})
call('03_drive_safety','add_schematic_wire',{'waypoints':[[212.09,88.9],[203.2,88.9],[203.2,140.97],[212.09,140.97],[212.09,143.51]],'snapToPins':False})
call('07_connectors','add_schematic_wire',{'waypoints':[[48.26,214.63],[66.04,214.63]],'snapToPins':False})
call('07_connectors','delete_schematic_net_label',{'netName':'ESTOP_AUX_LOOP','position':{'x':66.04,'y':214.63}})
for sheet,name,box in [('06_regulators_logic','after-06-buck',[55,10,265,65]),('06_regulators_logic','after-06-ldo',[10,58,170,140]),('03_drive_safety','after-03-divider',[175,50,291,154]),('07_connectors','after-07-aux-2',[15,170,410,275])]:
    x1,y1,x2,y2=box
    call(sheet,'get_schematic_view_region',{'x1':x1,'y1':y1,'x2':x2,'y2':y2,'width':2000,'height':1100})
    ops[-1]['image']=name+'.png'
call('AMR_Power_Safety_A','run_erc',{})
(out/'final-details.json').write_text(json.dumps({'id':'final-details','operations':ops},indent=2),encoding='utf8')
print(f'Prepared {len(ops)} MCP calls')
