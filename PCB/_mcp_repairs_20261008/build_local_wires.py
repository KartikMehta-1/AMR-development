"""Prepare explicit MCP edits; never writes native schematic sources."""
import json, runpy
from pathlib import Path
out=Path(__file__).resolve().parent
h=runpy.run_path(str(out.parent/'_readability_cleanup_20261008/layout_tools.py'))
c,p=h['child'],h['prop']
ops=[]
sheet='07_connectors.kicad_sch'
_,entries=h['load'](sheet)
def pt(x,y): return [round(x,5),round(y,5)]
def obj(q): return dict(zip(('x','y'),q))
def call(name,args): ops.append({'name':name,'sheet':sheet,'args':args})
def wire(*qs):
    assert all(a!=b and (a[0]==b[0] or a[1]==b[1]) for a,b in zip(qs,qs[1:]))
    call('add_schematic_wire',{'waypoints':list(qs),'snapToPins':False})
def lab(name,q,angle=0): call('add_schematic_net_label',{'netName':name,'position':q,'orientation':angle})
def delete(a):
    if a[0]=='label': call('delete_schematic_net_label',{'netName':a[1],'position':obj(list(map(float,c(a,'at')[1:3])))})
    elif a[0]=='wire':
        qs=[list(map(float,q[1:])) for q in c(a,'pts')[1:]]
        call('delete_schematic_wire',{'start':obj(qs[0]),'end':obj(qs[1])})
def relocate(ref,x,y,angle=None):
    if angle is not None: call('rotate_schematic_component',{'reference':ref,'angle':angle})
    call('move_schematic_component',{'reference':ref,'position':{'x':x,'y':y},'preserveWires':False})
def fields(ref,x,y,angle=0,justify='left',gap=3.175):
    call('edit_schematic_component',{'reference':ref,'fieldPositions':{
        'Reference':{'x':x,'y':y,'angle':angle,'justify':justify},
        'Value':{'x':x,'y':round(y+gap,5),'angle':angle,'justify':justify}}})

# Detach only the lower auxiliary block; keep notes, ports and connector wiring.
for _,a in entries:
    if a[0]=='wire' and all(float(q[2])>=185 and float(q[1])<=425 for q in c(a,'pts')[1:]): delete(a)
    elif a[0]=='label' and float(c(a,'at')[2])>=185 and float(c(a,'at')[1])<=425: delete(a)

# Q13: remove its three stubs and both remote resistor islands.
syms={p(a,'Reference')[2]:a for _,a in entries if a[0]=='symbol'}
libs=h['libraries'](entries)
oldpins=[xy for ref in ['Q13','R71','R74'] for xy,_ in h['pins'](syms[ref],libs).values()]
old_wires=[a for _,a in entries if a[0]=='wire' and any(tuple(map(float,q[1:])) in oldpins for q in c(a,'pts')[1:])]
anchors={tuple(map(float,q[1:])) for a in old_wires for q in c(a,'pts')[1:]}
for a in old_wires: delete(a)
for _,a in entries:
    if a[0]=='label' and tuple(map(float,c(a,'at')[1:3])) in anchors: delete(a)
relocate('R71',345.44,154.94)
fields('R71',345.44,147.32,90,'right')
relocate('R74',356.87,165.1,0)
fields('R74',353.06,162.56,0,'right')
wire([341.63,154.94],[336.55,154.94],[336.55,180.34])
lab('AUX_HEALTHY_NODE',[336.55,180.34],180)
wire([349.25,154.94],[356.87,154.94],[361.95,154.94])
lab('CLEAR_INVALID_BASE',[349.25,154.94],90)
wire([356.87,154.94],[356.87,161.29])
wire([356.87,168.91],[356.87,172.72],[369.57,172.72],[369.57,162.56])
lab('PACK_NEG',[369.57,172.72])
wire([369.57,147.32],[369.57,140.97])
lab('INVALID_LED_BASE',[369.57,140.97])

# Reference ladder and input filter. Comparator pin ordering requires clear,
# undotted crossovers; only true branches receive junctions from MCP.
for r in ['R65','R66','R67']:
    y=float(c(syms[r],'at')[2]); fields(r,105.41,y-2.54,0,'right')
wire([110.49,195.58],[110.49,190.5]); lab('LOGIC_3V3',[110.49,190.5])
wire([110.49,203.2],[110.49,209.55],[110.49,215.9])
wire([110.49,223.52],[110.49,229.87],[110.49,236.22])
wire([110.49,243.84],[110.49,254]); lab('PACK_NEG',[110.49,254])
relocate('U10',170.18,243.84)
fields('U10',177.8,228.6)
wire([110.49,209.55],[137.16,209.55],[137.16,246.38],[157.48,246.38])
lab('AUX_REF_HI',[120.65,209.55])
wire([110.49,229.87],[144.78,229.87],[144.78,238.76],[157.48,238.76])
lab('AUX_REF_LO',[115.57,229.87])
wire([40.64,214.63],[35.56,214.63]); lab('LOGIC_3V3',[35.56,214.63],180)
wire([48.26,214.63],[71.12,214.63]); lab('ESTOP_AUX_LOOP',[50.8,214.63])
wire([78.74,214.63],[85.09,214.63],[151.13,214.63],[151.13,241.3],[151.13,248.92],[157.48,248.92])
lab('ESTOP_AUX_FILTER',[90.17,214.63])
wire([151.13,241.3],[157.48,241.3])
relocate('C33',60.96,248.92)
fields('C33',55.88,246.38,0,'right')
wire([85.09,214.63],[85.09,228.6],[60.96,228.6],[60.96,245.11])
wire([60.96,252.73],[60.96,260.35]); lab('PACK_NEG',[60.96,260.35])
wire([170.18,254],[170.18,259.08]); lab('PACK_NEG',[170.18,259.08])

# U10 bypass sits beside its supply, visibly linked to it.
relocate('C34',193.04,219.71)
fields('C34',198.12,217.17)
wire([170.18,233.68],[170.18,210.82],[193.04,210.82],[193.04,215.9])
lab('LOGIC_3V3',[170.18,210.82],90)
wire([193.04,223.52],[193.04,227.33]); lab('PACK_NEG',[193.04,227.33])

# Shared comparator / supervisor output and its pull-up.
wire([182.88,238.76],[190.5,238.76],[190.5,248.92],[182.88,248.92])
wire([190.5,248.92],[248.92,248.92],[265.43,248.92])
lab('AUX_HEALTHY_NODE',[195.58,248.92])
relocate('R68',248.92,224.79,0); fields('R68',254,222.25)
wire([248.92,220.98],[248.92,215.9]); lab('LOGIC_3V3',[248.92,215.9])
wire([248.92,228.6],[248.92,248.92])
relocate('U11',228.6,266.7); fields('U11',238.76,274.32)
wire([238.76,266.7],[248.92,266.7],[248.92,248.92])
wire([228.6,259.08],[228.6,254],[207.01,254],[207.01,262.89])
lab('LOGIC_3V3',[228.6,254],180)
relocate('C35',207.01,266.7); fields('C35',201.93,264.16,0,'right')
wire([207.01,270.51],[207.01,279.4],[228.6,279.4],[228.6,274.32])
lab('PACK_NEG',[228.6,279.4],180)

# Optocoupler driver and receiver, with the PCB-B bias kept distinct.
relocate('R60',269.24,248.92); fields('R60',269.24,241.3,90,'right')
relocate('Q12',298.45,248.92); fields('Q12',308.61,252.73)
relocate('R73',285.75,261.62); fields('R73',281.94,259.08,0,'right')
wire([273.05,248.92],[285.75,248.92],[290.83,248.92])
lab('OPTO_DRIVER_GATE',[285.75,248.92],90)
wire([285.75,248.92],[285.75,257.81])
wire([285.75,265.43],[285.75,269.24],[298.45,269.24],[298.45,256.54])
lab('PACK_NEG',[298.45,269.24])
relocate('R69',325.12,214.63); fields('R69',325.12,207.01,90,'right')
wire([321.31,214.63],[316.23,214.63]); lab('LOGIC_3V3',[316.23,214.63],180)
relocate('U12',350.52,237.49); fields('U12',358.14,207.01)
wire([328.93,214.63],[332.74,214.63],[332.74,234.95],[340.36,234.95])
lab('OPTO_ANODE',[332.74,227.33],90)
wire([340.36,240.03],[320.04,240.03],[320.04,241.3],[298.45,241.3])
lab('OPTO_CATHODE',[304.8,241.3])
wire([360.68,234.95],[365.76,234.95],[365.76,224.79])
lab('B_LOCAL3V3_RX_BIAS',[365.76,224.79])
relocate('R70',391.16,254,0); fields('R70',396.24,251.46)
wire([360.68,240.03],[391.16,240.03],[391.16,250.19])
lab('ESTOP_STATUS_N',[391.16,240.03])
wire([391.16,257.81],[391.16,265.43]); lab('PACK_NEG',[391.16,265.43])

# Sheet 06: converter beside eFuse, direct USB supply and enable pull-down.
sheet='06_regulators_logic.kicad_sch'
_,entries=h['load'](sheet)
for _,a in entries:
    if a[0]=='wire' and all(float(q[2])>160 and float(q[1])>130 for q in c(a,'pts')[1:]): delete(a)
    elif a[0]=='label' and float(c(a,'at')[2])>160 and float(c(a,'at')[1])>130: delete(a)
relocate('MOD3',180.34,62.23,180); fields('MOD3',170.18,58.42,180,'right')
call('move_schematic_net_label',{'netName':'USB_AUX_FUSED_POS','labelType':'hierarchical_label','currentPosition':{'x':156.21,'y':167.64},'newPosition':{'x':193.04,'y':69.85}})
wire([185.42,64.77],[193.04,64.77],[193.04,69.85])
wire([185.42,57.15],[198.12,57.15],[198.12,62.23],[185.42,62.23])
wire([198.12,62.23],[198.12,76.2]); lab('PACK_NEG',[198.12,76.2])
relocate('TP14',213.36,69.85,0); fields('TP14',217.17,66.04)
wire([185.42,59.69],[213.36,59.69],[213.36,69.85],[213.36,85.09])
delete_label=lambda name,q: call('delete_schematic_net_label',{'netName':name,'position':obj(q)})
delete_label('USB_HUB_EN_UVLO',[232.41,144.78])
delete_label('USB_HUB_EN_UVLO',[208.28,100.33])
wire([232.41,144.78],[232.41,147.32],[198.12,147.32],[198.12,100.33])
lab('USB_HUB_EN_UVLO',[198.12,139.7],90)
delete_label('PACK_NEG',[200.66,92.71])
wire([200.66,92.71],[200.66,96.52]); lab('PACK_NEG',[200.66,96.52],180)
for s,image,bounds in [
    ('07_connectors.kicad_sch','local-wires-q13.png',(320,120,425,185)),
    ('07_connectors.kicad_sch','local-wires-aux.png',(20,185,445,295)),
    ('06_regulators_logic.kicad_sch','local-wires-usb.png',(165,45,295,160)),
]:
    sheet=s
    call('get_schematic_view_region',dict(zip(('x1','y1','x2','y2','width','height'),(*bounds,2600,1600))))
    ops[-1]['image']=image
(out/'local-wires-plan.json').write_text(json.dumps({'id':'local-wires-plan','operations':ops},indent=2))
print('Prepared',len(ops),'scoped MCP operations.')
