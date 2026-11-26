"""Build MCP requests from inspected coordinates; does not edit native sources."""
import json, runpy
from pathlib import Path
out=Path(__file__).resolve().parent
h=runpy.run_path(str(out.parent/'_readability_cleanup_20261008/layout_tools.py'))
ops=[]; sheet='06_regulators_logic.kicad_sch'
def call(name,args): ops.append({'name':name,'sheet':sheet,'args':args})
def label(name,old,angle,new=None):
    call('delete_schematic_net_label',{'netName':name,'position':dict(zip(['x','y'],old))})
    call('add_schematic_net_label',{'netName':name,'position':new or old,'orientation':angle})
def wire(a,b): call('add_schematic_wire',{'waypoints':[a,b],'snapToPins':False})
def fields(ref,positions):
    call('edit_schematic_component',{'reference':ref,'fieldPositions':{name:{'x':x,'y':y,'angle':angle,'justify':'left'} for name,x,y,angle in positions}})
label('PACK_NEG',[200.66,92.71],180)
label('PACK_NEG',[44.45,160.02],180)
label('PACK_NEG',[113.03,167.64],180)
label('PACK_NEG',[113.03,173.99],270)
label('PACK_NEG',[156.21,172.72],180)
wire([140.97,172.72],[142.24,172.72])
label('USB_5V',[142.24,172.72],180,[140.97,172.72])
label('PACK_NEG',[127,135.89],180)
fields('MOD1',[('Reference',58.42,157.48,0),('Value',58.42,160.02,0)])
fields('MOD2',[('Reference',124.46,165.1,0),('Value',124.46,167.64,0)])
fields('MOD3',[('Reference',170.18,170.18,0),('Value',170.18,172.72,0)])
fields('RSH3',[('Reference',93.98,160.02,0),('Value',93.98,162.56,0)])
call('get_schematic_view_region',{'x1':15,'y1':145,'x2':230,'y2':211,'width':2000,'height':750})
ops[-1]['image']='after-06-modules.png'
sheet='07_connectors.kicad_sch'
_,entries=h['load'](sheet); c=h['child']; p=h['prop']; libs=h['libraries'](entries)
syms={p(a,'Reference')[2]:a for _,a in entries if a[0]=='symbol'}
for r,q in [('R50','Q7'),('R52','Q8'),('R54','Q9'),('R56','Q10'),('R58','Q11'),('R60','Q12')]:
    # Join the existing label-ended stubs, not overlapping duplicate wire segments.
    rp=h['pins'](syms[r],libs)['2'][0]; qp=h['pins'](syms[q],libs)['1'][0]
    a=[round(rp[0]+5.08,5),rp[1]]; b=[round(qp[0]-5.08,5),qp[1]]
    wire(a,b)
    # Keep one base-net label for the pull-down resistor's named connection.
    matching=[n for _,n in entries if n[0]=='label' and tuple(map(float,c(n,'at')[1:3]))==tuple(b)]
    if len(matching)!=1: raise ValueError((r,q,b,matching))
    call('delete_schematic_net_label',{'netName':matching[0][1],'position':dict(zip(['x','y'],b))})
call('run_erc',{})
ops[-1]['sheet']='AMR_Power_Safety_A.kicad_sch'
call('get_schematic_view_region',{'x1':254,'y1':15,'x2':402,'y2':175,'width':1500,'height':1700})
ops[-1]['image']='after-07-drivers.png'
(out/'targeted-second.json').write_text(json.dumps({'id':'targeted-second','operations':ops},indent=2),encoding='utf8')
print(f'Prepared {len(ops)} MCP calls; native files unchanged by planner')
