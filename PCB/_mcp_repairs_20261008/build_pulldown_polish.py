"""Prepare final return-label placement and explicit MCP junction refresh."""
import json
from pathlib import Path
out=Path(__file__).resolve().parent
targets=json.loads((out/'pulldowns-targets.json').read_text())
ops=[]; sheet='07_connectors.kicad_sch'
def call(name,args): ops.append({'name':name,'sheet':sheet,'args':args})
# An unchanged position invokes the repaired MCP sync without dragging anything.
call('move_schematic_component', {'reference':'R51','position':dict(zip(('x','y'),targets['R51']['position'])),'preserveWires':False})
for ref,t in targets.items():
    call('delete_schematic_net_label', {'netName':'PACK_NEG','position':dict(zip(('x','y'),t['ground']))})
    call('add_schematic_net_label', {'netName':'PACK_NEG','position':[t['branch'][0],t['ground'][1]],'orientation':180})
for name,bounds,size in [
    ('pulldowns-upper.png',(242,15,351,82),(1800,1100)),
    ('pulldowns-middle.png',(242,76,403,142),(2200,1000)),
    ('pulldowns-lower.png',(242,137,403,181),(2200,750)),
    ('pulldowns-opto.png',(230,212,355,263),(2100,850)),
]:
    call('get_schematic_view_region',dict(zip(('x1','y1','x2','y2','width','height'),(*bounds,*size))))
    ops[-1]['image']=name.replace('.png','-final.png')
call('get_schematic_view',{'width':5000,'height':3500}); ops[-1]['image']='pulldowns-sheet07-final.png'
call('export_schematic_pdf',{'outputPath':str(out/'pulldowns-final.pdf')}); ops[-1]['sheet']='AMR_Power_Safety_A.kicad_sch'
(out/'pulldowns-polish.json').write_text(json.dumps({'id':'pulldowns-polish','operations':ops},indent=2))
