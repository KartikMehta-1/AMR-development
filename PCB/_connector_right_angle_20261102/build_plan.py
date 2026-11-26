from pathlib import Path
import json,shutil,csv,importlib.util
HERE=Path(__file__).resolve().parent;ROOT=HERE.parent.parent
MAIN=ROOT/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
manifest=json.loads((HERE/'models/model-mapping.json').read_text())
plans=[]
for ref,count in [('J8',20),('J10',40)]:
    asset=next(m for m in manifest['models'] if m['ref']==ref and m['key_variant']=='TOP')
    for dst in (MAIN,HERE/'working-copy'):
        shutil.copy2(HERE/'models'/asset['file'],dst/'3dmodels'/asset['file'])
    span=(count//2-1)*2.54;end=round(span+5.07,2)
    name=f'Connfly_DS1013_{count}RSIB_B_0_ProjectGrid_Horizontal'
    pads=[{'number':str(i),'x':round(((i-1)//2)*2.54,2),'y':0 if i%2 else 2.54,
           'width':1.7,'height':1.7,'shape':'rect' if i==1 else 'circle','type':'thru_hole','drill':1.02,'layers':['*.Cu','*.Mask']} for i in range(1,count+1)]
    model={'path':'${KIPRJMOD}/3dmodels/'+asset['file'],'offset':{'x':0,'y':0,'z':0},'rotate':{'x':0,'y':0,'z':0},'scale':{'x':1,'y':1,'z':1}}
    desc=f'CONNFLY DS1013-{count}RSIB-B-0 R/A RevG2018; project top grid oddY0/evenY2.54 +X pitch2.54, 1.02mm drill. Mates LOCAL -Y; KEYTOP visualization photo-supported20/inferred40, provisional. Body X-5.07..{end},Y-10.94..-2.14,Z0..9.1. Factory/harness numbering, seating, current/drop and cable clearance require physical verification.'
    fp=MAIN/'AMR_CostMigration.pretty'/f'{name}.kicad_mod'
    create={'name':name,'output':str(fp),'package_type':'through_hole','pads':pads,'description':desc,'model':model}
    def rect(x1,y1,x2,y2,w):return {'type':'rect','start':{'x':x1,'y':y1},'end':{'x':x2,'y':y2},'stroke_width_mm':w,'fill':'none'}
    fab=[rect(-5.07,-10.94,end,-2.14,0.1)]
    for p in pads:
        fab.append({'type':'line','start':{'x':p['x'],'y':p['y']},'end':{'x':p['x'],'y':-2.14},'stroke_width_mm':0.1})
    layers={
        'F.Fab':fab,
        'F.CrtYd':[rect(-5.72,-11.59,round(end+0.65,2),4.04,0.05)],
        'F.SilkS':[rect(-1.2,-1.3,round(span+1.2,2),3.84,0.12),{'type':'poly','points':[{'x':-2.6,'y':0},{'x':-3.6,'y':-0.6},{'x':-3.6,'y':0.6}],'fill':'solid','stroke_width_mm':0.12}]
    }
    assembly='PROJECTDEFINED PCB TOP: pad1(0,0), pad2(0,2.54); odd/even pairs +X pitch2.54. Mating axis LOCAL -Y (global +Y at180deg); near row odd, far row even. KEYTOP provisional visualization supported20-photo/inferred40. DS1016 socket/key/ribbon mapping and current/drop/fit verify physically; not factory-number or plug-and-play claim.'
    fields={'MPN':f'DS1013-{count}RSIB-B-0','Manufacturer Part Number':f'DS1013-{count}RSIB-B-0','Assembly Note':assembly,'Selection Status':'Prototype R/A maker geometry with preserved PROJECTDEFINED pin grid; KEYTOP visual provisional; harness continuity, key/seating, current and cable clearance HOLD'}
    plans.append({'reference':ref,'count':count,'fpid':'AMR_CostMigration:'+name,'create':create,'graphics':layers,'models':[model],'fields':fields})
(HERE/'footprint-plan.json').write_text(json.dumps(plans,indent=2)+'\n')
spec=importlib.util.spec_from_file_location('g',ROOT/'PCB/_direct_converter_integration_20261013/verify_integration.py');g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
components,nets=g.graph(HERE/'before.net');rows=[]
for p in plans:
    for pad in p['create']['pads']:
        pin=pad['number'];ref=p['reference']
        rows.append({'reference':ref,'project_pin':pin,'x_mm':pad['x'],'y_mm':pad['y'],'drill_mm':1.02,'net':g.pin_net(nets,ref,pin),'mating_axis':'LOCAL -Y','factory_pin_number':'NOT CLAIMED','ribbon_wire':'VERIFY PHYSICALLY'})
with (HERE/'contact-grid.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(json.dumps({'plans':len(plans),'contacts':len(rows),'models_copied':2,'native_files_written':0}))
