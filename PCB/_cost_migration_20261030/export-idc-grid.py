from pathlib import Path
import json,importlib.util,csv
b=Path('PCB/_cost_migration_20261030');spec=importlib.util.spec_from_file_location('g','PCB/_direct_converter_integration_20261013/verify_integration.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
c,n=m.graph(b/'canonical-usb-idc.net')
rows=[]
for ref,count in [('J8',20),('J10',40)]:
 for p in range(1,count+1):
  found=[name for name,members in n.items() if (ref,str(p)) in members]
  assert len(found)==1,(ref,p,found)
  rows.append({'connector':ref,'logical_pin':p,'pcb_top_grid_column':(p-1)//2+1,'pcb_top_row':'upper/odd' if p%2 else 'lower/even','pcb_local_x_mm':(p-1)//2*2.54,'pcb_local_y_mm':0 if p%2 else 2.54,'net_name':found[0],'key_side':'bottom +Y','pin1_basis':'PROJECTDEFINED square PCB pad, not factory contact number','mating_face':'Mirror horizontally relative PCB TOP; verify actual harness cavity/ribbon by continuity','ribbon_wire_number':'UNASSIGNED until mating/IDC entry view verified'})
with (b/'J8-J10-project-contact-grid.csv').open('w',newline='',encoding='utf-8-sig') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(json.dumps({'matrix_rows':len(rows),'source':'canonical-usb-idc.net','physical_pin_numbers':'PROJECTDEFINED','harness_wire_mapping':'HOLD, intentionally not guessed'}))
