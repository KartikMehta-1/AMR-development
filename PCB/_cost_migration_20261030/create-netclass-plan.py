from pathlib import Path
import importlib.util,json,csv
base=Path('PCB/_cost_migration_20261030');s=importlib.util.spec_from_file_location('g','PCB/_direct_converter_integration_20261013/verify_integration.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
before,bn=m.graph(base/'before.net');after,an=m.graph(base/'canonical-final.net')
classes={c['name'] for c in json.loads((base/'netclasses-baseline.json').read_text())['netclasses']}
choice={
'ORIN_RAW_19V':('PWR_ORIN_OUT_UNSIZED','Raw boost output bank / rectifier / eFuse input; conservative power class, hot and startup rating HOLD'),
'ORIN_SW':('PWR_ORIN_IN_UNSIZED','High-current switched node, not logic; compact broad copper and actual neck-down review required'),
'ORIN_SENSE_HI':('PWR_ORIN_IN_UNSIZED','MOSFET-source / 8mohm sense-resistor power path; separate Kelvin sense pickup'),
'ORIN_GATE':('SWITCH_LOCAL_UNSIZED','Gate pulse loop;0.20mm existing class is UNSIZED placeholder, compact geometry and peak gate current must be reviewed'),
'ORIN_BIAS':('CONTROL_SIGNAL','Filtered IC bias supply; local capacitor placement and bias-current check remain'),
'ORIN_VCC':('SWITCH_LOCAL_UNSIZED','Local gate-driver supply/capacitor pulse loop; UNSIZED width is not routing approval'),
'USB_EN':('CONTROL_SIGNAL','Local enable divider only'),
'USB_MODE':('CONTROL_SIGNAL','Local MODE configuration only'),
'USB_SS':('CONTROL_SIGNAL','Local soft-start capacitor only'),
'USB_FB':('SENSE_ANALOG','Quiet Kelvin output feedback / feed-forward'),
}
for n in ('ORIN_COMP','ORIN_CS','ORIN_DVDT','ORIN_EF_OVP','ORIN_EF_PGTH','ORIN_EF_UVLO','ORIN_FB','ORIN_ILIM','ORIN_RT','ORIN_SS','ORIN_UVLO'):
 choice[n]=('SENSE_ANALOG','Quiet analog control / sense node; route away from switch and power loops')
anonymous={
'Net-(C63-Pad1)':('SWITCH_LOCAL_UNSIZED','USB bootstrap-capacitor /0R pulse loop; short local route, not long signal trace'),
'Net-(C80-Pad1)':('SENSE_ANALOG','Orin compensation R/C series midpoint'),
'Net-(MOD2-GATE)':('SWITCH_LOCAL_UNSIZED','Boost gate-driver output pulse loop, local/UNSIZED'),
'Net-(MOD3-BOOT)':('SWITCH_LOCAL_UNSIZED','USB bootstrap pulse loop, local/UNSIZED'),
'Net-(MOD3-SW)':('SWITCH_LOCAL_UNSIZED','HIGH CURRENT USB switch node:0.20mm is placeholder only. Full8A reserve/peak current requires short broad copper and explicit neck-down review before routing'),
'Net-(R115-Pad2)':('SENSE_ANALOG','Two-series-resistor OVP upper-leg midpoint'),
}
rows=[];nc=[]
for name in sorted(set(an)-set(bn)):
 if name.startswith('unconnected-'):
  nc.append(name);continue
 key=name.rsplit('/',1)[-1]
 selected=choice.get(key) or anonymous.get(name)
 assert selected,(name,'Missing deliberate classification')
 cls,why=selected;assert cls in classes,cls
 rows.append({'net_name':name,'netclass':cls,'reason':why,'status':'PROPOSED_NOT_APPLIED','pattern':name})
assert len(rows)==27,len(rows)
retired=sorted(set(bn)-set(an));newrefs=sorted(set(after)-set(before));removed=sorted(set(before)-set(after))
result={'status':'PLAN_ONLY_NOT_APPLIED','canonical_netlist':'canonical-final.net','existing_class_count':len(classes),'new_connected_net_count':len(rows),'assignments':rows,'new_intentional_NC_stay_Default':nc,'retired_net_patterns_review_only_do_not_prune_blindly':retired,'new_references':newrefs,'retired_references':removed,'board_transfer_notes':'Apply only after final native PCB update and clean save/close of editors/manager. Re-query actual saved board names before assigning patterns. Preserve all20class definitions and existing assignments; no global refresh or settings rewrite. SWITCH_LOCAL_UNSIZED0.20mm is an unqualified placeholder, especially MOD3-SW high-current power. Existing broad power-class widths are old conservative long-path screens, not forced IC pad neck widths.'}
(base/'final-netclass-plan.json').write_text(json.dumps(result,indent=2))
with (base/'final-netclass-plan.csv').open('w',newline='',encoding='utf-8-sig') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(json.dumps({'assignments':len(rows),'NC_not_routed':len(nc),'new_refs':len(newrefs),'retired_refs':removed,'old_refs':len(before),'new_refs_total':len(after),'net_count':len(an)}))
