"""Read-only export and saved-board comparison; writes reports only."""
import csv, importlib.util, json
from pathlib import Path

HERE=Path(__file__).resolve().parent
PCB=HERE.parent
def module(name,path):
    s=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
g=module('net_graph',PCB/'_direct_converter_integration_20261013/verify_integration.py')
b=module('board_reader',PCB/'_cost_migration_20261030/audit-board-preservation.py')
rows=list(csv.DictReader((HERE/'schematic-bom.csv').open(encoding='utf-8-sig')))
byref={r['Reference']:r for r in rows}
board=PCB/'AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb'
tree=b.parse(board)
footprints={b.ref(fp):fp for fp in b.nodes(tree,'footprint')}
def prop(fp,name):
    for n in b.nodes(fp,'property'):
        if n[1]==name:return n[2]
    for n in b.nodes(fp,'fp_text'):
        if n[1]==name.lower():return n[2]
    return ''
assigned={r['Reference'] for r in rows if r['Footprint'].strip()}
report={
 'source':'CLI-exported saved schematic BOM/netlist and saved PCB; live inventory IPC returned AS_UNHANDLED',
 'schematic_rows':len(rows),'assigned_footprint_references':len(assigned),
 'blank_footprints':[{k:r[k] for k in ('Reference','Value','DNP')} for r in rows if not r['Footprint'].strip()],
 'saved_board_footprints':len(footprints),
 'missing_on_saved_board':sorted(assigned-set(footprints)),
 'board_only_references':sorted(set(footprints)-set(byref)),
 'footprint_id_mismatches':[
   {'reference':r,'schematic':byref[r]['Footprint'],'saved_board':footprints[r][1]}
   for r in sorted(assigned&set(footprints)) if byref[r]['Footprint']!=footprints[r][1]],
 'value_mismatches':[
   {'reference':r,'schematic':byref[r]['Value'],'saved_board':prop(footprints[r],'Value')}
   for r in sorted(assigned&set(footprints)) if byref[r]['Value']!=prop(footprints[r],'Value')],
 'missing_mpn_populated':[{k:r[k] for k in ('Reference','Value','Footprint')} for r in rows
    if not r['DNP'].strip() and not (r['MPN'].strip() or r['Manufacturer Part Number'].strip())],
 'conflicting_mpn_fields':[{k:r[k] for k in ('Reference','MPN','Manufacturer Part Number')} for r in rows
    if r['MPN'].strip() and r['Manufacturer Part Number'].strip() and r['MPN'].strip()!=r['Manufacturer Part Number'].strip()],
 'unique_footprints':sorted({r['Footprint'] for r in rows if r['Footprint']})
}
(HERE/'inventory-audit.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
