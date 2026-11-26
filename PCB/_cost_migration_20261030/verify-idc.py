import importlib.util,json,pathlib
base=pathlib.Path('PCB/_cost_migration_20261030')
s=importlib.util.spec_from_file_location('graph','PCB/_direct_converter_integration_20261013/verify_integration.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
a,an=m.graph(base/'canonical-usb.net');b,bn=m.graph(base/'canonical-usb-idc.net')
assert an==bn,'IDC net graph changed'
assert set(a)==set(b)
for r in ('J8','J10'):
  for k in ('libsource','tstamps','sheetpath','value'):
    assert m.one(a[r],k)==m.one(b[r],k),(r,k)
o={'status':'PASS','all_net_memberships_identical':True,'all_references_identical':True,'J8_J10_symbol_uuids_values_and_ports_preserved':True,'components':len(b),'nets':len(bn),'new_harness_contract':'PROJECTDEFINED TOP pin1 square upperleft; key bottom+y; odd/even horizontal continuation; matingface mirror and IDC wire continuity pending'}
(base/'idc-graph-review.json').write_text(json.dumps(o,indent=2))
print(json.dumps(o))
