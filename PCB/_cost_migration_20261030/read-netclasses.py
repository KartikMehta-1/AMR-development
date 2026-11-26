import importlib.util,json,pathlib
b=pathlib.Path('PCB/_cost_migration_20261030')
s=importlib.util.spec_from_file_location('g','PCB/_direct_converter_integration_20261013/verify_integration.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
a,n=m.graph(b/'before.net');c,k=m.graph(b/'canonical-usb-idc.net')
print(json.dumps({'new_nets':{name:sorted(k[name]) for name in sorted(set(k)-set(n))},'retired_nets':sorted(set(n)-set(k))},indent=2))
j=json.loads((b/'netclasses-baseline.json').read_text());print(list(j));print(json.dumps(j,indent=1)[:1500])
