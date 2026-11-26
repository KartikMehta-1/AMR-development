import importlib.util,pathlib,json
b=pathlib.Path('PCB/_cost_migration_20261030');s=importlib.util.spec_from_file_location('g','PCB/_direct_converter_integration_20261013/verify_integration.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
_,old=m.graph(b/'before.net');_,new=m.graph(b/'candidate-orin-final.net')
print(json.dumps({k:sorted(v) for k,v in new.items() if k not in old},indent=1))
