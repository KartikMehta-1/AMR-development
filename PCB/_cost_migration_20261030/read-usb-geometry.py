from pathlib import Path
import re,json
base=Path('PCB/_cost_migration_20261030')
s=(base/'candidate/PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/09_usb_converter.kicad_sch').read_text()
j=[{'x':float(x),'y':float(y)} for x,y in re.findall(r'\(junction\s+\(at ([\d.-]+) ([\d.-]+)\)',s)]
l=[{'net':json.loads(n),'x':float(x),'y':float(y),'rotation':float(a)} for n,x,y,a in re.findall(r'\(label ("(?:[^"\\]|\\.)*")\s+\(at ([\d.-]+) ([\d.-]+) ([\d.-]+)\)',s)]
o={'junctions':j,'labels':l}
(base/'usb-geometry.json').write_text(json.dumps(o,indent=2))
print(json.dumps(o))
