"""Read-only native inspection; writes evidence JSON and labelled envelope VRML only."""
import json, re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORK = ROOT / 'working'

def parse(path):
    stack=[]; result=None
    for t in re.findall(r'\(|\)|"(?:\\.|[^"\\])*"|[^()\s]+', path.read_text(encoding='utf-8')):
        if t == '(':
            n=[]
            if stack: stack[-1].append(n)
            stack.append(n)
        elif t == ')':
            n=stack.pop()
            if not stack: result=n
        else: stack[-1].append(json.loads(t) if t.startswith('"') else t)
    assert not stack
    return result

def nodes(n,k): return [x for x in n[1:] if isinstance(x,list) and x and x[0]==k]
def node(n,k): return next(iter(nodes(n,k)),[])

def box(x,y,z,dx,dy,dz,color):
    # KiCad VRML coordinates use 0.1 inch; model Y reverses footprint drawing Y.
    x,y,z,dx,dy,dz = [v/2.54 for v in (x,-y,z,dx,dy,dz)]
    return (f'Transform {{ translation {x:.6f} {y:.6f} {z:.6f} children [ Shape {{ '
            f'appearance Appearance {{ material Material {{ diffuseColor {color} }} }} '
            f'geometry Box {{ size {dx:.6f} {dy:.6f} {dz:.6f} }} }} ] }}\n')

def model(name,shapes):
    (WORK/'3dmodels'/name).write_text('#VRML V2.0 utf8\n# PROVISIONAL manufacturer-drawing envelope; visualization only, not exact supplier CAD.\n'+''.join(shapes),encoding='utf-8')

if __name__ == '__main__':
    notes=[]
    for sheet in WORK.glob('*.kicad_sch'):
        for n in nodes(parse(sheet),'text'):
            notes.append(dict(sheet=sheet.name,text=n[1],at=node(n,'at')[1:],uuid=node(n,'uuid')[1]))
    (ROOT/'notes.json').write_text(json.dumps(notes,indent=2),encoding='utf-8')
    model('Hongfa_HFKW_012_1ZW_ENVELOPE_PROVISIONAL.wrl',[
        box(-6.47,0,7,15.7,12.5,14,'0.07 0.07 0.08'),
        *[box(x,y,-1.5,0.8,0.8,3,'0.7 0.7 0.72') for x,y in [(-2.5,-5),(-2.5,5),(0,0),(-12.7,-5),(-12.7,5)]]])
    model('Hongfa_HFV16_P_12_HST_ENVELOPE_PROVISIONAL.wrl',[
        box(-7.25,-.8,14.55,26.6,26,22.7,'0.06 0.06 0.07'),
        *[box(x,y,.85,1.6,1.6,7.7,'0.72 0.72 0.74') for x,y in [(-3.8,0),(0,0),(3.8,0),(-17.9,-3.8),(-17.9,0),(-17.9,3.8),(-9.55,8.4),(-9.55,-8.4)]]])
    model('Keystone_3555_2_MAXI30A_ENVELOPE_PROVISIONAL.wrl',[
        box(0,0,1.0,35.81,5.84,2.0,'0.08 0.08 0.08'),
        box(-10.515,0,4,6,5.84,6,'0.72 0.72 0.74'),box(10.515,0,4,6,5.84,6,'0.72 0.72 0.74'),
        box(0,0,16,29.2,8.9,15,'0.12 0.55 0.18')])
    print(json.dumps([n for n in notes if any(s in n['text'] for s in ('EXTERNAL FUSE LOOP','TPS56837','225','CP1a','CB1a'))],indent=2))
