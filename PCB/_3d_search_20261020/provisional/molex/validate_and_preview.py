"""Parse flat emitted VRML independently, check saved-pad registration, preview.

This validates the limited node vocabulary emitted here, not every VRML feature.
It is not a native KiCad import or physical-fit test.
"""
from pathlib import Path
import hashlib
import json
import math
import re
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

OUT = Path(__file__).resolve().parent
NUM = r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?'
TOK = re.compile(r'"(?:\\.|[^"\\])*"|'+NUM+r'|[A-Za-z_][A-Za-z_0-9]*|[{}\[\]]')
FIELDS = {
    'WorldInfo': {'title':'str','info':'strs'},
    'Shape': {'appearance':'node','geometry':'node'},
    'Appearance': {'material':'node'},
    'Material': {'diffuseColor':3,'transparency':1},
    'IndexedFaceSet': {'ccw':'bool','solid':'bool','convex':'bool','coord':'node','coordIndex':'numbers'},
    'Coordinate': {'point':'numbers'},
}

class Parser:
    def __init__(self, text):
        text=re.sub(r'#[^\n]*','',text)
        text=text.replace(',',' ')
        self.tokens=TOK.findall(text)
        residue=TOK.sub('',text)
        assert not residue.strip(), ('unrecognized text',residue)
        self.i=0
    def pop(self, expected=None):
        t=self.tokens[self.i];self.i+=1
        if expected is not None: assert t==expected,(t,expected)
        return t
    def node(self):
        kind=self.pop();assert kind in FIELDS,kind
        self.pop('{');node={'type':kind}
        while self.tokens[self.i]!='}':
            key=self.pop();assert key in FIELDS[kind] and key not in node,key
            spec=FIELDS[kind][key]
            if isinstance(spec,int):
                node[key]=[float(self.pop()) for _ in range(spec)]
                assert all(map(math.isfinite,node[key]))
            elif spec=='str': node[key]=json.loads(self.pop())
            elif spec=='strs':
                self.pop('[');node[key]=[]
                while self.tokens[self.i]!=']': node[key].append(json.loads(self.pop()))
                self.pop(']')
            elif spec=='node': node[key]=self.node()
            elif spec=='bool':
                node[key]=self.pop();assert node[key] in ('TRUE','FALSE')
            elif spec=='numbers':
                self.pop('[');node[key]=[]
                while self.tokens[self.i]!=']':node[key].append(float(self.pop()))
                self.pop(']');assert all(map(math.isfinite,node[key]))
            elif spec=='nodes':
                self.pop('[');node[key]=[]
                while self.tokens[self.i]!=']':node[key].append(self.node())
                self.pop(']')
        self.pop('}');return node
    def all(self):
        out=[]
        while self.i<len(self.tokens):out.append(self.node())
        return out

def shapes(n):
    if n['type']=='Shape':
        geom=n['geometry'];assert geom['type']=='IndexedFaceSet'
        coords=geom['coord'];assert coords['type']=='Coordinate'
        values=coords['point'];assert len(values)==24
        vertices=[tuple(v*2.54 for v in values[i:i+3]) for i in range(0,len(values),3)]
        lo=[min(v[i] for v in vertices) for i in range(3)]
        hi=[max(v[i] for v in vertices) for i in range(3)]
        size=tuple(hi[i]-lo[i] for i in range(3))
        assert all(v>0 for v in size)
        center=tuple((hi[i]+lo[i])/2 for i in range(3))
        mat=n['appearance']['material']
        yield {'size':size,'center':center,'color':mat['diffuseColor'],
               'alpha':1-mat.get('transparency',[0])[0]}

regs=json.loads((OUT/'registration.json').read_text())
report=json.loads((OUT/'geometry.json').read_text())
results=[]
fig=plt.figure(figsize=(14,8))
faces=((0,1,3,2),(4,5,7,6),(0,1,5,4),(2,3,7,6),(0,2,6,4),(1,3,7,5))
for index,m in enumerate(report['models']):
    raw=(OUT/m['filename']).read_bytes()
    assert raw.startswith(b'#VRML V2.0 utf8\n')
    assert not re.search(r'\bTransform\b',re.sub(r'#[^\n]*','',raw.decode()))
    assert hashlib.sha256(raw).hexdigest()==m['sha256']
    nodes=Parser(raw.decode()).all()
    boxes=[b for n in nodes for b in shapes(n)]
    assert len(boxes)==len(m['items'])
    for a,b in zip(boxes,m['items']):
        assert max(abs(a['size'][i]-b['size'][i]) for i in range(3))<1e-7
        assert max(abs(a['center'][i]-b['center'][i]) for i in range(3))<1e-7
    lo=[min(b['center'][i]-b['size'][i]/2 for b in boxes) for i in range(3)]
    hi=[max(b['center'][i]+b['size'][i]/2 for b in boxes) for i in range(3)]
    assert max(abs(lo[i]-m['bounds_mm']['min'][i]) for i in range(3))<1e-7
    assert max(abs(hi[i]-m['bounds_mm']['max'][i]) for i in range(3))<1e-7
    terminals=[(a,b) for a,b in zip(boxes,m['items']) if b['label'].startswith(('PIN_','TAIL_'))]
    pads=[p for p in regs[m['ref']]['pads'] if p['number']]
    assert len(terminals)==len(pads)==len(m['pins'])
    errors=[]
    for a,b in terminals:
        number=b['label'].split('_')[1]
        p=next(p for p in pads if p['number']==number)
        errors.append(math.hypot(a['center'][0]-p['xy'][0],a['center'][1]+p['xy'][1]))
    assert max(errors)<1e-7
    results.append({'file':m['filename'],'flat_vrml_subset_parse':'PASS','mesh_count':len(boxes),
                    'terminal_count':len(terminals),'max_terminal_xy_error_mm':max(errors),
                    'bounds_match_mm':'PASS','native_KiCad_import':'NOT_RUN'})
    for row,elev in enumerate([26,-24]):
        ax=fig.add_subplot(2,3,index+1+row*3,projection='3d')
        for b in boxes:
            c,s=b['center'],b['size']
            v=[(c[0]+x*s[0]/2,c[1]+y*s[1]/2,c[2]+z*s[2]/2)
               for x in (-1,1) for y in (-1,1) for z in (-1,1)]
            poly=Poly3DCollection([[v[i] for i in f] for f in faces],
                facecolor=b['color'],alpha=b['alpha'],edgecolor=(0.2,0.2,0.2,0.25),linewidth=.25)
            ax.add_collection3d(poly)
        ax.set(xlim=(lo[0]-1,hi[0]+1),ylim=(lo[1]-1,hi[1]+1),zlim=(lo[2]-1,hi[2]+1))
        ax.set_box_aspect([hi[i]-lo[i]+2 for i in range(3)])
        ax.view_init(elev=elev,azim=-60)
        ax.set_axis_off()
        ax.set_title(f"{m['ref']} {m['mpn']}\n"+('top' if row==0 else 'underside')+' - PROVISIONAL',fontsize=10)
        ax.tick_params(labelsize=6)
fig.suptitle('PROVISIONAL - dimensions in mm; amber = lock envelope; J3 = outer envelope + tails only',fontsize=12)
fig.subplots_adjust(left=.02,right=.98,bottom=.03,top=.90,wspace=.10,hspace=.28)
fig.savefig(OUT/'models-preview.png',dpi=160)
(OUT/'validation.json').write_text(json.dumps({'status':'PASS','checks':results,
    'scope':'independent emitted-node parse, numeric dimensions, saved terminal XY registration and software preview; not native import'},indent=2)+'\n')
print(json.dumps(results,indent=2))
