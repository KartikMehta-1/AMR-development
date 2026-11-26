"""Independent parser/checks of the emitted VRML IndexedFaceSet subset."""
from pathlib import Path
from collections import Counter
import hashlib
import json
import math
import re

ROOT=Path(__file__).resolve().parent
NUMBER=r'[-+]?(?:\d*\.\d+|\d+\.?\d*)(?:[Ee][-+]?\d+)?'


def close(a,b):
    assert abs(a-b)<1e-6,(a,b)


def bounds(vertices):
    return [[min(p[i] for p in vertices),max(p[i] for p in vertices)] for i in range(3)]


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])


report=[]
preview=[]
for path in sorted(ROOT.glob('PROVISIONAL_*.wrl')):
    raw=path.read_text(encoding='utf-8')
    assert raw.startswith('#VRML V2.0 utf8\n')
    assert 'PROVISIONAL' in raw and 'Not manufacturer CAD' in raw
    assert raw.count('{')==raw.count('}') and raw.count('[')==raw.count(']')
    assert not re.search(r'\bTransform\s*\{',raw), 'Transform nodes forbidden; bake conversion into vertices'
    parts={}
    for chunk in raw.split('# PART ')[1:]:
        name=chunk.splitlines()[0].strip()
        nums=list(map(float,re.findall(NUMBER,re.search(r'point\s*\[(.*?)\]',chunk,re.S).group(1))))
        assert len(nums)%3==0 and all(math.isfinite(x) for x in nums)
        # The actual file contains legacy WRL 0.1-inch units, not mm.
        # Decode independently using KiCad's fixed2.54mm/unit convention.
        vertices=[tuple(v*2.54 for v in nums[i:i+3]) for i in range(0,len(nums),3)]
        indices=list(map(int,re.findall(r'-?\d+',re.search(r'coordIndex\s*\[(.*?)\]',chunk,re.S).group(1))))
        assert indices[-1]==-1
        faces=[]
        face=[]
        for index in indices:
            if index==-1:
                assert len(face)>=3 and len(set(face))==len(face)
                faces.append(face)
                face=[]
            else:
                assert 0<=index<len(vertices)
                face.append(index)
        edges=Counter()
        volume=0
        for face in faces:
            for a,b in zip(face,face[1:]+face[:1]):
                edges[tuple(sorted((a,b)))]+=1
            a=vertices[face[0]]
            for i in range(1,len(face)-1):
                volume+=dot(a,cross(vertices[face[i]],vertices[face[i+1]]))/6
        assert all(count==2 for count in edges.values()),(name,'non-manifold edge')
        assert volume>0,(name,'nonpositive signed volume')
        parts[name]=dict(vertices=vertices,faces=faces,bounds_mm=bounds(vertices),volume_mm3=volume)
    allvertices=[v for p in parts.values() for v in p['vertices']]
    actual=bounds(allvertices)
    if '_MOD2_' in path.name:
        expected=[[-3,23.42],[-23.42,3],[-3.68,10.2]]
        centers={'1':(0,-12.7),'2':(0,-7.62),'3':(0,0),
                 '4':(20.32,0),'5':(20.32,-10.16),'6':(20.32,-20.32)}
        for n,(x,y) in centers.items():
            b=parts['PIN_'+n]['bounds_mm']
            close((b[0][0]+b[0][1])/2,x)
            close((b[1][0]+b[1][1])/2,y)
            close(b[0][1]-b[0][0],1.02)
            close(b[1][1]-b[1][0],1.02)
            close(b[2][1]-b[2][0],3.68)
        assert len(parts)==7
    elif '_RSH1_' in path.name:
        expected=[[-5.03,5.03],[-2.8,3.8],[0,2.7]]
        assert len(parts)==5
        assert not any('SENSE' in name for name in parts)
        assert 'SENSE TERMINALS OMITTED' in raw
        close(parts['FORCE_ENVELOPE_LEFT']['bounds_mm'][1][1]-parts['FORCE_ENVELOPE_LEFT']['bounds_mm'][1][0],4.7)
    elif '_L4_' in path.name:
        expected=[[-6.75,6.75],[-6.25,6.25],[0,6.2]]
        assert len(parts)==3
        b=parts['LEAD_FRAME_1']['bounds_mm']
        close(b[0][1]-b[0][0],2.75)
        close(b[1][1]-b[1][0],4.7)
    else:
        raise AssertionError(path)
    for a,e in zip(actual,expected):
        for av,ev in zip(a,e):
            close(av,ev)
    report.append(dict(file=path.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                       parsed_parts=len(parts),bounds_mm=actual,
                       syntax_subset='PASS',closed_part_meshes_positive_volume='PASS',
                       manufacturer_envelope_and_selected_dimensions='PASS',
                       baked_vertex_unit_compensation='PASS',transform_nodes=0))
    preview.append((path.name,parts,actual))
assert len(report)==3
(ROOT/'VERIFICATION.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
print(json.dumps(report,indent=2))

# Offline polygon preview, not a native KiCad/VRML renderer or CAD fit check.
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
fig=plt.figure(figsize=(15,5))
for number,(name,parts,actual) in enumerate(preview,1):
    ax=fig.add_subplot(1,3,number,projection='3d')
    for label,part in parts.items():
        polygons=[[part['vertices'][i] for i in face] for face in part['faces']]
        ax.add_collection3d(Poly3DCollection(polygons,facecolor='#f2851a' if 'AMBER' in label else '#b8bdc4',edgecolor='#6b5540',linewidth=0.2))
    for setter,range_ in zip((ax.set_xlim,ax.set_ylim,ax.set_zlim),actual):
        margin=(range_[1]-range_[0])*0.08
        setter(range_[0]-margin,range_[1]+margin)
    ax.set_box_aspect([b-a for a,b in actual])
    ax.view_init(elev=24,azim=-65)
    ax.set_title(name.split('_')[1]+' original provisional',fontsize=11)
    ax.set_xlabel('X mm'); ax.set_ylabel('Y mm'); ax.set_zlabel('Z mm')
fig.suptitle('Amber = provisional body; grey = approximate metal. Offline mesh preview only.',fontsize=12)
fig.tight_layout()
fig.savefig(ROOT/'PROVISIONAL_POWER_PREVIEW.png',dpi=150)
