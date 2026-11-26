"""Independent serialized-WRL check; deliberately does not import the generator.

Regression trigger: using Transform/Box instead of absolute IndexedFaceSet
coordinates must fail, as must a shifted/rescaled body or terminal mesh.
Expected dimensions below come from the source/dimension manifest and native
pad readback, independent of the generator's dictionaries and scale constant.
"""
from pathlib import Path
import json
import math
import re
import sys

ROOT = Path(__file__).resolve().parent
EXPECTED = {
    'Panasonic_ACB36101_CB1a_T_P_12V_PROVISIONAL.wrl': {
        'body': ([-20.5,-11,1],[5.5,11,26]),
        'pins': {'30':(0,0),'87':(-17.9,0),'86':(-9.5,8.4),'85':(-9.5,-8.4)},
        'pin_z':[-3.5,1],
    },
    'Panasonic_ACP331_CP1a_12V_PROVISIONAL.wrl': {
        'body': ([-12.4,-6,0],[1.6,7,9.5]),
        'pins': {'1':(-2.7,-4.5),'2':(-8.7,-4.5),'3':(0,0),'4':(-10.7,0)},
        'pin_z':[-3.5,.4],
    },
}

def decode(text):
    assert text.startswith('#VRML V2.0 utf8\n'), 'VRML2 header missing'
    code=re.sub(r'#[^\n]*','',text)
    assert not re.search(r'\bTransform\s*\{',code), 'Transform node forbidden: serialize absolute vertices'
    assert not re.search(r'\bBox\s*\{',code), 'Box primitive forbidden: serialize flat IndexedFaceSet'
    assert code.count('{')==code.count('}'), 'unbalanced braces'
    assert code.count('[')==code.count(']'), 'unbalanced brackets'
    pattern=r'DEF\s+(\w+)\s+Shape\s*\{.*?IndexedFaceSet\s*\{\s*coord\s+Coordinate\s*\{\s*point\s*\[([^]]+)\]\s*\}\s*coordIndex\s*\[([^]]+)\]'
    found=re.findall(pattern,code,re.S)
    assert len(found)==5, f'expected five flat meshes; got {len(found)}'
    result={}
    for name,point_text,index_text in found:
        nums=[float(v) for v in re.findall(r'[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?',point_text)]
        assert len(nums)==24 and all(math.isfinite(v) for v in nums), name
        # Decode legacy WRL units from actual stored bytes; no scene transforms.
        vertices=[[nums[i+j]*2.54 for j in range(3)] for i in range(0,24,3)]
        lo=[min(p[j] for p in vertices) for j in range(3)]
        hi=[max(p[j] for p in vertices) for j in range(3)]
        assert all(b>a for a,b in zip(lo,hi)), f'{name}: nonpositive dimension'
        assert len({tuple(round(v,7) for v in p) for p in vertices})==8, name
        # All six quads must reference the actual eight vertices; solid winding
        # is outward in the emitted right-handed model coordinate frame.
        inds=[int(v) for v in re.findall(r'-?\d+',index_text)]
        assert len(inds)==30 and inds.count(-1)==6, f'{name}: expected six quads'
        faces=[]; current=[]
        for i in inds:
            if i==-1:
                assert len(current)==4 and len(set(current))==4
                faces.append(current);current=[]
            else:
                assert 0<=i<8; current.append(i)
        assert not current
        edges={}
        center=[(a+b)/2 for a,b in zip(lo,hi)]
        for f in faces:
            a,b,c=[vertices[i] for i in f[:3]]
            u=[b[i]-a[i] for i in range(3)];v=[c[i]-a[i] for i in range(3)]
            n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]
            fc=[sum(vertices[k][i] for k in f)/4-center[i] for i in range(3)]
            assert sum(a*b for a,b in zip(n,fc))>0, f'{name}: inward face'
            for a,b in zip(f,f[1:]+f[:1]):
                edge=tuple(sorted((a,b)));edges[edge]=edges.get(edge,0)+1
        assert len(edges)==12 and set(edges.values())=={2}, f'{name}: open mesh'
        result[name]={'min':lo,'max':hi}
    assert len(result)==5, 'duplicate mesh names'
    return result

def check(path,expected):
    meshes=decode(path.read_text(encoding='ascii'))
    assert set(meshes)=={'PROVISIONAL_AMBER_BODY'}|{f'TERMINAL_{p}' for p in expected['pins']}
    body=meshes['PROVISIONAL_AMBER_BODY']
    for actual,want in zip([body['min'],body['max']],expected['body']):
        assert all(abs(a-b)<1e-7 for a,b in zip(actual,want)), f'{path.name}: body bounds {body}'
    centers={}
    for pin,expected_xy in expected['pins'].items():
        b=meshes[f'TERMINAL_{pin}']; c=[(a+d)/2 for a,d in zip(b['min'],b['max'])]
        assert all(abs(a-d)<1e-7 for a,d in zip(c[:2],expected_xy)), f'{path.name}: terminal {pin} {c}'
        assert all(abs(a-d)<1e-7 for a,d in zip([b['min'][2],b['max'][2]],expected['pin_z']))
        centers[pin]=c[:2]
    return {'file':path.name,'body_bounds_mm':body,'terminal_centres_mm':centers,
            'absolute_legacy_vertices_PASS':True,'closed_outward_meshes_PASS':True,
            'no_Transform_PASS':True}

def main():
    reports=[];failures=[]
    for filename,expect in EXPECTED.items():
        try:
            report=check(ROOT/filename,expect);reports.append(report)
            print('PASS',filename)
        except (AssertionError,ValueError) as exc:
            failures.append({'file':filename,'failure':str(exc)})
            print('FAIL',filename,':',exc)
    result={'passed':reports,'failed':failures}
    if '--save' in sys.argv:
        (ROOT/'flat_readback_validation.json').write_text(json.dumps(result,indent=2)+'\n',encoding='ascii')
    return bool(failures)

if __name__=='__main__':
    raise SystemExit(main())
