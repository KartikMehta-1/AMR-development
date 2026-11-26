"""Independent readback regression for KiCad-safe absolute mesh coordinates.

Break caught: nested Transform scaling compresses native translation despite
the mathematical VRML checker passing. Checks actual emitted files, not generator
helpers. Native importer behavior still requires the owner's KiCad preview.
"""
from pathlib import Path
from collections import Counter
import math
import re
import unittest

OUT = Path(__file__).resolve().parent
NUMBER = r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?'

def read_flat(filename):
    raw=(OUT/filename).read_text()
    text=re.sub(r'#[^\n]*','',raw)
    assert not re.search(r'\bTransform\b',text), 'Transform nodes prohibited after native translation-scaling failure'
    assert not re.search(r'\bBox\b',text), 'Only absolute IndexedFaceSet meshes accepted'
    coords=re.findall(r'coord\s+Coordinate\s*\{\s*point\s*\[([^]]*)\]',text,re.S)
    faces=re.findall(r'coordIndex\s*\[([^]]*)\]',text,re.S)
    assert len(coords)==len(faces)>0
    meshes=[]
    for a,b in zip(coords,faces):
        values=[float(x) for x in re.findall(NUMBER,a)]
        assert len(values)==24 and all(map(math.isfinite,values))
        vertices=[tuple(2.54*v for v in values[i:i+3]) for i in range(0,len(values),3)]
        inds=[int(x) for x in re.findall(r'-?\d+',b)]
        tri=[];face=[]
        for n in inds:
            if n==-1:
                assert len(face)==3
                tri.append(face);face=[]
            else:
                assert 0<=n<len(vertices)
                face.append(n)
        assert not face and len(tri)==12
        edges=Counter(tuple(sorted((t[i],t[(i+1)%3]))) for t in tri for i in range(3))
        assert all(n==2 for n in edges.values()), 'mesh is not closed'
        volume=0
        for t in tri:
            u,v,w=(vertices[i] for i in t)
            volume+=(u[0]*(v[1]*w[2]-v[2]*w[1])+u[1]*(v[2]*w[0]-v[0]*w[2])+u[2]*(v[0]*w[1]-v[1]*w[0]))/6
        assert volume>0, 'outward winding must produce positive volume'
        lo=[min(v[i] for v in vertices) for i in range(3)]
        hi=[max(v[i] for v in vertices) for i in range(3)]
        meshes.append({'center':[(lo[i]+hi[i])/2 for i in range(3)],
                       'size':[hi[i]-lo[i] for i in range(3)], 'min':lo,'max':hi})
    return meshes

class FlatWrlReadback(unittest.TestCase):
    def near(self,a,b):
        self.assertLess(max(abs(x-y) for x,y in zip(a,b)),1e-7)
    def test_headers_keep_native_absolute_pitch_and_body_dimensions(self):
        for ref,mpn,cols,length,last in [('J8','90130-1120',10,27.74,22.86),('J10','90130-1140',20,53.14,48.26)]:
            with self.subTest(ref=ref):
                meshes=read_flat(f'Molex_{mpn}_{ref}_PROVISIONAL.wrl')
                self.assertEqual(len(meshes),6+cols*2)
                self.near(meshes[0]['size'],[length,8.20,3.30])
                self.near(meshes[5]['size'],[length,9.75,10.90])
                pins=meshes[6:]
                self.near(pins[0]['center'][:2],[0,0])
                self.near(pins[-1]['center'][:2],[last,-2.54])
                for col in range(cols):
                    for row in range(2):
                        pin=pins[2*col+row]
                        self.near(pin['center'][:2],[2.54*col,-2.54*row])
                        self.near(pin['size'],[0.65,0.65,12.95])
                        self.near([pin['min'][2],pin['max'][2]],[-2.90,10.05])
                    if col:
                        self.near([pins[2*col]['center'][0]-pins[2*(col-1)]['center'][0]],[2.54])
    def test_microfit_keeps_three_mm_pitch_and_verified_envelope(self):
        meshes=read_flat('Molex_43650-0215_J3_PROVISIONAL.wrl')
        self.assertEqual(len(meshes),3)
        self.near(meshes[0]['size'],[9.65,4.37,9.90])
        self.near(meshes[0]['min'],[-3.325,-1.90,0])
        self.near(meshes[1]['center'][:2],[0,0])
        self.near(meshes[2]['center'][:2],[3,0])
        for tail in meshes[1:]:
            self.near(tail['size'],[0.64,0.64,3.18])
            self.near([tail['min'][2],tail['max'][2]],[-3.18,0])

if __name__=='__main__':unittest.main(verbosity=2)
