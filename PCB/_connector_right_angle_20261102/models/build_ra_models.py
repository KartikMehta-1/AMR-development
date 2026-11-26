"""Original provisional DS1013 R/A models: no canonical/native file edits.

Do not infer manufacturer contact numbering. Preserve project tail grid.
TOP and BOTTOM key candidates are deliberately separate pending orientation
qualification. Numeric body envelope does not depend on that open question.
"""
from pathlib import Path
import json, hashlib, re

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
BLACK=(.055,.060,.065)
GOLD=(.75,.58,.18)
SILVER=(.65,.68,.70)
models=[]

class Model:
    def __init__(self,name): self.name=name;self.shapes=[];self.points=[]
    def box(self,x0,y0,z0,x1,y1,z1,color):
        assert x1>x0 and y1>y0 and z1>z0
        v=[(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
        f=[(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
        self.points.extend(v)
        coords=', '.join(' '.join(f'{c/2.54:.7f}' for c in p) for p in v)
        idx=', '.join(' '.join(map(str,q))+' -1' for q in f)
        self.shapes.append('Shape { appearance Appearance { material Material { diffuseColor %s specularColor .2 .2 .2 shininess .25 } } geometry IndexedFaceSet { solid TRUE coord Coordinate { point [ %s ] } coordIndex [ %s ] } }'%(' '.join(map(str,color)),coords,idx))
    def save(self,entry):
        p=HERE/(self.name+'.wrl')
        p.write_text('#VRML V2.0 utf8\n# ORIGINAL DRAWING-DERIVED PROVISIONAL - NOT SUPPLIER CAD\n# KEY SIDE UNQUALIFIED; variant in filename. Not a factory pin map.\n# mm/2.54 vertices; KiCad scale1, rotation0, offset0\n'+'\n'.join(self.shapes)+'\n')
        entry.update(file=p.name,sha256=hashlib.sha256(p.read_bytes()).hexdigest(),bounds_mm=[[min(q[i] for q in self.points),max(q[i] for q in self.points)] for i in range(3)],scale=[1,1,1],rotation_deg=[0,0,0],offset_mm=[0,0,0])
        models.append(entry)

for n,L in ((20,33.0),(40,58.4)):
    span=(n//2-1)*2.54;xc=span/2;x0=xc-L/2;x1=xc+L/2
    rear=2.14;front=10.94
    for key in ('TOP','BOTTOM'):
        m=Model(f'Connfly_DS1013_{n}RSIB_B_0_RA_KEY{key}_PROVISIONAL')
        # Solid rear wall, side walls; frontal mating aperture open toward +Y.
        m.box(x0,rear,0,x1,rear+1.1,9.1,BLACK)
        m.box(x0,rear+1.1,0,x0+1.1,front,9.1,BLACK)
        m.box(x1-1.1,rear+1.1,0,x1,front,9.1,BLACK)
        # Walls and central polarizing gap. Gap dimensions are illustrative.
        for z0,z1,wall in ((0,1.1,'BOTTOM'),(8.0,9.1,'TOP')):
            if wall==key:
                m.box(x0+1.1,rear+1.1,z0,xc-2.25,front,z1,BLACK)
                m.box(xc+2.25,rear+1.1,z0,x1-1.1,front,z1,BLACK)
            else:
                m.box(x0+1.1,rear+1.1,z0,x1-1.1,front,z1,BLACK)
        for i in range(n//2):
            x=i*2.54
            for pcb_y,z in ((0,3.28),(2.54,5.82)):
                y=-pcb_y
                m.box(x-.32,y-.32,-2.9,x+.32,y+.32,z+.32,SILVER)
                m.box(x-.32,y-.32,z-.32,x+.32,front-1.5,z+.32,GOLD)
        m.save(dict(ref='J8' if n==20 else 'J10',mpn=f'DS1013-{n}RSIB-B-0',status='PROVISIONAL_KEY_SIDE_UNQUALIFIED',key_variant=key,body_bbox_LOCAL_footprint_mm=[[x0,x1],[-front,-rear],[0,9.1]],mating_axis_LOCAL=[0,-1,0],mating_axis_MODEL=[0,1,0],nominal_shell_mm=[L,8.8,9.1],pad_grid='pin1(0,0);pin2(0,2.54);odd/even pairs continue +X2.54',contact_grid='PROJECT near rowY0 -> lowerZ3.28; far rowY2.54 -> upperZ5.82; manufacturer numbering unclaimed',source='https://en.connfly.com/static/upload/file/pdf/DS1013.pdf',source_revision='C-DS1013-XXXX-X-X-G RevG 2018-08-24, page1 R/A view',derivation='13.8 overall from far-tail OUTER rear edge to matingface; far centerY2.54 + halfpin0.32 -> matingfrontY-10.94; axialbody8.8 -> rearY-2.14; 9.1 crosssection becomes Zheight; 2.9 is solder tail, not contact height',assumptions=['Key TOP versus BOTTOM is not qualified by available family drawing; choose neither silently.','Contact Z centered in9.1 crosssection: (9.1-2.54)/2=3.28 and5.82, inferred not explicitly dimensioned.','Wall1.1mm,keygap4.5mm,pintip setback1.5mm,bend square corners are illustrative.','No mating socket,cable,strain relief or insertion/removal envelope modeled.'],license='Original generated geometry for project; source drawing remains maker property. No supplier CAD or logo copied.'))

(HERE/'model-mapping.json').write_text(json.dumps(dict(date='2026-11-02',status='PHOTO_SUPPORTED_KEYTOP_PROVISIONAL_PHYSICAL_HARNESS_HOLD',preferred_visual_variant='KEYTOP',orientation_evidence=dict(listing='https://www.rapidonline.com/connfly-ds1013-20rsib-b-0-pin-strip-2-rows-10-pins-row-1-piece-tray-08-7919',photo='rapid-08-7919-exact-20rsib.jpg',observation='Exact20RSIBlisting photograph shows central key gap on long wall opposite PCB-tail/seating side; supports KEYTOP visual choice.',limits='Distributor photograph, not controlled maker datum;40contactpart inferred samefamily; factorypinmap,seating,cablemirror,continuity andphysicalharness remain HOLD.'),coordinate_policy='MODEL X=footprintX,MODEL Y=-footprintY,Zup; vertices mm/2.54; scale1rotation0offset0',models=models),indent=2))
print(json.dumps([dict(file=m['file'],bounds=m['bounds_mm']) for m in models],indent=2))
