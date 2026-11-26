"""Read back actual generated WRLs, check units/bounds, render review preview."""
import json, re, hashlib
from pathlib import Path
HERE=Path(__file__).resolve().parent
import numpy as np
from PIL import Image, ImageDraw, ImageFont
manifest=json.loads((HERE/'model-mapping.json').read_text())
rows=(len(manifest['assets'])+3)//4
img=Image.new('RGB',(2400,rows*690+70),(245,245,242))
draw=ImageDraw.Draw(img)
font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',18)
titlefont=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',27)
draw.text((30,15),'PROVISIONAL ORIGINAL VISUAL MODELS — not supplier CAD or fit qualification',font=titlefont,fill=(25,25,25))
checks=[]
for k,a in enumerate(manifest['assets']):
    path=HERE/a['file']; data=path.read_text(); allpoints=[]
    renderfaces=[]
    assert data.startswith('#VRML V2.0 utf8')
    assert 'Transform {' not in data, 'Flat meshes only, no nested unit transforms'
    count=0
    for shape in data.split('Shape {')[1:]:
        rgb=[float(v) for v in re.search(r'diffuseColor ([\d.]+) ([\d.]+) ([\d.]+)',shape).groups()]
        raw=re.search(r'point \[ (.*?) \]',shape).group(1)
        points=np.array([[float(v)*2.54 for v in row.split()] for row in raw.split(',')])
        allpoints.extend(points)
        rawfaces=re.search(r'coordIndex \[ (.*?) \]',shape).group(1)
        faces=[]
        for face in rawfaces.split(','):
            ids=[int(v) for v in face.split() if int(v)!=-1]
            assert len(ids)>=3 and max(ids)<len(points) and min(ids)>=0
            faces.append(points[ids])
        renderfaces.extend((face,rgb) for face in faces)
        count+=1
    allpoints=np.array(allpoints)
    actual=np.array([[allpoints[:,i].min(),allpoints[:,i].max()] for i in range(3)])
    assert np.isfinite(allpoints).all()
    assert np.allclose(actual,np.array(a['model_bounds_mm']),atol=2e-6),a['file']
    assert hashlib.sha256(path.read_bytes()).hexdigest()==a['sha256']
    project=np.array([[.7071,.7071,0],[.35355,-.35355,-.8660],[.6124,-.6124,.5]])
    projected=allpoints@project.T
    lo=projected.min(axis=0);hi=projected.max(axis=0)
    scale=min(535/(hi[0]-lo[0]),510/(hi[1]-lo[1]))
    cellx=(k%4)*600;celly=(k//4)*690+65
    draw.rectangle((cellx+5,celly+5,cellx+595,celly+680),outline=(200,200,195),width=1)
    draw.text((cellx+18,celly+16),', '.join(a['refs']),font=font,fill=(20,20,20))
    label=a['file'].replace('_PROVISIONAL.wrl','').replace('_',' ')
    draw.text((cellx+18,celly+43),label[:47],font=font,fill=(40,40,40))
    screen_offset=np.array([cellx+300,celly+370])-(hi[:2]+lo[:2])/2*scale
    renderfaces.sort(key=lambda fr:float((fr[0]@project.T)[:,2].mean()))
    for face,rgb in renderfaces:
        verts=(face@project.T)[:,:2]*scale+screen_offset
        draw.polygon([tuple(v) for v in verts],fill=tuple(int(255*c) for c in rgb),outline=(45,45,45))
    dims=actual[:,1]-actual[:,0]
    draw.text((cellx+18,celly+642),'Envelope XYZ %.2f / %.2f / %.2f mm'%tuple(dims),font=font,fill=(40,40,40))
    checks.append(dict(file=a['file'],status='PASS',shapes=count,readback_bounds_mm=actual.tolist(),sha256=a['sha256']))
img.save(HERE/'provisional-models-preview.png')
(HERE/'geometry-checks.json').write_text(json.dumps(dict(status='PASS',checks=checks),indent=2))
print(json.dumps(dict(status='PASS',assets=len(checks),populated_refs=18,checks='WRL header, flat meshes, valid facet indices, finite mm readback/bounds, SHA-256; preview emitted'),indent=2))
