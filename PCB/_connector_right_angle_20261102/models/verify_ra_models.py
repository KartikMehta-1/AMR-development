"""Independent actual-WRL units/bounds/pin-tail checks and source preview."""
import json, re, hashlib
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
HERE=Path(__file__).resolve().parent
manifest=json.loads((HERE/'model-mapping.json').read_text())
img=Image.new('RGB',(2000,1420),(246,246,243));draw=ImageDraw.Draw(img)
font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',19)
titlefont=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',28)
draw.text((25,10),'PROVISIONAL R/A CANDIDATES — KEY SIDE UNQUALIFIED',font=titlefont,fill=(20,20,20))
draw.text((25,46),'Mating +MODEL Y = -LOCAL footprint Y. Shown shells only, no socket or cable.',font=font,fill=(35,35,35))
results=[]
for k,m in enumerate(manifest['models']):
    data=(HERE/m['file']).read_text();allpoints=[];renderfaces=[];boxes=[]
    assert data.startswith('#VRML V2.0 utf8') and 'Transform {' not in data
    for shape in data.split('Shape {')[1:]:
        rgb=[float(v) for v in re.search(r'diffuseColor ([\d.]+) ([\d.]+) ([\d.]+)',shape).groups()]
        raw=re.search(r'point \[ (.*?) \]',shape).group(1)
        points=np.array([[float(v)*2.54 for v in row.split()] for row in raw.split(',')])
        allpoints.extend(points)
        boxes.append(np.array([[points[:,i].min(),points[:,i].max()] for i in range(3)]))
        rawfaces=re.search(r'coordIndex \[ (.*?) \]',shape).group(1)
        for face in rawfaces.split(','):
            ids=[int(v) for v in face.split() if int(v)!=-1]
            assert len(ids)>=3 and min(ids)>=0 and max(ids)<len(points)
            renderfaces.append((points[ids],rgb))
    allpoints=np.array(allpoints);bounds=np.array([[allpoints[:,i].min(),allpoints[:,i].max()] for i in range(3)])
    assert np.isfinite(allpoints).all()
    assert np.allclose(bounds,m['bounds_mm'],atol=2e-6)
    assert hashlib.sha256((HERE/m['file']).read_bytes()).hexdigest()==m['sha256']
    # Tail XY centres must preserve every project pad, after Y sign inversion.
    tail_centers=[]
    for b in boxes:
        if abs(b[2,0]+2.9)<2e-6:
            assert np.allclose(b[:2,1]-b[:2,0],[.64,.64],atol=2e-6)
            tail_centers.append(b[:2].mean(axis=1))
    n=20 if m['ref']=='J8' else 40
    expected=np.array([(i*2.54,-row) for i in range(n//2) for row in (0,2.54)])
    assert len(tail_centers)==n
    assert np.allclose(tail_centers,expected,atol=2e-6)
    # Read actual walls to verify named key variant, rather than metadata alone.
    span=(n//2-1)*2.54;xc=span/2
    z=8.55 if m['key_variant']=='TOP' else .55
    key_point=np.array([xc,10,z])
    assert not any(np.all(key_point>=b[:,0]) and np.all(key_point<=b[:,1]) for b in boxes), 'key must be open'
    opposite=key_point.copy();opposite[2]=.55 if m['key_variant']=='TOP' else 8.55
    assert any(np.all(opposite>=b[:,0]) and np.all(opposite<=b[:,1]) for b in boxes), 'opposite wall must be solid'
    # Simple painter projection for reviewing source geometry; not native render.
    project=np.array([[.8,-.6,0],[.3,.4,-.866],[.52,.69,.5]])
    pp=allpoints@project.T;lo=pp.min(axis=0);hi=pp.max(axis=0)
    cellx=(k%2)*1000;celly=(k//2)*660+85
    scale=min(920/(hi[0]-lo[0]),510/(hi[1]-lo[1]))
    offset=np.array([cellx+500,celly+335])-(hi[:2]+lo[:2])/2*scale
    draw.rectangle((cellx+4,celly+4,cellx+996,celly+650),outline=(200,200,195))
    draw.text((cellx+18,celly+14),m['ref']+' '+m['mpn']+' KEY '+m['key_variant']+' CANDIDATE',font=font,fill=(25,25,25))
    renderfaces.sort(key=lambda p:float((p[0]@project.T)[:,2].mean()))
    for face,rgb in renderfaces:
        xy=(face@project.T)[:,:2]*scale+offset
        draw.polygon([tuple(p) for p in xy],fill=tuple(int(255*c) for c in rgb),outline=(40,40,40))
    draw.text((cellx+18,celly+620),'Tail grid passed; shell L x depth x height: '+str(m['nominal_shell_mm'])+' mm',font=font,fill=(30,30,30))
    results.append(dict(file=m['file'],status='PASS',tail_count=n,bounds_mm=bounds.tolist(),sha256=m['sha256'],key_open=m['key_variant']))
img.save(HERE/'right-angle-candidates-preview.png')
(HERE/'geometry-checks.json').write_text(json.dumps(dict(status='PASS_ASSET_GEOMETRY_ONLY',key_orientation_status='HOLD',checks=results),indent=2))
print(json.dumps(dict(status='PASS',assets=len(results),checks='Flat-WRL indices,finite mm/2.54 bounds,hashes,all20/40tailcenters,pin0.64square,keycandidateopening/oppositewall',remaining='key orientation and contact-height datum unqualified'),indent=2))
