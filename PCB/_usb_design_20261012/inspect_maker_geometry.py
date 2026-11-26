"""Read-only vector geometry/text check; stdout only."""
from pathlib import Path
import fitz
BASE=Path(__file__).resolve().parent
doc=fitz.open(BASE/'tpsm63610-maker.pdf')
page=doc[39]
groups=[]
for d in page.get_drawings():
    color=d.get('color')
    r=fitz.Rect(d['rect'])
    if color and color[2]>.7 and color[0]<.2 and 180<r.x0 and r.x1<440 and 140<r.y0 and r.y1<390:
        groups.append(r)
again=True
while again:
    again=False
    for i in range(len(groups)):
        for j in range(i+1,len(groups)):
            a,b=groups[i],groups[j]
            if max(a.x0,b.x0)<=min(a.x1,b.x1)+.11 and max(a.y0,b.y0)<=min(a.y1,b.y1)+.11:
                groups[i]=fitz.Rect(min(a.x0,b.x0),min(a.y0,b.y0),max(a.x1,b.x1),max(a.y1,b.y1))
                groups.pop(j)
                again=True
                break
        if again: break
for r in sorted(groups,key=lambda r:(round((r.x0+r.x1)/2),r.y0)):
    print('LAND_BBOX_pt',tuple(round(float(v),3) for v in r),
          'center',round((r.x0+r.x1)/2,3),round((r.y0+r.y1)/2,3))
doc.close()
doc=fitz.open(BASE/'tlv1811-maker.pdf')
doc[2].get_pixmap(matrix=fitz.Matrix(2,2),alpha=False).save(BASE/'tlv1811-page03.png')
doc.close()
