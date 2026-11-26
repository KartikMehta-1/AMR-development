"""Public product photos, exact listing URLs, no auth or uploads."""
import urllib.request, hashlib, json
from pathlib import Path
from PIL import Image
out=Path(__file__).resolve().parent
urls={
'rapid-08-7919-exact-20rsib.jpg':'https://static.rapidonline.com/catalogueimages/product/08/79/s08-7919p01ws.jpg',
'tme-zl231-20kg-photo.jpg':'https://ce8dc832c.cloudimg.io/v7/_cdn_/5F/C2/50/00/0/339189_1.jpg?ci_sign=e8f3f6e7e5546d71bc09e881965cadd49f1a8a71&height=480&wat=1&wat_scale=100p&wat_url=_tme-wrk_%2Ftme_new.png&width=640'
}
rows=[]
for name,url in urls.items():
    try:
        req=urllib.request.Request(url,headers={'User-Agent':'Mozilla/5.0'})
        with urllib.request.urlopen(req,timeout=12) as r: data=r.read()
        (out/name).write_bytes(data)
        with Image.open(out/name) as im: size=im.size
        row=dict(file=name,url=url,status='image accepted',size=size,sha256=hashlib.sha256(data).hexdigest())
    except Exception as e: row=dict(file=name,url=url,status='failed',error=str(e))
    rows.append(row);print(json.dumps(row),flush=True)
(out/'photo-download-evidence.json').write_text(json.dumps(rows,indent=2))
