"""Narrow public manufacturer download retry. No login, cookies or credentials."""
import json, urllib.request, urllib.error, hashlib
from pathlib import Path
out=Path(__file__).resolve().parent
urls=json.loads((out/'download_urls.json').read_text())
urls['littelfuse-0287-atof.pdf']='https://www.littelfuse.com/assetdocs/littelfuse-datasheet-287-atof?assetguid=43dcdce8-8ca2-426f-8998-7e566f048d40'
results=[]
for name,url in urls.items():
    try:
        req=urllib.request.Request(url,headers={'User-Agent':'Mozilla/5.0','Accept':'*/*'})
        with urllib.request.urlopen(req,timeout=15) as r:
            data=r.read(); kind=r.headers.get('Content-Type','')
            expected=data.lstrip().startswith(b'ISO-10303-21') if name.endswith('.stp') else data.startswith(b'%PDF')
            row=dict(file=name,url=url,status=r.status,content_type=kind,bytes=len(data),accepted=expected)
            if expected:
                (out/name).write_bytes(data);row['sha256']=hashlib.sha256(data).hexdigest()
            else:
                row['rejected_response_prefix']=data[:250].decode('utf-8',errors='replace')
    except urllib.error.HTTPError as e:
        row=dict(file=name,url=url,status=e.code,content_type=e.headers.get('Content-Type',''),accepted=False,error_body_prefix=e.read(250).decode('utf-8',errors='replace'))
    except Exception as e:
        row=dict(file=name,url=url,accepted=False,error=type(e).__name__+': '+str(e))
    results.append(row)
    print(json.dumps(row),flush=True)
(out/'public-download-retry.json').write_text(json.dumps(results,indent=2))
