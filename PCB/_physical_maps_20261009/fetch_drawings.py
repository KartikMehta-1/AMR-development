"""Retrieve public technical drawings normally; do not authenticate or bypass denials."""
from pathlib import Path
import hashlib
import json
import sys
import requests
import fitz

OUT = Path(__file__).resolve().parent
SOURCES = {
    'cgrid': 'https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/901/90130/901301210_sd.pdf',
    'cp_standard': 'https://industry.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cp.pdf',
    'microfit': 'https://www.molex.com/pdm_docs/sd/436500215_sd.pdf',
    'minifit_vertical': 'https://www.molex.com/pdm_docs/sd/39281023_sd.pdf',
    'minifit_horizontal': 'https://www.molex.com/pdm_docs/sd/39301080_sd.pdf',
    'acp331': 'https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acp331.dxf',
    'acpp341': 'https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acpp341.dxf',
    'minifit_vertical_maker_drawing': 'https://www.farnell.com/cad/2169830.pdf',
    'minifit_horizontal_maker_drawing': 'https://www.farnell.com/cad/2619709.pdf',
}
name = sys.argv[1]
url = SOURCES[name]
try:
    response = requests.get(url, timeout=20)
except requests.RequestException as exc:
    record = dict(source=url, result='HOLD: public retrieval failed; no auth/bypass attempted',
                  error=type(exc).__name__)
    (OUT / f'{name}-retrieval.json').write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(record, indent=2))
    sys.exit(0)
record = dict(source=url, final_url=response.url, status=response.status_code,
              content_type=response.headers.get('Content-Type'), pdf=False)
if response.status_code == 200 and response.content.startswith(b'%PDF'):
    path = OUT / f'{name}.pdf'
    path.write_bytes(response.content)
    record.update(pdf=True, sha256=hashlib.sha256(response.content).hexdigest())
    doc = fitz.open(path)
    record['pages'] = len(doc)
    for i in range(min(len(doc), 8)):
        doc[i].get_pixmap(matrix=fitz.Matrix(2, 2)).save(OUT / f'{name}-page-{i+1}.png')
elif response.status_code == 200 and name in ('acp331', 'acpp341') and b'ENTITIES' in response.content:
    (OUT / f'{name}.dxf').write_bytes(response.content)
    record.update(dxf=True, sha256=hashlib.sha256(response.content).hexdigest())
else:
    record['result'] = 'HOLD: no usable public PDF; no auth/bypass attempted'
(OUT / f'{name}-retrieval.json').write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')
print(json.dumps(record, indent=2))
