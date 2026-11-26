"""Read manufacturer PDFs and render source-evidence PNGs; no native edits."""
from pathlib import Path
import hashlib
import fitz

BASE=Path(__file__).resolve().parent
for stem,pages in [('tpsm63610',(2,6,7,22,30,31,38,39,40)),
                   ('ref50',(3,8)),('tlv1811',(3,6,7))]:
    file=BASE/(stem+'-maker.pdf')
    assert file.read_bytes()[:5]==b'%PDF-'
    doc=fitz.open(file)
    print(stem, 'pages',len(doc),'sha256',hashlib.sha256(file.read_bytes()).hexdigest())
    for page in pages:
        doc[page].get_pixmap(matrix=fitz.Matrix(2,2),alpha=False).save(BASE/f'{stem}-page{page+1:02}.png')
    doc.close()
