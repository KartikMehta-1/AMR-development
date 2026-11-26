"""Fresh native-SVG visual QA for OV candidate; no native writes."""
from pathlib import Path
import fitz
BASE=Path(__file__).resolve().parent
source=fitz.open(BASE/'ov-candidate-svg/PCB_A_USB_OV_Candidate.svg')
doc=fitz.open('pdf',source.convert_to_pdf());page=doc[0]
for name,crop,dpi in [('ov-candidate.png',None,150),
                      ('ov-monitor-close.png',(20,44,392,145),175),
                      ('ov-context-close.png',(24,145,296,224),175),
                      ('ov-notes-close.png',(24,228,404,259),200)]:
    rect=fitz.Rect(*(v*72/25.4 for v in crop)) if crop else page.rect
    page.get_pixmap(matrix=fitz.Matrix(dpi/72,dpi/72),clip=rect,alpha=False).save(BASE/name)
doc.close();source.close()
