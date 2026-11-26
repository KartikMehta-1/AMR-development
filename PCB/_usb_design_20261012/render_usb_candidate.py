"""Fresh native-SVG visual QA PNGs, no native writes."""
from pathlib import Path
import fitz
BASE=Path(__file__).resolve().parent
svg=BASE/'usb-converter-svg/USB_5V_Daughtercard_DRAFT.svg'
source=fitz.open(svg)
doc=fitz.open('pdf',source.convert_to_pdf())
page=doc[0]
for name,crop,dpi in [('usb-converter.png',None,150),
                      ('usb-power-close.png',(24,45,401,124),175),
                      ('usb-module-close.png',(125,44,230,124),200),
                      ('usb-fb-close.png',(232,124,337,199),200)]:
    rect=fitz.Rect(*(v*72/25.4 for v in crop)) if crop else page.rect
    page.get_pixmap(matrix=fitz.Matrix(dpi/72,dpi/72),clip=rect,alpha=False).save(BASE/name)
doc.close();source.close()
