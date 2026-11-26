"""Fresh native schematic overview and close views; no source edits."""
from pathlib import Path
import fitz
BASE=Path(__file__).resolve().parent
with fitz.open(BASE/'usb-converter-svg/USB_5V_Daughtercard_DRAFT.svg') as source:
 with fitz.open('pdf',source.convert_to_pdf()) as doc:
  page=doc[0]
  for name,crop,dpi in [('converter.png',None,150),('module-close.png',(125,44,230,124),200),('fb-close.png',(232,124,337,199),200)]:
   rect=fitz.Rect(*(v*72/25.4 for v in crop)) if crop else page.rect
   page.get_pixmap(matrix=fitz.Matrix(dpi/72,dpi/72),clip=rect,alpha=False).save(BASE/name)
