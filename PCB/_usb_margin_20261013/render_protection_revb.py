"""Render fresh native RevB overview/functional close views, no source edits."""
from pathlib import Path
import fitz
base=Path(__file__).resolve().parent
with fitz.open(base/'protection-revb-svg/PCB_A_USB_Protection_RevB_DRAFT.svg') as s:
 with fitz.open('pdf',s.convert_to_pdf()) as d:
  p=d[0]
  for name,box,dpi in [('protection-revb.png',None,150),('revb-reference.png',(22,65,284,269),175),('revb-comparator.png',(278,77,457,244),200),('revb-logic.png',(447,148,584,249),200),('revb-gpio.png',(103,266,255,348),200),('revb-notes.png',(19,349,578,384),175)]:
   rect=fitz.Rect(*(v*72/25.4 for v in box)) if box else p.rect
   p.get_pixmap(matrix=fitz.Matrix(dpi/72,dpi/72),clip=rect,alpha=False).save(base/name)
