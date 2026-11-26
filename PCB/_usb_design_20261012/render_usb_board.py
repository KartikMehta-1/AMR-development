"""Render fresh native USB board SVG, without altering native sources."""
from pathlib import Path
import fitz
base = Path(__file__).resolve().parent
with fitz.open(base / 'usb-board.svg') as source:
    with fitz.open('pdf', source.convert_to_pdf()) as doc:
        page = doc[0]
        page.get_pixmap(matrix=fitz.Matrix(3, 3), alpha=False).save(base / 'usb-board.png')
        # Crop relative to plotted board page; overview remains authoritative.
        box = page.rect
        crop = fitz.Rect(box.x0, box.y0 + box.height * .49,
                         box.x1, box.y0 + box.height * .81)
        page.get_pixmap(matrix=fitz.Matrix(5, 5), clip=crop,
                        alpha=False).save(base / 'usb-board-module-close.png')
