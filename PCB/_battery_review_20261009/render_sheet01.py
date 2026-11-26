"""Render the changed native-export page for bounded visual inspection."""
from pathlib import Path
import fitz

out = Path(__file__).resolve().parent
doc = fitz.open(out / 'final.pdf')
page_number = next(row[2] for row in doc.get_toc() if row[1].startswith('Pack Entry (Page'))
page = doc[page_number - 1]
page.get_pixmap(matrix=fitz.Matrix(1.8, 1.8)).save(out / 'sheet01-overview.png')
scale = 72 / 25.4
for name, box in (
        ('sheet01-gate', (10, 107, 125, 168)),
        ('sheet01-note', (20, 208, 207, 294))):
    rect = fitz.Rect(*(n * scale for n in box)) & page.rect
    page.get_pixmap(matrix=fitz.Matrix(2.5, 2.5), clip=rect).save(out / f'{name}.png')
print(f'Rendered changed Sheet01: PDF page {page.number + 1}, {page.rect}')
