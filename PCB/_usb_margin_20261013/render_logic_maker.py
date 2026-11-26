"""Inspect saved maker pin/truth-table pages, no native writes."""
from pathlib import Path
import hashlib
import fitz
base=Path(__file__).resolve().parent
p=base/'sn74lvc1g97-maker.pdf'
with fitz.open(p) as d:
 for n in (3,8,9):d[n-1].get_pixmap(matrix=fitz.Matrix(2,2),alpha=False).save(base/f'logic-maker-page{n:02}.png')
 print({'pages':len(d),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
