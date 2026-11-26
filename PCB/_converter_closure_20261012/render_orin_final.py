"""Generate visual QA images from fresh native SVG exports, not native edits."""
from pathlib import Path
import fitz

BASE = Path(__file__).resolve().parent
def render(svg, output, crop=None, dpi=150):
    source = fitz.open(svg)
    pdf = fitz.open('pdf', source.convert_to_pdf())
    page = pdf[0]
    clip = fitz.Rect(*(v * 72/25.4 for v in crop)) if crop else page.rect
    page.get_pixmap(matrix=fitz.Matrix(dpi/72,dpi/72), clip=clip, alpha=False).save(BASE/output)
    pdf.close()
    source.close()

svg = BASE/'orin-final-svg/Orin_12V_Daughtercard_DRAFT.svg'
render(svg,'orin-candidate.png')
render(svg,'orin-module-close.png',(152,70,227,145),200)
render(svg,'orin-circuit-close.png',(20,75,402,158),175)
render(svg,'orin-notes-close.png',(18,165,402,260),175)
board = BASE/'orin-board-svg'
if board.is_dir(): board = next(board.glob('*.svg'))
render(board,'orin-board-preview.png',dpi=300)
