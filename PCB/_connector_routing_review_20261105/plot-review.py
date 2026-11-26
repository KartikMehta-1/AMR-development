"""Visualize exported live MCP trace/pad data; never writes KiCad source."""
from pathlib import Path
import json
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
import pypdfium2 as pdfium

root = Path(__file__).resolve().parent
data = json.loads((root / 'live-routing.json').read_text())
pdf = root / 'connector-routing.pdf'
canvas = Canvas(str(pdf), pagesize=(1200, 600))
x0, y0, scale = 55, 110, 7.5
def xy(x, y):
    return (35 + (x-x0)*scale, 550-(y-y0)*scale)
for label, layers in [('Front and back', {'F.Cu', 'B.Cu'}), ('Back copper', {'B.Cu'}), ('Front copper', {'F.Cu'})]:
    canvas.setFillColor(HexColor('#101c28')); canvas.rect(0, 0, 1200, 600, fill=1, stroke=0)
    canvas.setFillColor(HexColor('#eeeeee')); canvas.setFont('Helvetica', 15)
    canvas.drawString(35, 575, label + ' — J8 / J10 connector fan-out (read-only review)')
    canvas.setFont('Helvetica', 9)
    canvas.drawString(35, 25, 'Red = F.Cu; blue = B.Cu; yellow = connector pads. Ground-plane fills and via circles omitted.')
    for t in data['traces']:
        if t['layer'] not in layers: continue
        if not all(55 <= t[k] <= 205 for k in ['x1', 'x2']): continue
        if not all(110 <= t[k] <= 180 for k in ['y1', 'y2']): continue
        canvas.setStrokeColor(HexColor('#ee554e' if t['layer']=='F.Cu' else '#609be9'))
        canvas.setLineWidth(max(0.7, t['width']*scale))
        canvas.line(*xy(t['x1'], t['y1']), *xy(t['x2'], t['y2']))
    for connector in data['connectors']:
        if connector['reference']=='J9': continue
        for p in connector['pads']:
            x, y = xy(p['x'],p['y'])
            canvas.setStrokeColor(HexColor('#eed77f')); canvas.setLineWidth(1)
            canvas.circle(x,y,p['size']['x']*scale/2,fill=0,stroke=1)
            canvas.setFillColor(HexColor('#eeeeee'));canvas.setFont('Helvetica',7)
            canvas.drawCentredString(x,y-2,p['number'])
        canvas.setFont('Helvetica-Bold',12)
        canvas.drawString(*xy(max(p['x'] for p in connector['pads'])-8, 162),connector['reference'])
    for ref in ['R28','R29','R30','R31','C18','C19','U5','U6']:
        comp=next((c for c in data['components'] if c['reference']==ref),None)
        if not comp:continue
        x,y=xy(comp['x'],comp['y'])
        canvas.setFillColor(HexColor('#ffffff'));canvas.setFont('Helvetica',9)
        canvas.drawString(x+3,y+6,ref)
    canvas.showPage()
canvas.save()
doc=pdfium.PdfDocument(str(pdf))
for i,page in enumerate(doc):
    page.render(scale=1.5).to_pil().save(root/f'connector-routing-{i+1}.png')
print('Rendered three exported-data review views')
