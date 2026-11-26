"""Diagnostic plan view of parser-verified pad geometry, not a board layout."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyBboxPatch

OUT = Path(__file__).resolve().parent
maps = json.loads((OUT / 'candidate-map.json').read_text())
checks = json.loads((OUT / 'candidate-check.json').read_text())
fig, axes = plt.subplots(1,2,figsize=(11,6),dpi=180)
for ax,(name,record) in zip(axes,maps.items()):
    assert checks[name]['coordinate_and_drill_match'] == 'PASS'
    ax.add_patch(Rectangle((-12.4,-7),14,13,facecolor='#eef2f6',edgecolor='#61758b'))
    for p in record['pads']:
        x,y=p['top_kicad']; sx,sy=p['copper']; dx,dy=p['drill']
        for width,height,colour in ((sx,sy,'#dfbd58'),(dx,dy,'white')):
            ax.add_patch(FancyBboxPatch((x-width/2,y-height/2),width,height,
                         boxstyle=f'round,pad=0,rounding_size={min(width,height)/2}',
                         facecolor=colour,edgecolor='#806820'))
        label = {'1':'1 Coil +','2':'2 Coil low','3':'3 COM','4':'4 NO'}[p['pad']]
        if p['pad'] in ('1','2'):
            label_xy, align = (x,7.6), 'center'
        elif p['pad'] == '3':
            label_xy, align = (2.8,0), 'left'
        elif y == 0:
            label_xy, align = (-13.7,0), 'right'
        else:
            label_xy, align = (x,-5.7), 'center'
        ax.annotate(label,(x,y),xytext=label_xy,textcoords='data',ha=align,
                    va='center',fontsize=9,arrowprops=dict(arrowstyle='-',color='#61758b',lw=.7))
    ax.set_title(('K3 • CP1a / ACP331' if 'CP1aH' not in name else 'K5 • CP1aH / ACPP341')+
                 f'\n{len(record["pads"])} physical legs',fontsize=12)
    ax.set_xlim(-17.5,5.5); ax.set_ylim(9,-10); ax.set_aspect('equal')
    ax.set_xlabel('KiCad X (mm)'); ax.set_ylabel('KiCad Y (mm; down-positive)')
    ax.grid(alpha=.15)
fig.suptitle('REVIEW-ONLY relay pad maps • PCB top view\n'
             'Both arm-relay pads marked 4 connect to the same output net',fontsize=13)
fig.text(.5,.025,'Nominal geometry; unassigned candidates. Copper/current capacity and fabrication remain unqualified.',
         ha='center',fontsize=10)
fig.tight_layout(rect=(0,.13,1,.9))
fig.savefig(OUT/'relay-candidate-preview.png')
print('Saved diagnostic pad-map preview; not a board layout')
