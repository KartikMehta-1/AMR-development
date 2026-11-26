"""Render the simple entities in public legacy relay DXFs for source inspection.

Not a general CAD converter. All unsupported entity types are reported; text
alignment is approximate and dimension geometry is retained as LINE/ARC.
"""
from pathlib import Path
from collections import Counter
import json
import math
import unicodedata
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle

OUT = Path(__file__).resolve().parent

def entities(path):
    lines = path.read_bytes().decode('shift_jis').splitlines()
    pairs = [(int(lines[i].strip()), lines[i+1].strip())
             for i in range(0, len(lines)-1, 2)]
    start = next(i for i, item in enumerate(pairs) if item == (2, 'ENTITIES')) + 1
    result, current = [], None
    for code, value in pairs[start:]:
        if code == 0:
            if current:
                result.append(current)
            if value == 'ENDSEC':
                break
            current = [value, {}]
        elif current:
            current[1][code] = value
    return result

for name in ('acp331', 'acpp341'):
    items = entities(OUT / f'{name}.dxf')
    counts = Counter(kind for kind, _ in items)
    # ACPP341 inserts an EMPTY identity block PP1. Do not silently ignore any
    # other INSERT: assert the referenced block is empty and identity first.
    for kind, row in items:
        if kind == 'INSERT':
            lines = (OUT / f'{name}.dxf').read_bytes().decode('shift_jis').splitlines()
            pairs = [(int(lines[i].strip()), lines[i+1].strip()) for i in range(0, len(lines)-1, 2)]
            bi = next(i for i, p in enumerate(pairs) if p == (0, 'BLOCK'))
            be = next(i for i in range(bi+1, len(pairs)) if pairs[i][0] == 0)
            block = dict(pairs[bi+1:be])
            assert pairs[be] == (0, 'ENDBLK') and block[2] == row[2] == 'PP1'
            assert float(block[10]) == float(block[20]) == 0
            assert float(row[10]) == float(row[20]) == float(row.get(50, 0)) == 0
            assert float(row.get(41, 1)) == float(row.get(42, 1)) == 1
    unsupported = sorted(set(counts) - {'LINE', 'ARC', 'CIRCLE', 'TEXT', 'INSERT'})
    assert not unsupported, unsupported
    fig, ax = plt.subplots(figsize=(14, 10), dpi=150)
    for kind, row in items:
        f = lambda key, default=0: float(row.get(key, default))
        if kind == 'LINE':
            ax.plot([f(10), f(11)], [f(20), f(21)], color='#25374a', lw=.55)
        elif kind == 'CIRCLE':
            ax.add_patch(Circle((f(10), f(20)), f(40), fill=False, lw=.6))
        elif kind == 'ARC':
            a, b = f(50), f(51)
            if b < a:
                b += 360
            ax.add_patch(Arc((f(10), f(20)), 2*f(40), 2*f(40),
                             theta1=a, theta2=b, lw=.6))
        elif kind == 'TEXT':
            # Keep exact strings in the audit; Japanese font may be unavailable.
            content = unicodedata.normalize('NFKC', row.get(1, '')).replace('%%c', 'Ø')
            ax.text(f(10), f(20), content, fontsize=max(4, min(9, f(40)*2)),
                    rotation=f(50), color='#25374a')
    ax.relim(); ax.autoscale_view(); ax.set_aspect('equal')
    ax.set_title(f'{name.upper()} — manufacturer DXF inspection render\n'
                 'Legacy drawing; original geometry retained, text positioning approximate')
    ax.axis('off')
    fig.tight_layout()
    fig.savefig(OUT / f'{name}-drawing.png')
    # Full-sheet drawing frames otherwise dwarf the actual relay. Coordinates
    # below only set the inspection camera; none are footprint measurements.
    if name == 'acp331':
        ax.set_xlim(-20, 30); ax.set_ylim(-40, 15)
    else:
        ax.set_xlim(-20, 30); ax.set_ylim(-60, 0)
    fig.savefig(OUT / f'{name}-detail.png')
    plt.close(fig)
    report = {'entity_counts': dict(counts), 'unsupported_entities': unsupported,
              'text': [d.get(1, '') for k, d in items if k == 'TEXT']}
    (OUT / f'{name}-render.json').write_text(json.dumps(report, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')
    print(name, dict(counts), 'unsupported:', unsupported)
