"""Bounded read-only DXF inspection; outputs only beside this script."""
from pathlib import Path
from collections import Counter
import json
import unicodedata
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle

OUT = Path(__file__).resolve().parent
SRC = OUT.parents[1] / 'relays'

def entities(path):
    lines = path.read_bytes().decode('shift_jis').splitlines()
    pairs = [(int(lines[i].strip()), lines[i+1].strip())
             for i in range(0, len(lines)-1, 2)]
    start = pairs.index((2, 'ENTITIES')) + 1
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

def inspect(part):
    items = entities(SRC / f'Panasonic_{part}_original.dxf')
    counts = Counter(k for k, _ in items)
    unsupported = sorted(set(counts) - {'LINE', 'ARC', 'CIRCLE', 'TEXT'})
    assert not unsupported, unsupported
    (OUT / f'{part}_entities.json').write_text(json.dumps(items, indent=2), encoding='utf-8')
    fig, ax = plt.subplots(figsize=(14, 11), dpi=170)
    for kind, row in items:
        f = lambda key, default=0: float(row.get(key, default))
        if kind == 'LINE':
            ax.plot([f(10), f(11)], [f(20), f(21)], color='#25374a', lw=.6)
        elif kind == 'CIRCLE':
            ax.add_patch(Circle((f(10), f(20)), f(40), fill=False, lw=.6))
        elif kind == 'ARC':
            a, b = f(50), f(51)
            if b < a:
                b += 360
            ax.add_patch(Arc((f(10), f(20)), 2*f(40), 2*f(40), theta1=a, theta2=b, lw=.6))
        elif kind == 'TEXT':
            text = unicodedata.normalize('NFKC', row.get(1, '')).replace('%%c', 'diameter ')
            if text.isascii():
                ax.text(f(10), f(20), text, fontsize=6, rotation=f(50))
    ax.relim(); ax.autoscale_view(); ax.set_aspect('equal'); ax.grid(alpha=.25)
    ax.set_title(f'{part}: original DXF coordinates in mm; text approximation only')
    fig.tight_layout(); fig.savefig(OUT / f'{part}_drawing_axes.png')
    print(part, dict(counts), 'full bounds', ax.get_xlim(), ax.get_ylim())
    for i, (kind, row) in enumerate(items):
        if kind == 'LINE':
            dx = abs(float(row[10])-float(row[11]))
            dy = abs(float(row[20])-float(row[21]))
            if any(abs(max(dx,dy)-n)<1e-5 for n in (26,22,25,14,13,9.5,4.5,3.9)):
                print(i, kind, row)
    plt.close(fig)

if __name__ == '__main__':
    for part in ('ACB36101','ACP331'):
        inspect(part)
