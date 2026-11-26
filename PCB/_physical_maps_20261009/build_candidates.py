"""Generate isolated REVIEW ONLY relay footprint candidates from verified maps.

No native design or installed library writes. Copper/clearance dimensions are
proposed fabrication inputs, NOT qualified current capacity or released pads.
"""
from pathlib import Path
import json

OUT = Path(__file__).resolve().parent
LIB = OUT / 'Candidates_REVIEW_ONLY.pretty'
LIB.mkdir(exist_ok=True)
BASE = [
    dict(pad='1', function='coil-positive convention', bottom=[2.7,-4.5], drill=[1.3,1.3], copper=[2.3,2.3]),
    dict(pad='2', function='coil-low convention', bottom=[8.7,-4.5], drill=[1.3,1.3], copper=[2.3,2.3]),
    dict(pad='3', function='COM', bottom=[0,0], drill=[.9,2.0], copper=[1.9,3.0]),
    dict(pad='4', function='NO vertical', bottom=[10.7,0], drill=[.9,2.0], copper=[1.9,3.0]),
]
MODELS = {'Panasonic_CP1a_ACP331_REVIEW_ONLY': BASE,
          'Panasonic_CP1aH_ACPP341_REVIEW_ONLY': [
              dict(p, drill=[.9,2.5], copper=[1.9,3.5])
              if p['pad'] in ('3','4') else dict(p) for p in BASE] + [
              dict(pad='4', function='NO horizontal internally common', bottom=[9.8,3.5],
                   drill=[2.0,.9], copper=[3.0,1.9])]}
SOURCE = 'https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/'
records = {}
for name, pads in MODELS.items():
    part = 'acpp341' if 'CP1aH' in name else 'acp331'
    text = [f'(footprint "{name}" (version 20241229) (generator "amr_verified_map_candidate")',
            '(layer "F.Cu") (attr through_hole)',
            f'(descr "REVIEW ONLY. Exact-listed Form A {part.upper()}; mirror bottom view. Copper, courtyard and fab process NOT RELEASED. {SOURCE}{part}.dxf")',
            '(property "Reference" "REF**" (at -5.35 -10) (layer "F.SilkS") (effects (font (size 1 1) (thickness .15))))',
            f'(property "Value" "{part.upper()} REVIEW" (at -5.35 8) (layer "F.Fab") (effects (font (size 1 1) (thickness .15))))']
    # Nominal bounding rectangle from the exact-listed legacy CAD (R1 corners
    # shown as a bounding box). 0.5mm courtyard margin remains proposed.
    text += ['(fp_rect (start -12.4 -7) (end 1.6 6) (stroke (width .1) (type solid)) (layer "F.Fab"))',
             '(fp_rect (start -12.9 -7.5) (end 2.1 6.5) (stroke (width .05) (type solid)) (layer "F.CrtYd"))']
    mapped = []
    for pad in pads:
        x,y = [-v for v in pad['bottom']]
        dx,dy = pad['drill']; sx,sy = pad['copper']
        shape = 'circle' if dx == dy else 'oval'
        hole = f'(drill {dx})' if dx == dy else f'(drill oval {dx} {dy})'
        text.append(f'(pad "{pad["pad"]}" thru_hole {shape} (at {x} {y}) (size {sx} {sy}) {hole} (layers "*.Cu" "*.Mask"))')
        mapped.append(dict(pad, top_kicad=[x,y]))
    text.append(')')
    (LIB / f'{name}.kicad_mod').write_text('\n'.join(text)+'\n', encoding='utf-8')
    records[name] = dict(source=SOURCE+part+'.dxf', pads=mapped,
                         coordinate_rule='bottom Cartesian(+Xright,+Yup) -> top KiCad(-X,-Y); physical mirror first',
                         assignment='UNASSIGNED REVIEW ONLY', body_registration='2012 exact-listed DXF nominal bounding rectangle; R1 corners not detailed',
                         copper_and_courtyard='PROPOSED, NOT FABRICATION OR CURRENT QUALIFIED')
(OUT / 'candidate-map.json').write_text(json.dumps(records, indent=2)+'\n', encoding='utf-8')
print('Generated', len(records), 'isolated REVIEW ONLY candidates')
