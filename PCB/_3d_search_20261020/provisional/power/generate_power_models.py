"""Original, dimensioned, provisional VRML2 visualization assets; no KiCad edits.

All emitted vertices are pre-divided by2.54 for KiCad's WRL0.1-inch units;
there are no Transform nodes. Model X=footprint X, Y=-footprint Y, Z is up.
The restricted downloaded L500F STEP is never read or used by this generator.
"""
from pathlib import Path
import hashlib
import json
import math

ROOT = Path(__file__).resolve().parent
MM_PER_WRL_UNIT = 2.54
AMBER = (0.95, 0.52, 0.10)
METAL = (0.72, 0.74, 0.77)


def prism(name, polygon, z0, z1, color):
    n = len(polygon)
    vertices = [(x, y, z0) for x, y in polygon] + [(x, y, z1) for x, y in polygon]
    faces = [list(reversed(range(n))), list(range(n, 2*n))]
    faces += [[i, (i+1) % n, (i+1) % n+n, i+n] for i in range(n)]
    return dict(name=name, vertices=vertices, faces=faces, color=color)


def box(name, x0, x1, y0, y1, z0, z1, color=METAL):
    return prism(name, [(x0,y0),(x1,y0),(x1,y1),(x0,y1)], z0,z1,color)


def pin(name, x, y, diameter, z0, z1):
    polygon = [(x+diameter/2*math.cos(i*math.tau/32),
                y+diameter/2*math.sin(i*math.tau/32)) for i in range(32)]
    return prism(name, polygon,z0,z1,METAL)


def write_model(name, parts, description):
    lines = ['#VRML V2.0 utf8', '# ORIGINAL PROVISIONAL VISUALIZATION ONLY',
             '# Not manufacturer CAD. No physical-fit or tolerance qualification.',
             '# Vertices in KiCad WRL units (mm / 2.54); no Transform nodes.',
             f'WorldInfo {{ title "{name}" info [ "{description}" ] }}',
             'Group {', '  children [']
    for part in parts:
        lines += [f'    # PART {part["name"]}', '    Shape {',
                  '      appearance Appearance { material Material {',
                  '        diffuseColor '+' '.join(map(str,part['color'])),
                  '        specularColor 0.18 0.18 0.18 shininess 0.25',
                  '      } }', '      geometry IndexedFaceSet { solid TRUE',
                  '        coord Coordinate { point [']
        lines += ['          '+ ' '.join(f'{v/MM_PER_WRL_UNIT:.8f}' for v in vertex)+',' for vertex in part['vertices']]
        lines += ['        ] }', '        coordIndex [']
        lines += ['          '+', '.join(map(str,face))+', -1,' for face in part['faces']]
        lines += ['        ]', '      }', '    }']
    lines += ['  ]','}','']
    target = ROOT / name
    target.write_text('\n'.join(lines), encoding='utf-8', newline='\n')
    all_vertices = [v for p in parts for v in p['vertices']]
    bounds = [[min(v[i] for v in all_vertices),max(v[i] for v in all_vertices)] for i in range(3)]
    return dict(file=name, bytes=target.stat().st_size,
                sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
                bounds_mm=bounds,part_names=[p['name'] for p in parts])


def main():
    # TDK i1C rev6 p4 TOP VIEW; datum raw pin3, body edges at -3.00/23.42.
    # Selected -001 standard pin length3.68; -004/-005 long pins are excluded.
    pin_centers = {'1':(0,12.7),'2':(0,7.62),'3':(0,0),
                   '4':(20.32,0),'5':(20.32,10.16),'6':(20.32,20.32)}
    mod2 = [box('AMBER_CASE_26p42_SQUARE_H10p2',-3,23.42,-23.42,3,0,10.2,AMBER)]
    mod2 += [pin('PIN_'+n,x,-y,1.02,-3.68,0) for n,(x,y) in pin_centers.items()]

    # CSS4J drawing dimensions, selected1L00 Hmax2.70. Nominal body envelope
    # follows the saved footprint F.Fab (not a claim of a qualified land map).
    # Original U-bridge approximation, not the L500 model or derived geometry.
    # Sense feet deliberately OMITTED: current draft sense-land registration
    # needs a separate electrical-library review. Do not move geometry to fit.
    shunt = [box('AMBER_BODY_ENVELOPE_BRIDGE',-3.03,3.03,-2.8,3.8,2.27,2.70,AMBER)]
    for side, x0, x1, wall0, wall1 in [('LEFT',-5.03,-3.03,-3.03,-2.60),
                                     ('RIGHT',3.03,5.03,2.60,3.03)]:
        shunt += [box('FORCE_ENVELOPE_'+side,x0,x1,-2.8,1.9,0,0.43),
                  box('BODY_ENVELOPE_RISER_'+side,wall0,wall1,-2.8,3.8,0,2.70)]

    # SRP1265A-330M uses lead-frame package. Only chamfer detail is illustrative.
    x,y,c=6.75,6.25,0.6
    outline=[(-x+c,-y),(x-c,-y),(x,-y+c),(x,y-c),(x-c,y),(-x+c,y),(-x,y-c),(-x,-y+c)]
    l4=[prism('AMBER_CORE_13p5_12p5_H6p2',outline,0.12,6.2,AMBER),
        box('LEAD_FRAME_1',-6.75,-4.0,-2.35,2.35,0,0.12),
        box('LEAD_FRAME_2',4.0,6.75,-2.35,2.35,0,0.12)]
    output=[write_model('PROVISIONAL_MOD2_TDK_i1C2W010A120V-001-R_STANDARD3p68.wrl',mod2,
                        'Original amber nominal case and six standard pins; raw pin3 datum; mechanical fit unverified.'),
            write_model('PROVISIONAL_RSH1_Bourns_CSS4J-4026R-1L00F_HMAX2p70.wrl',shunt,
                        'Original selected1L00F body and force envelopes Hmax2.70; SENSE TERMINALS OMITTED pending draft land registration review; no terminal-fit claim.'),
            write_model('PROVISIONAL_L4_Bourns_SRP1265A-330M_LEADFRAME.wrl',l4,
                        'Original amber nominal core and lead-frame terminal blocks; illustrative corner chamfers.')]
    report={'convention':'modelX=KiCad_localX; modelY=-KiCad_localY; Zup; zero association transform',
            'construction_units':'mm','emitted_vertex_units':'0.1-inch (mm / 2.54)',
            'mm_per_wrl_unit':MM_PER_WRL_UNIT,'transform_nodes':0,
            'mod2_footprint_pin_centers_mm':pin_centers,'models':output}
    (ROOT/'GENERATED_ASSETS.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
