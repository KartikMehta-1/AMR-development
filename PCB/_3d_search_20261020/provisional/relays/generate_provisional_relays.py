"""Original dimensioned relay visualization, NOT a manufacturer's 3D model.

All geometry is original box meshes. Input geometry is NOT converted from DXF.
Source DXF entities are checked only for dimensional/registration evidence.
Writes only into this script's assigned directory; never opens KiCad.
"""
from pathlib import Path
import hashlib
import json
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from inspect_drawings import entities
from check_flat_relay_wrl import decode

OUT = Path(__file__).resolve().parent
SRC = OUT.parents[1] / 'relays'
LEGACY_UNIT_MM = 2.54  # Store every absolute vertex in KiCad's legacy WRL units.
AMBER = (0.95, 0.55, 0.08)
METAL = (0.65, 0.68, 0.72)

# Rectangular metal widths describe simplified nominal stem sections, NOT holes.
# Model X=footprint-local X, model Y=-footprint-local Y, Z above board.
MODELS = {
    'ACB36101': {
        'file': 'Panasonic_ACB36101_CB1a_T_P_12V_PROVISIONAL.wrl',
        'references': ['K1'],
        'body_min': [-20.5, -11.0, 1.0],
        'body_max': [5.5, 11.0, 26.0],
        'pins': {'30': [0, 0], '87': [-17.9, 0],
                 '86': [-9.5, 8.4], '85': [-9.5, -8.4]},
        'pin_sections': {'30': [2.15, .8], '87': [.8, 2.15],
                         '86': [2.15, .8], '85': [2.15, .8]},
        'pin_z': [-3.5, 1.0],
        'pad_xy': {'30': [0, 0], '87': [-17.9, 0],
                   '86': [-9.5, -8.4], '85': [-9.5, 8.4]},
        'note': '25mm body + conservative 1mm seating separation; exact installed Z HOLD',
    },
    'ACP331': {
        'file': 'Panasonic_ACP331_CP1a_12V_PROVISIONAL.wrl',
        'references': ['K3', 'K5'],
        'body_min': [-12.4, -6.0, 0.0],
        'body_max': [1.6, 7.0, 9.5],
        'pins': {'1': [-2.7, -4.5], '2': [-8.7, -4.5],
                 '3': [0, 0], '4': [-10.7, 0]},
        'pin_sections': {'1': [1.0, .3], '2': [1.0, .3],
                         '3': [.4, 1.5], '4': [.4, 1.5]},
        'pin_z': [-3.5, .4],
        'pad_xy': {'1': [-2.7, 4.5], '2': [-8.7, 4.5],
                   '3': [0, 0], '4': [-10.7, 0]},
        'note': '9.5mm seated envelope; conservatively fills 0.4mm underside standoff gap',
    },
}

SOURCE_HASHES = {
    'ACB36101': '03ec6119533a36fecd6f3d423b933551218800ed80a4bb3a8aeca8b27362fb1f',
    'ACP331': '3948be1af6aa80ac69f30fde929454786552e76a31f36cba7653102f2ade1093',
}

def check_source(part):
    path = SRC / f'Panasonic_{part}_original.dxf'
    assert hashlib.sha256(path.read_bytes()).hexdigest() == SOURCE_HASHES[part]
    es = entities(path)
    def rect_mid(a,b):
        # Two parallel outer edges define a terminal's nominal bottom-view centre.
        points=[(float(es[i][1][10]),float(es[i][1][20])) for i in (a,b)]
        points += [(float(es[i][1][11]),float(es[i][1][21])) for i in (a,b)]
        return [(min(p[k] for p in points)+max(p[k] for p in points))/2 for k in (0,1)]
    # These are independent original-DXF values, not inferred from model boxes.
    if part == 'ACB36101':
        bottom_y_min = float(es[77][1][20])
        bottom_y_max = float(es[76][1][20])
        pin30_y = sum(float(es[i][1][20]) for i in (127,128))/2
        pin30_x = sum(float(es[127][1][i]) for i in (10,11))/2
        body_x_min = float(es[74][1][10])
        body_x_max = float(es[75][1][10])
        assert math.isclose(bottom_y_max-bottom_y_min, 22, abs_tol=.001)
        assert math.isclose((bottom_y_max+bottom_y_min)/2, pin30_y, abs_tol=.001)
        assert math.isclose(body_x_max-body_x_min,26,abs_tol=.001)
        assert math.isclose(-(body_x_max-pin30_x),-20.5,abs_tol=.001)
        assert math.isclose(-(body_x_min-pin30_x),5.5,abs_tol=.001)
        front_base=float(es[25][1][20])
        front_top=float(es[26][1][20])
        assert math.isclose(front_top-front_base,25,abs_tol=.001)
        evidence = {'body_DXF_x':[body_x_min,body_x_max],
                    'body_DXF_y':[bottom_y_min,bottom_y_max],
                    'COM_DXF_xy':[pin30_x,pin30_y],
                    'front_body_height':front_top-front_base}
        source_pins={'30':rect_mid(127,128),'87':rect_mid(111,112),
                     '86':rect_mid(143,144),'85':rect_mid(159,160)}
    else:
        # Exact ACP331 front view has base=-13.2998, supporting lip=-13.6998,
        # top=-4.19986 and lead tip=-17.1998; all original drawing millimetres.
        base=float(es[158][1][20]); lip=float(es[164][1][20])
        top=float(es[163][1][20]); tip=float(es[142][1][20])
        assert math.isclose(top-lip,9.5,abs_tol=.001)
        assert math.isclose(base-lip,.4,abs_tol=.001)
        assert math.isclose(lip-tip,3.5,abs_tol=.001)
        evidence = {'front_body_base':base,'support_level':lip,
                    'front_top':top,'lead_tip':tip,
                    'seated_height':top-lip,'standoff':base-lip,'lead_length':lip-tip}
        source_pins={'3':rect_mid(19,20),'4':rect_mid(21,22),
                     '1':rect_mid(107,108),'2':rect_mid(109,110)}
    com=source_pins['30' if part=='ACB36101' else '3']
    transformed={pin:[-(xy[0]-com[0]),xy[1]-com[1]] for pin,xy in source_pins.items()}
    for pin,xy in transformed.items():
        assert all(math.isclose(a,c,abs_tol=.001) for a,c in zip(xy,MODELS[part]['pins'][pin])), (part,pin,xy)
    evidence['bottom_DXF_terminal_centres']=source_pins
    evidence['source_to_model_pin_centres_mm']=transformed
    evidence['source_pin_registration_PASS']=True
    return evidence

def box(name, lo, hi, color):
    return {'name':name,'min':list(lo),'max':list(hi),'color':color}

def boxes_for(m):
    result = [box('PROVISIONAL_AMBER_BODY', m['body_min'],m['body_max'],AMBER)]
    for pin, (x,y) in m['pins'].items():
        w,d=m['pin_sections'][pin]; z0,z1=m['pin_z']
        result.append(box(f'TERMINAL_{pin}',[x-w/2,y-d/2,z0],[x+w/2,y+d/2,z1],METAL))
    return result

def write_wrl(part,m,boxes):
    lines=['#VRML V2.0 utf8',
           '# ORIGINAL SIMPLIFIED PROVISIONAL VISUALIZATION - NOT MANUFACTURER CAD',
           '# No dimensional tolerances, current rating or installed fit qualified.',
           '# Absolute IndexedFaceSet vertices in legacy WRL units: stored=mm/2.54.',
           '# X=footprint X; Y=-footprint Y; Z above PCB. Association transform=identity.',
           f'# {m["note"]}',
           f'WorldInfo {{ title "{part} PROVISIONAL ORIGINAL ENVELOPE" }}']
    for b in boxes:
        fmt=lambda v:' '.join(f'{x:.9g}' for x in v)
        x0,y0,z0=b['min'];x1,y1,z1=b['max']
        vertices=[(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),
                  (x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
        lines.extend([f'DEF {b["name"]} Shape {{',
                      f'  appearance Appearance {{ material Material {{ diffuseColor {fmt(b["color"])} }} }}',
                      '  geometry IndexedFaceSet {',
                      '    coord Coordinate { point ['])
        lines.extend('      '+' '.join(f'{v/LEGACY_UNIT_MM:.12g}' for v in p)+',' for p in vertices)
        lines.extend(['    ] }','    coordIndex [',
                      '      0,3,2,1,-1, 4,5,6,7,-1,',
                      '      0,1,5,4,-1, 1,2,6,5,-1,',
                      '      2,3,7,6,-1, 3,0,4,7,-1',
                      '    ]','    solid TRUE','  }','}'])
    lines+= ['']
    path=OUT/m['file']; path.write_text('\n'.join(lines),encoding='ascii')
    return path

def readback(path, m):
    content=path.read_text(encoding='ascii')
    recovered=decode(content)
    b=recovered['PROVISIONAL_AMBER_BODY']
    assert all(math.isclose(a,c,abs_tol=1e-8) for a,c in zip(b['min'],m['body_min']))
    assert all(math.isclose(a,c,abs_tol=1e-8) for a,c in zip(b['max'],m['body_max']))
    checks={}
    for pin,pad in m['pad_xy'].items():
        b=recovered[f'TERMINAL_{pin}']
        center=[(a+c)/2 for a,c in zip(b['min'],b['max'])]
        actual_kicad=[center[0],-center[1]]
        assert all(math.isclose(a,c,abs_tol=1e-8) for a,c in zip(actual_kicad,pad))
        assert all(m['body_min'][i] <= center[i] <= m['body_max'][i] for i in (0,1))
        checks[pin]={'model_xy_mm':center[:2],'footprint_xy_mm':actual_kicad,'expected_pad_xy_mm':pad,'PASS':True}
    bounds={k:[min(v[k][i] for v in recovered.values()) if k=='min' else max(v[k][i] for v in recovered.values()) for i in range(3)] for k in ('min','max')}
    return {'file':path.name,'bytes':path.stat().st_size,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'body_bounds_mm':{'min':m['body_min'],'max':m['body_max']},'total_bounds_mm':bounds,
            'pin_checks':checks,'WRL_structure_PASS':True,'millimetre_scale_PASS':True,
            'absolute_legacy_vertices_PASS':True,'no_Transform_PASS':True,
            'installed_Z_status':m['note']}

def faces(b):
    x0,y0,z0=b['min']; x1,y1,z1=b['max']
    v=[(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),
       (x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    return [[v[i] for i in ix] for ix in [(0,1,2,3),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]]

def preview(part,m,boxes):
    fig=plt.figure(figsize=(12,5),dpi=150)
    ax=fig.add_subplot(121,projection='3d')
    for b in boxes:
        ax.add_collection3d(Poly3DCollection(faces(b),facecolor=b['color'],edgecolor='#414141',linewidth=.45,alpha=.75 if b['name'].endswith('BODY') else 1))
    lo=[min(b['min'][i] for b in boxes) for i in range(3)]
    hi=[max(b['max'][i] for b in boxes) for i in range(3)]
    ax.set_xlim(lo[0]-1,hi[0]+1); ax.set_ylim(lo[1]-1,hi[1]+1); ax.set_zlim(lo[2]-1,hi[2]+1)
    ax.set_box_aspect([hi[i]-lo[i]+2 for i in range(3)])
    ax.set_xlabel('Model X mm');ax.set_ylabel('Model Y mm');ax.set_zlabel('Z mm')
    ax.set_title(f'{part}: original PROVISIONAL visualization')
    ax=fig.add_subplot(122)
    x0,y0,_=m['body_min'];x1,y1,_=m['body_max']
    ax.fill([x0,x1,x1,x0],[y0,y0,y1,y1],color=AMBER,alpha=.3)
    for pin,(x,y) in m['pins'].items():
        ax.plot(x,y,'o',color='black');ax.text(x+.3,y+.3,pin)
        pad=m['pad_xy'][pin];ax.plot(pad[0],-pad[1],'+',color='blue',ms=12)
    ax.set_aspect('equal');ax.grid(alpha=.3);ax.set_xlabel('Model X mm');ax.set_ylabel('Model Y mm')
    ax.set_title('XY registration: metal centres / blue pad crosses')
    fig.tight_layout();fig.savefig(OUT/f'{part}_PROVISIONAL_preview.png');plt.close(fig)

def main():
    report={}
    for part,m in MODELS.items():
        source=check_source(part); boxes=boxes_for(m)
        path=write_wrl(part,m,boxes)
        report[part]=readback(path,m)
        report[part]['source_DXF_evidence']=source
        preview(part,m,boxes)
    (OUT/'validation.json').write_text(json.dumps(report,indent=2)+'\n',encoding='ascii')
    print(json.dumps(report,indent=2))

if __name__=='__main__':
    main()
