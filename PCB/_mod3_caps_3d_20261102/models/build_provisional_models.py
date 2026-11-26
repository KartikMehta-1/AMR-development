"""Original, simplified visual assets, generated from cited nominal dimensions.

Not supplier CAD; not a clearance or manufacturing qualification. All vertices
are authored in mm, converted once to KiCad VRML's 0.1-inch convention / 2.54.
PCB footprints have Y down; these model coordinates have Y up.
"""
import json, math, hashlib
from pathlib import Path

OUT = Path(__file__).resolve().parent
BLACK = (.055,.060,.065)
GREEN = (.04,.30,.13)
SILVER = (.65,.68,.70)
GOLD = (.75,.58,.18)
DARK = (.012,.016,.018)
GRAY = (.20,.21,.22)
WHITE = (.75,.76,.72)
assets = []

class Model:
    def __init__(self, name):
        self.name = name
        self.shapes = []
        self.points = []
    def mesh(self, vertices, faces, color):
        self.points.extend(vertices)
        coords = ', '.join(' '.join(f'{c/2.54:.7f}' for c in p) for p in vertices)
        indices = ', '.join(' '.join(map(str,f))+' -1' for f in faces)
        self.shapes.append('Shape { appearance Appearance { material Material { diffuseColor %s specularColor .2 .2 .2 shininess .25 } } geometry IndexedFaceSet { solid TRUE coord Coordinate { point [ %s ] } coordIndex [ %s ] } }' % (' '.join(map(str,color)),coords,indices))
    def box(self,x0,y0,z0,x1,y1,z1,color):
        assert x1>x0 and y1>y0 and z1>z0
        v=[(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
        self.mesh(v,[(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)],color)
    def cyl(self,x,y,z0,z1,r,color,n=24):
        v=[(x+r*math.cos(i*2*math.pi/n), y+r*math.sin(i*2*math.pi/n), z) for z in (z0,z1) for i in range(n)]
        f=[tuple(reversed(range(n))),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
        self.mesh(v,f,color)
    def save(self,refs,mpn,source,nominal,omissions,anchors):
        path=OUT/(self.name+'.wrl')
        path.write_text('#VRML V2.0 utf8\n# ORIGINAL DRAWING-DERIVED PROVISIONAL VISUAL MODEL - NOT SUPPLIER CAD\n# mm vertices divided by 2.54; attach scale 1, rotation 0, offset 0\n'+ '\n'.join(self.shapes)+'\n',encoding='utf-8')
        bounds=[[min(p[i] for p in self.points),max(p[i] for p in self.points)] for i in range(3)]
        assets.append(dict(file=path.name,refs=refs,mpn=mpn,status='original-drawing-derived-provisional',source=source,nominal_mm=nominal,omissions=omissions,anchors_mm=anchors,model_bounds_mm=bounds,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),license='Original generated geometry supplied for this project; source drawings retain their owners rights.',scale=[1,1,1],rotation_deg=[0,0,0],offset_mm=[0,0,0],model_axes='X right, Y up, Z above board; footprint Y negated'))

def terminal(small):
    pitch=5 if small else 7.62
    xmin,xmax,ymin,ymax,h=(-2.5,7.5,-3.5,4,11.5) if small else (-3.81,11.43,-7.9,4.6,21.5)
    m=Model('Wurth_'+('691137710002' if small else '691218410002')+'_PROVISIONAL')
    m.box(xmin,ymin,.1,xmax,ymax,h,GREEN)
    if not small:
        m.box(-4.41,-3.5,1,-3.81,3.5,h-1,GREEN) # left interlock envelope
    for x in (0,pitch):
        m.box(x-.45,-.45,-3.5,x+.45,.45,.2,SILVER)
        r=1.25 if small else 1.9
        m.cyl(x,0,h-.40,h+.02,r,SILVER)
        m.box(x-r*.8,-.18,h+.021,x+r*.8,.18,h+.04,DARK)
        # Dark aperture on +Y footprint / -Y model face, no inferred wire inside.
        aperture=1.45 if small else 2.3
        z=4 if small else 8
        m.box(x-aperture,ymin-.015,z,x+aperture,ymin+.012,z+(3 if small else 5),DARK)
    m.save(['J3','J4','J6','MOD1'] if small else ['J2'],'691137710002' if small else '691218410002',
       'https://www.we-online.com/en/components/products/TBL_5_00_1377_HORIZONTAL_ENTRY_W_PRESSURE_CLAMP_GLOW_WIRE_6911377100XX' if small else 'https://www.we-online.com/en/components/products/TBL_7_62_2184_HORIZONTAL_ENTRY_MODULAR_69121841000X',
       dict(pitch=pitch,body=[10,7.5,11.5] if small else [15.24,12.5,21.5],left_interlock=.0 if small else .6),
       ['Screw, aperture and pin cross sections approximate; internal clamp, moulding and fillets omitted.','Nominal body; tolerance envelope and wire/tool access not qualified.'],
       {'pin1':[0,0,0],'pin2':[pitch,0,0],'wire_entry':'negative model Y / positive footprint Y','MOD1_second_block_offset':[20,0,0]} if small else {'pin1':[0,0,0],'pin2':[pitch,0,0],'wire_entry':'negative model Y / positive footprint Y'})
terminal(True)
terminal(False)

m=Model('Wurth_744325330_WE_HCI1050_PROVISIONAL')
m.box(-5.1,-5.1,.1,5.1,5.1,4.7,GRAY)
for s in (-1,1):
    m.box(min(s*3.0,s*5.25),-1.1,.0,max(s*3.0,s*5.25),1.1,.25,SILVER)
    m.box(min(s*4.95,s*5.25),-1.1,.0,max(s*4.95,s*5.25),1.1,4.0,SILVER)
m.save(['L5'],'744325330','https://www.we-online.com/en/components/products/WE-HCI',dict(body=[10.2,10.2,4.7],terminal_extent_x=10.5),['Square-corner ferrite envelope; corner radii, print, winding and detailed metal forming omitted.','Nominal envelope; maker tolerance X/Y +/-0.5, total terminal extent +/-1.0 and height +/-0.3 not represented.'],{'center':[0,0,0],'terminal_centers_footprint':[[-3.825,0],[3.825,0]]})

m=Model('Keystone_3557_2_HOLDER_ONLY_PROVISIONAL')
# Rectangular nylon holder, open top pockets. Conservative outer nominal body.
m.box(-9.905,-3.365,.1,9.905,3.365,1.2,BLACK)
for y0,y1 in ((-3.365,-2.6),(2.6,3.365)):
    m.box(-9.905,y0,1.2,9.905,y1,7.37,BLACK)
for x0,x1 in ((-9.905,-9.1),(9.1,9.905),(-2.1,2.1)):
    m.box(x0,-2.6,1.2,x1,2.6,7.37,BLACK)
for x in (-6.735,6.735):
    for y in (-1.7,1.7):
        m.box(x-.785,y-.2,-2.79,x+.785,y+.2,1.2,SILVER)
    for y in (-1.3,1.3):
        m.box(x-2.1,y-.2,1.2,x+2.1,y+.2,6.8,SILVER)
m.save(['F2','F3','F4','F5','F6','F7','F8','F9'],'3557-2','https://www.keyelco.com/product.cfm/product_id/296',dict(body=[19.81,6.73,7.37],leg_grid=[13.47,3.4],leg_below_board=2.79),['Holder only: Littelfuse ATO fuse element and installed fuse height NOT modeled.','Internal contacts, cavities, wall thickness and nylon ribs simplified; no assembly service-clearance qualification.'],{'common_pole1':[[-6.735,-1.7],[-6.735,1.7]],'common_pole2':[[6.735,-1.7],[6.735,1.7]]})

def idc(n):
    cols=n//2; span=(cols-1)*2.54; L=33 if n==20 else 58.4
    xc=span/2; yc=-1.27; x0=xc-L/2; x1=xc+L/2; y0=yc-4.55; y1=yc+4.55
    m=Model(f'Connfly_DS1013_{n}_ProjectGrid_PROVISIONAL')
    m.box(x0,y0,.3,x1,y1,2.0,BLACK)
    m.box(x0,y0,2,x0+1.1,y1,8.8,BLACK)
    m.box(x1-1.1,y0,2,x1,y1,8.8,BLACK)
    m.box(x0+1.1,y1-1.2,2,x1-1.1,y1,8.8,BLACK)
    # Polarizing gap centred on -Y model face / +Y footprint face.
    m.box(x0+1.1,y0,2,xc-2.25,y0+1.2,8.8,BLACK)
    m.box(xc+2.25,y0,2,x1-1.1,y0+1.2,8.8,BLACK)
    for i in range(cols):
        for y in (0,-2.54):
            m.box(i*2.54-.32,y-.32,-3.10,i*2.54+.32,y+.32,7.2,GOLD)
    # Small visible index marker at pin 1 corner, cosmetic only.
    m.box(x0+.2,y1-.5,8.801,x0+1.0,y1-.15,8.82,WHITE)
    m.save(['J8'] if n==20 else ['J10'],f'DS1013-{n}SSIB1-B-0','https://en.connfly.com/static/upload/file/pdf/DS1013.pdf',dict(body=[L,9.1,8.8],pitch=2.54,pin_square=.64,solder_tail=3.1),['Project pin grid, not factory numbering: verify cable pin assignment separately.','Nominal shell, approximate inner wall/key gap and mating pin height; latches, moulding fillets and embossed lettering omitted.','No mated cable envelope.'],{'pin1':[0,0,0],'pin2':[0,-2.54,0],'key':'negative model Y / positive footprint Y','body_center':[xc,yc,0]})
idc(20)
idc(40)

m=Model('TI_RPA0010A_3x3_BODY_ONLY_PROVISIONAL')
m.box(-1.5,-1.5,.05,1.5,1.5,1.0,BLACK)
m.cyl(-1.03,1.03,1.001,1.011,.16,WHITE)
m.save(['MOD3'],'TPS56837RPAR / RPA0010A','https://www.ti.com/lit/ds/symlink/tps56837.pdf',dict(body=[3,3,1.0]),['Body-only visualization: complex HotRod bottom terminals intentionally omitted.','Nominal body plan, maximum stated package height; not solder geometry.','Pin-1 dot is a visual index in footprint upper-left quadrant, not laser-mark artwork.'],{'center':[0,0,0],'index_quadrant':[-1,1,1]})

m=Model('TI_RGE0024M_4x4_2EP_PROVISIONAL')
m.box(-2,-2,.05,2,2,1.0,BLACK)
for i in range(6):
    v=-1.25+.5*i
    for x in (-1.8125,1.8125):
        m.box(x-.1875,v-.12,0,x+.1875,v+.12,.20,SILVER)
    for y in (-1.8125,1.8125):
        m.box(v-.12,y-.1875,0,v+.12,y+.1875,.20,SILVER)
# True two-EP package: top and bottom pad strips in footprint Y, negated here.
m.box(-1.35,-.10,0,1.35,1.35,.05,SILVER)
m.box(-1.35,-1.35,0,1.35,-.5,.05,SILVER)
m.cyl(-1.45,1.45,1.001,1.011,.18,WHITE)
m.save(['U14'],'TPS259824LNRGER / RGE0024M','https://www.ti.com/lit/ds/symlink/tps25982.pdf',dict(body=[4,4,1.0],pitch=.5,exposed_pads=[[2.7,1.45],[2.7,.85]]),['Nominal terminals represented with rectangular faces; wettable finish, fillets and side recesses omitted.','Body uses nominal plan and maximum stated height. No assembly or thermal qualification.'],{'center':[0,0,0],'EP25_center':[0,.625,0],'EP26_center':[0,-.925,0],'pin1':[-1.8125,1.25,0]})

m=Model('Littelfuse_0287_ATOF_INSERTED_ASSUMED_PROVISIONAL')
# ADDITIONAL model, same origin as holder. Neither maker defines inserted
# seating. For visualization only, assume plastic lower face at holder top.
seat=7.37
fuse_color=(.58,.63,.68) # neutral gray, not a current-rating colour
m.box(-9.55,-2.55,seat,9.55,2.55,seat+12.3,fuse_color)
for x0,x1 in ((-7.25,-2.05),(2.05,7.25)):
    m.box(x0,-.35,seat-6.5,x1,.35,seat+.15,SILVER)
    xc=(x0+x1)/2
    m.box(xc-.8,-.6,seat+12.301,xc+.8,.6,seat+12.32,SILVER)
m.save(['F2','F3','F4','F5','F6','F7','F8','F9'],'Littelfuse 0287 ATOF family - neutral colour, no rating claim','https://www.littelfuse.com/assetdocs/littelfuse-datasheet-287-atof?assetguid=43dcdce8-8ca2-426f-8998-7e566f048d40',dict(overall=[19.1,5.1,18.8],blade_extension=6.5,blade_width=5.2,blade_thickness=.7,blade_outer_extent=14.5,ASSUMED_body_lower_face_z=7.37,ASSUMED_installed_plastic_top_z=19.67),['ADDITIONAL fuse-element model: keep holder model.','Neither maker drawing defines installed seating: body lower face Z=7.37 at holder top is a visualization assumption, not installed-height or fit evidence.','Neutral gray does not identify ampere rating, fuse health or operating state.','Body shoulders, moulding, test points, fuse link and translucent material simplified.','Verify real installed height, seating, retention and removal clearance before packaging freeze.'],{'holder_common_origin':[0,0,0],'blade_centers':[[-4.65,0],[4.65,0]],'ASSUMED_body_lower_face_z':7.37})
assets[-1]['attachment_role']='ADDITIONAL to Keystone_3557_2_HOLDER_ONLY_PROVISIONAL.wrl at same origin'

(OUT/'model-mapping.json').write_text(json.dumps(dict(format=1,generated='2026-11-02',coordinate_policy='All WRLs have absolute flat meshes in mm/2.54; KiCad scale 1, rotation 0, offset 0. MOD1 uses same terminal WRL twice at X offsets 0 and 20mm.',assets=assets),indent=2),encoding='utf-8')
print(json.dumps([dict(file=a['file'],refs=a['refs'],bounds=a['model_bounds_mm']) for a in assets],indent=2))
