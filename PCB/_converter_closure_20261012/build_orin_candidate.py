"""Emit an apply_patch packet for NEW audit-only native files; never write them.

No parent project mutation. Raw i1C nominal TOP-view land is a source-backed
engineering draft; drill/joint/sample fit remain held. Reruns refuse targets.
"""
import copy
import difflib
import json
import re
import sys
import uuid
from pathlib import Path

AUDIT = Path(__file__).resolve().parent
RAWFP = 'Orin_Candidates:TDK_i1C_6Pin_TOP_rev6_DRAFT'
REPO = AUDIT.parents[1]
KICAD = Path('C:/Program Files/KiCad/9.0/share/kicad')
NS = uuid.UUID('80e1b506-f74a-4e81-a5aa-a9bb15264fe0')

class Q(str):
    pass

def parse(raw):
    stack = []
    for t in re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+', raw):
        if t == '(':
            v = []
            if stack: stack[-1].append(v)
            else: root = v
            stack.append(v)
        elif t == ')': stack.pop()
        else: stack[-1].append(Q(json.loads(t)) if t.startswith('"') else t)
    assert not stack
    return root

def dump(v):
    if isinstance(v, list): return '(' + ' '.join(map(dump, v)) + ')'
    return json.dumps(str(v)) if isinstance(v, Q) else str(v)

def kids(v, key): return [x for x in v[1:] if isinstance(x, list) and x[0] == key]
def kid(v, key): return next(iter(kids(v, key)), None)
def uid(name): return Q(str(uuid.uuid5(NS, name)))
def f(v): return format(float(v), '.5f').rstrip('0').rstrip('.') or '0'
def effects(size=1.27, hide=False, justify=None):
    out = ['effects', ['font', ['size', f(size), f(size)]]]
    if justify: out.append(['justify', *justify])
    if hide: out.append(['hide', 'yes'])
    return out
def prop(name, val, x, y, hidden=False, size=1.27):
    return ['property', Q(name), Q(val), ['at', f(x), f(y), '0'], effects(size, hidden)]

def standard(lib, name):
    root = parse((KICAD / 'symbols' / (lib + '.kicad_sym')).read_text(encoding='utf-8'))
    out = copy.deepcopy(next(x for x in kids(root, 'symbol') if x[1] == name))
    assert kid(out, 'extends') is None, 'Resolve inherited symbols explicitly'
    out[1] = Q(lib + ':' + name)
    return out

rawlib = parse((REPO / 'PCB/_physical_closure_20261010/Converter_Raw_Candidates.kicad_sym').read_text())
raw = copy.deepcopy(next(x for x in kids(rawlib, 'symbol') if x[1] == 'I1C2W010A120V-001-R_RAW'))
raw[1] = Q('Orin_Candidates:I1C2W010A120V-001-R_RAW')
for sub in kids(raw, 'symbol'):
    for p in kids(sub, 'pin'):
        if kid(p, 'number')[1] == '2': kid(p, 'name')[1] = Q('VIN-')
        if kid(p, 'number')[1] == '4': kid(p, 'name')[1] = Q('VOUT-')
for p in kids(raw, 'property'):
    if p[1] == 'Footprint': p[2] = Q(RAWFP)
    if p[1] == 'Datasheet': p[2] = Q('https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i1c_spec.pdf')

def header(name, right):
    pins = []
    for n, label, y in [('1', '+', 2.54), ('2', '-', -2.54)]:
        pins.append(['pin', 'passive', 'line', ['at', f(5.08 if right else -5.08), f(y), '180' if right else '0'], ['length', '2.54'],
                     ['name', Q(label), effects(1)], ['number', Q(n), effects(1)]])
    return ['symbol', Q('Orin_Candidates:' + name), ['pin_names', ['offset', '1.016']], ['in_bom', 'yes'], ['on_board', 'yes'],
            prop('Reference', 'J', 0, 7.62), prop('Value', name, 0, -7.62),
            ['symbol', Q(name + '_0_1'), ['rectangle', ['start', '-2.54', '5.08'], ['end', '2.54', '-5.08'], ['stroke', ['width', '.254'], ['type', 'default']], ['fill', ['type', 'background']]]],
            ['symbol', Q(name + '_1_1'), *pins]]

libs = [raw, header('IN_1720796', True), header('OUT_1720796', False), standard('Device', 'C'), standard('Device', 'C_Polarized'), standard('Device', 'R'), standard('power', 'PWR_FLAG')]
rootid = uid('root')
doc = ['kicad_sch', ['version', '20250114'], ['generator', Q('eeschema')], ['generator_version', Q('9.0')], ['uuid', rootid], ['paper', Q('A3')],
       ['title_block', ['title', Q('MOD2 ORIN 12V DAUGHTERCARD - SOURCE DRAFT')], ['date', Q('2026-10-12')], ['rev', Q('DRAFT-12V')], ['comment', '1', Q('NOMINAL RAW LAND DRAFT / NOT FOR FABRICATION / KEEP ORIN DISCONNECTED')]],
       ['lib_symbols', *libs]]

def instance(libid, ref, value, x, y, footprint='', mpn='', maker='', physical=True):
    lib = next(v for v in libs if v[1] == libid)
    s = ['symbol', ['lib_id', Q(libid)], ['at', f(x), f(y), '0'], ['unit', '1'], ['exclude_from_sim', 'no'], ['in_bom', 'yes' if physical else 'no'], ['on_board', 'yes' if physical else 'no'], ['dnp', 'no'], ['uuid', uid(ref)]]
    # Deliberately spacious instance fields; no multi-line manufacturer strings.
    if ref.startswith('C') or ref.startswith('R'):
        s += [prop('Reference', ref, x+7.62, y-2.54), prop('Value', value, x+10.16, y+2.54, size=1.0)]
    else: s += [prop('Reference', ref, x, y-17.78), prop('Value', value, x, y-13.97, size=1.0)]
    s += [prop('Footprint', footprint, x, y, True), prop('Datasheet', next((p[2] for p in kids(lib, 'property') if p[1]=='Datasheet'), '~'), x,y,True), prop('Manufacturer', maker,x,y,True), prop('MPN',mpn,x,y,True)]
    for sub in kids(lib,'symbol'):
        for p in kids(sub,'pin'): s.append(['pin', kid(p,'number')[1], ['uuid',uid(ref+'pin'+str(kid(p,'number')[1]))]])
    s.append(['instances', ['project', Q('Orin_12V_Daughtercard_DRAFT'), ['path', Q('/'+str(rootid)), ['reference',Q(ref)], ['unit','1']]]])
    doc.append(s)

headerfp='Orin_Candidates:PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012'
instance('Orin_Candidates:IN_1720796','J1','INPUT + / - (F6 upstream)',40.64,101.6,headerfp,'1720796','Phoenix Contact')
instance('Orin_Candidates:OUT_1720796','J2','OUTPUT 12V / GND',373.38,101.6,headerfp,'1720796','Phoenix Contact')
instance('Orin_Candidates:I1C2W010A120V-001-R_RAW','U1','i1C2W010A120V-001-R',198.12,101.6,RAWFP,'I1C2W010A120V-001-R','TDK-Lambda')
for ref,value,x,lib,mpn in [('C1','220uF 50V',86.36,'C_Polarized','UPW1H221MPD6'),('C2','10uF 100V',116.84,'C','C3225X7R2A106K250AC'),('C3','10uF 100V',147.32,'C','C3225X7R2A106K250AC'),('C4','330uF 50V',241.3,'C_Polarized','UPW1H331MPD'),('C5','10uF 100V',276.86,'C','C3225X7R2A106K250AC'),('C6','10uF 100V',312.42,'C','C3225X7R2A106K250AC')]:
    instance('Device:'+lib,ref,value,x,121.92,'Capacitor_THT:CP_Radial_D10.0mm_P5.00mm' if lib=='C_Polarized' else 'Capacitor_SMD:C_1210_3225Metric',mpn,'Nichicon' if lib=='C_Polarized' else 'TDK')
instance('Device:R','R1','0R FIT = ON',167.64,121.92,'Resistor_SMD:R_0603_1608Metric','RC0603JR-070RL','Yageo')
instance('power:PWR_FLAG','#FLG01','PWR_FLAG',60.96,93.98,physical=False)
instance('power:PWR_FLAG','#FLG02','PWR_FLAG',60.96,139.7,physical=False)
# Standard passive capacitor and resistor pins are at +/-3.81 local Y.
counter = 0
def wire(a,b):
    global counter
    counter += 1
    doc.append(['wire',['pts',['xy',*map(f,a)],['xy',*map(f,b)]],['stroke',['width','0'],['type','default']],['uuid',uid('w'+str(counter))]])
def junction(x,y): doc.append(['junction',['at',f(x),f(y)],['diameter','0'],['color','0','0','0','0'],['uuid',uid('j'+str(x)+','+str(y))]])
def label(name,x,y): doc.append(['label',Q(name),['at',f(x),f(y),'0'],effects(1.27,justify=['left','bottom']),['uuid',uid(name)]])
def text(txt,x,y,size=1.27): doc.append(['text',Q(txt),['exclude_from_sim','no'],['at',f(x),f(y),'0'],effects(size,justify=['left','top']),['uuid',uid(txt)]])

yin=93.98; yg=139.7
# Input first wire and output wire enter opposite schematic-facing header sides.
wire((45.72,99.06),(60.96,99.06));wire((60.96,99.06),(60.96,yin))
xs=[60.96,86.36,116.84,147.32,182.88]
for a,b in zip(xs,xs[1:]): wire((a,yin),(b,yin))
outxs=[213.36,241.3,276.86,312.42,353.06]
for a,b in zip(outxs,outxs[1:]): wire((a,yin),(b,yin))
wire((353.06,yin),(353.06,99.06));wire((353.06,99.06),(368.3,99.06))
wire((45.72,104.14),(60.96,104.14));wire((60.96,104.14),(60.96,yg))
wire((353.06,yg),(353.06,104.14));wire((353.06,104.14),(368.3,104.14))
gxs=[60.96,86.36,116.84,147.32,167.64,182.88,213.36,241.3,276.86,312.42,353.06]
for a,b in zip(gxs,gxs[1:]): wire((a,yg),(b,yg))
for x in [86.36,116.84,147.32,241.3,276.86,312.42]:
    wire((x,yin),(x,118.11));wire((x,125.73),(x,yg));junction(x,yin);junction(x,yg)
for x in [182.88,213.36]: wire((x,109.22),(x,yg));junction(x,yg)
wire((182.88,101.6),(167.64,101.6));wire((167.64,101.6),(167.64,118.11));wire((167.64,125.73),(167.64,yg));junction(167.64,yg)
doc.append(['no_connect',['at','213.36','101.6'],['uuid',uid('trim-open')]])
label('VIN_FUSED',60.96,yin);label('VOUT_12V',337.82,yin);label('COMMON_RETURN',78.74,yg)
text('SUPPORTED MOD2 DAUGHTERCARD / NON-ISOLATED / 12V DEFAULT',30.48,25.4,2)
text('Source candidate only. Maker rev6 TOP-view nominal raw land assigned; finished-hole/joint/sample-fit HOLD.',30.48,33.02)
text('F6 (PCB-A) must be fitted upstream. No new bypass feed. INPUT and OUTPUT require distinct coding.',30.48,39.37)
text('U1 pin5 OPEN = nominal12V. NO19V resistor fitted or authorized. No sense pin on this suffix.',30.48,45.72)
text('Local INPUT parts: C1 bulk; C2/C3 ceramic nearest raw VIN pins. Do not rely on remote PCB-A caps.',30.48,55.88)
text('Local OUTPUT parts: C4 bulk; C5/C6 ceramic nearest raw VOUT pins. Review total attached capacitance.',220.98,55.88)
text('R1 populated0R grounds negative enable. Compute ON with fused main supply; independent of actuator E-stop.',30.48,158.75)
text('Input/output minus tied locally. Solid ground plane beneath U1; quiet enable return. No GPIO drives enable.',30.48,165.1)
text('Effective MLCC capacitance, ESR/ripple, inrush/fuse, hot current, EMC and supported mechanical assembly HOLD.',30.48,171.45)
text('U1 nominal12V overall envelope11.52-12.48V. Exact carrier voltage/polarity unqualified: KEEP ORIN DISCONNECTED.',30.48,177.8)
text('12V x5A conservative planning screen=60W. Not a hardware output limiter; branch ampacity remains unqualified.',30.48,184.15)
text('Mechanical allocation70x95mm only; no layout/current paths fabricated. Four supported M3 mounts required.',30.48,190.5)
text('Mates1777833, ferrules, coding and short supported harnesses are external assembly parts, not shown board BOM.',30.48,196.85)

def emit_add(path, content):
    assert path.resolve().is_relative_to(AUDIT.resolve())
    assert not path.exists(), f'Refuse overwrite: {path}'
    return '*** Add File: '+path.as_posix()+'\n'+'\n'.join('+'+line for line in content.splitlines())+'\n'

symbolfile=['kicad_symbol_lib',['version','20231120'],['generator',Q('kicad_symbol_editor')],*copy.deepcopy(libs[:3])]
for v in kids(symbolfile,'symbol'): v[1]=Q(str(v[1]).split(':')[-1])
fp_src=REPO/'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power.pretty/PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012.kicad_mod'
targets=[(AUDIT/'Orin_12V_Daughtercard_DRAFT.kicad_sch',dump(doc)+'\n'),(AUDIT/'Orin_Candidates.kicad_sym',dump(symbolfile)+'\n'),
         (AUDIT/'Orin_12V_Daughtercard_DRAFT.kicad_pro',json.dumps({'meta':{'filename':'Orin_12V_Daughtercard_DRAFT.kicad_pro','version':1}},indent=2)+'\n'),
         (AUDIT/'Orin_Candidates.pretty'/fp_src.name,fp_src.read_text()),
         (AUDIT/'fp-lib-table','(fp_lib_table (version 7) (lib (name "Orin_Candidates") (type "KiCad") (uri "${KIPRJMOD}/Orin_Candidates.pretty") (options "") (descr "Audit-only header and nominal i1C land; fit/process HOLD")))\n'),
         (AUDIT/'sym-lib-table','(sym_lib_table (version 7) (lib (name "Orin_Candidates") (type "KiCad") (uri "${KIPRJMOD}/Orin_Candidates.kicad_sym") (options "") (descr "Audit-only raw i1C / logical headers")))\n')]
if __name__=='__main__':
    if sys.argv[1:] == ['--emit-patch']:
        packet=''.join(emit_add(p,c) for p,c in targets)
    elif sys.argv[1:] == ['--emit-review-patch']:
        # Explicit opt-in preview for this author's audit files; apply_patch still
        # checks actual context. No filesystem writes occur in this helper.
        packet=''
        for p,c in targets:
            assert p.resolve().is_relative_to(AUDIT.resolve())
            before=p.read_text()
            diff=list(difflib.unified_diff(before.splitlines(),c.splitlines(),n=2,lineterm=''))[2:]
            if diff:
                packet+='*** Update File: '+p.as_posix()+'\n'+'\n'.join('@@' if ln.startswith('@@') else ln for ln in diff)+'\n'
    else: raise SystemExit('Use --emit-patch or --emit-review-patch; helper never writes files')
    print('*** Begin Patch\n'+packet+'*** End Patch')
