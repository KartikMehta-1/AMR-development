// Original provisional visualization assets. Reads canonical board; writes only here.
// No protected KiCad design, library, settings, or GUI mutation.
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');
const assert = require('assert/strict');
const out = __dirname;
const board = path.resolve(out, '../../../AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb');
const sha = b => crypto.createHash('sha256').update(b).digest('hex');
const boardBytes = fs.readFileSync(board);
// Saved-file inspection is necessary: MCP library readback does not prove a placed
// copy's local pad registration; live IPC is not the saved source in this packet.
const tokens = boardBytes.toString('utf8').match(/"(?:\\.|[^"\\])*"|[()]|[^\s()]+/g);
let pos = 0;
function sexp() {
  const t = tokens[pos++];
  if (t !== '(') return t.startsWith('"') ? JSON.parse(t) : t;
  const a = [];
  while (tokens[pos] !== ')') { assert(pos < tokens.length); a.push(sexp()); }
  pos++; return a;
}
const root = sexp(); assert.equal(pos, tokens.length);
const child = (a, k) => a.find(x => Array.isArray(x) && x[0] === k);
const children = (a, k) => a.filter(x => Array.isArray(x) && x[0] === k);
const footprints = children(root, 'footprint');
const fp = ref => footprints.find(f => children(f, 'property').some(p => p[1] === 'Reference' && p[2] === ref));
const registrations = {};
for (const ref of ['J8', 'J10', 'J3']) {
  const f = fp(ref); assert(f, ref);
  registrations[ref] = {footprint: f[1], pose: child(f, 'at').slice(1).map(Number),
    pads: children(f, 'pad').map(p => ({number:p[1], type:p[2],
      xy:child(p, 'at').slice(1,3).map(Number)}))};
}
const MM_PER_VRML_UNIT = 2.54; // KiCad VRML legacy unit is 0.1 inch.
const dark = [0.10, 0.12, 0.15], silver = [0.70, 0.72, 0.74], amber = [0.8, 0.42, 0.05];
function box(label, size, center, color, transparency=0, role='nominal_geometry') {
  assert(size.every(v => Number.isFinite(v) && v > 0));
  assert(center.every(Number.isFinite));
  return {label, size, center, color, transparency, role};
}
function header(ref, cols, A, B, C) {
  const p = registrations[ref].pads.filter(p => p.number);
  assert.equal(p.length, cols*2);
  const centers = [];
  for (let c=0; c<cols; c++) for (let r=0; r<2; r++) {
    const n = String(c*2+r+1), pad=p.find(p=>p.number===n);
    const expected=[c*2.54,r*2.54];
    assert(pad && pad.xy.every((v,i)=>Math.abs(v-expected[i])<1e-7));
    centers.push({number:n, xy:[expected[0],-expected[1]]});
  }
  assert(Math.abs((cols-1)*2.54-A)<1e-8);
  const x=A/2, y=-1.27, floor=10.90-7.60;
  const end=(B-C)/2, side=(8.20-6.35)/2;
  const items=[
    box('BASE_FLOOR', [B,8.20,floor], [x,y,floor/2], dark),
    box('END_LEFT', [end,8.20,7.60], [-2.44+end/2,y,floor+7.60/2], dark),
    box('END_RIGHT', [end,8.20,7.60], [A+2.44-end/2,y,floor+7.60/2], dark),
    box('SIDE_POS_Y', [C,side,7.60], [x,y+8.20/2-side/2,floor+7.60/2], dark),
    box('SIDE_NEG_Y', [C,side,7.60], [x,y-8.20/2+side/2,floor+7.60/2], dark),
    // Translucent box makes the specified lock envelope visible without inventing
    // a latch shape or claiming it is solid throughout this bounding region.
    box('LOCK_ENVELOPE_NOT_SOLID', [B,9.75,10.90], [x,y,5.45], amber,0.88,'conservative_bounding_envelope')
  ];
  const tip=floor+6.75, bottom=-2.90;
  for (const p of centers) items.push(box('PIN_'+p.number,[0.65,0.65,tip-bottom],
    [...p.xy,(tip+bottom)/2],silver));
  return {ref,mpn:cols===10?'90130-1120':'90130-1140',kind:'simplified_open_shroud',
    source:'Molex SDA-90130 PSD001 CA4 sheets1/2; nominal mm', items, pins:centers,
    dimensions:{A,B,C,core_depth:8.20,outer_lock_envelope:9.75,height:10.90,
      cavity_depth:6.35,cavity_height:7.60,floor,pin_square:0.65,pin_tip_z:tip,tail:2.90},
    omitted:['latch contour','pin tips/chamfers','molded feet and recesses','mating cable housing and service volume'],
    acceptance:'PROVISIONAL_VISUALIZATION_ONLY'};
}
function microfit() {
  const p=registrations.J3.pads;
  assert.deepEqual(p.filter(p=>p.number).map(p=>[p.number,...p.xy]),[['1',0,0],['2',3,0]]);
  const holes=p.filter(p=>p.type==='np_thru_hole').map(p=>p.xy).sort((a,b)=>a[0]-b[0]);
  assert.deepEqual(holes,[[-3,-1.96],[6,-1.96]]);
  // The drawing dimensions an outer envelope, not all cavity wall thicknesses.
  // Use a visibly translucent envelope, never guessed plastic cavity geometry.
  const items=[box('OUTER_BODY_ENVELOPE_NOT_SOLID',[9.65,4.37,9.90],
    [1.50,0.285,4.95],dark,0.40,'nominal_bounding_envelope')];
  for (const n of [1,2]) items.push(box('TAIL_'+n,[0.64,0.64,3.18],[(n-1)*3,0,-1.59],silver));
  return {ref:'J3',mpn:'43650-0215',kind:'envelope_and_solder_tails_only',
    source:'Molex SD-43650-006 F1 sheet1, exact finish-A selection',items,
    pins:[{number:'1',xy:[0,0]},{number:'2',xy:[3,0]}],
    peg_centers_only:[[-3,1.96],[6,1.96]],
    dimensions:{body_length:9.65,body_depth:4.37,height:9.90,pin_square:0.64,tail:3.18,pitch:3.00},
    omitted:['all cavity walls/opening and above-body contacts','plastic pegs: actual diameter/length not established',
      'latch projection/undercut','molded standoffs, tapered edges, retention kinks','mating housing and cable/service envelope'],
    acceptance:'PROVISIONAL_ENVELOPE_ONLY_NO_PEG_OR_CAVITY_FIT_CLAIM'};
}
const models=[header('J8',10,22.86,27.74,25.90),header('J10',20,48.26,53.14,51.30),microfit()];
function vrml(m) {
  let s='#VRML V2.0 utf8\n# ORIGINAL PROVISIONAL visualization, not manufacturer CAD.\n';
  s+='# Flat absolute vertices in KiCad 0.1-inch units (mm divided by 2.54).\n';
  s+='# No Transform nodes: avoids observed native nested-translation scaling failure.\n';
  s+=`WorldInfo { title "${m.mpn} PROVISIONAL" info [ "${m.acceptance}" ] }\n`;
  for (const b of m.items) {
    const vertices=[];
    for (const x of [-1,1]) for (const y of [-1,1]) for (const z of [-1,1]) {
      vertices.push([x,y,z].map((sign,i)=>+( (b.center[i]+sign*b.size[i]/2)/MM_PER_VRML_UNIT ).toFixed(12)));
    }
    const quads=[[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];
    const tris=quads.flatMap(([a,b,c,d])=>[[a,b,c],[a,c,d]]);
    s+=`# ${b.label} (${b.role})\n`;
    s+=`Shape { appearance Appearance { material Material { diffuseColor ${b.color.join(' ')} transparency ${b.transparency} } }\n`;
    s+=` geometry IndexedFaceSet { ccw TRUE solid TRUE convex TRUE\n coord Coordinate { point [\n`;
    s+=vertices.map(v=>'  '+v.join(' ')+',').join('\n')+'\n ] }\n coordIndex [\n';
    s+=tris.map(t=>'  '+t.join(' ')+ ' -1,').join('\n')+'\n ] } }\n';
  }
  return s;
}
const report={board,board_sha256:sha(boardBytes),units:'source geometry mm; absolute mesh vertices mm divided by 2.54',
  mesh_encoding:'flat IndexedFaceSet, no Transform nodes',mm_per_vrml_unit:MM_PER_VRML_UNIT,
  association:{offset_mm:[0,0,0],rotate_deg:[0,0,0],scale:[1,1,1]},
  coordinate_contract:'model X = footprint-local X; model Y = -footprint-local Y; Z positive above PCB',models:[]};
for (const m of models) {
  m.filename=`Molex_${m.mpn}_${m.ref}_PROVISIONAL.wrl`;
  const data=vrml(m); fs.writeFileSync(path.join(out,m.filename),data);
  const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
  for (const b of m.items) for(let i=0;i<3;i++) {
    lo[i]=Math.min(lo[i],b.center[i]-b.size[i]/2);hi[i]=Math.max(hi[i],b.center[i]+b.size[i]/2);
  }
  report.models.push({...m,bytes:Buffer.byteLength(data),sha256:sha(data),bounds_mm:{min:lo,max:hi}});
}
assert.equal(sha(fs.readFileSync(board)),sha(boardBytes),'canonical source changed during generation');
fs.writeFileSync(path.join(out,'registration.json'),JSON.stringify(registrations,null,2)+'\n');
fs.writeFileSync(path.join(out,'geometry.json'),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify(report.models.map(m=>({file:m.filename,bytes:m.bytes,pins:m.pins.length,bounds:m.bounds_mm})),null,2));
