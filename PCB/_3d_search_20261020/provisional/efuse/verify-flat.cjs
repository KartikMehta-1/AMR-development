// Regression: nested WRL transforms displaced terminal centres in native KiCad.
// Read the emitted mesh, not the generator's boxes. Units are legacy 2.54 mm.
const fs=require('fs'),path=require('path'),assert=require('assert/strict');
const s=fs.readFileSync(path.join(__dirname,'TI_YWP0012A_PROVISIONAL.wrl'),'utf8');
assert(!/\bTransform\s*\{/.test(s),'native-safe mesh must have no nested transform');
const shapes=[...s.matchAll(/# ([\w-]+)\s+Shape\s*\{.*?point\s*\[([^\]]+)\]/gs)];
assert.equal(shapes.length,14);
const actual=new Map(shapes.map(([,n,p])=>{
  const v=p.trim().split(/[\s,]+/).map(Number);assert(v.every(Number.isFinite));
  const lo=[0,1,2].map(i=>Math.min(...v.filter((_,j)=>j%3===i))*2.54);
  const hi=[0,1,2].map(i=>Math.max(...v.filter((_,j)=>j%3===i))*2.54);
  return[n,{lo,hi,c:lo.map((x,i)=>(x+hi[i])/2)}];
}));
function near(a,b){assert(Math.abs(a-b)<1e-7,`${a} != ${b}`);}
const body=actual.get('max-body');
[2.471,1.758,.291].forEach((x,i)=>near(body.hi[i]-body.lo[i],x));
near(body.hi[2],.376);near(body.lo[2],.085);
const xy=[[-1.06,.675],[-1.06,.225],[-1.06,-.225],[-1.06,-.675],[-.476,-.45],[.476,-.45],[1.06,-.675],[1.06,-.225],[1.06,.225],[1.06,.675],[.476,.45],[-.476,.45]];
xy.forEach((p,i)=>{const b=actual.get('terminal-'+(i+1));p.forEach((x,j)=>near(b.c[j],x));near(b.lo[2],0);near(b.hi[2],.085);});
console.log(JSON.stringify({flatMesh:true,terminalCentres:12,bodyDimensions:true,association:'identity'}));
