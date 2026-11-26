// Original simplified VRML visualization. No protected KiCad writes.
const fs=require('fs'),path=require('path'),assert=require('assert/strict');
const boxes=[];
function box(name,c,s,color){assert(s.every(v=>v>0));boxes.push({name,c,s,color});}
// TI4228640/A04/2022: max outline2.471x1.758,total seating height0.376.
// Terminal height0.085 is midpoint of0.07..0.10; body top uses max height.
box('max-body',[0,0,(.085+.376)/2],[2.471,1.758,.376-.085],[.85,.43,.08]);
const pads=[[-1.06,-.675,.2,.25],[-1.06,-.225,.2,.2],[-1.06,.225,.2,.2],[-1.06,.675,.2,.25],[-.476,.45,.5,.5],[.476,.45,.5,.5],[1.06,.675,.2,.25],[1.06,.225,.2,.2],[1.06,-.225,.2,.2],[1.06,-.675,.2,.25],[.476,-.45,.5,.5],[-.476,-.45,.5,.5]];
pads.forEach(([x,y,w,h],i)=>box('terminal-'+(i+1),[x,-y,.0425],[w,h,.085],[.7,.7,.73]));
// Visual pin1 mark only; not manufacturer marking artwork.
box('index-visual',[-1.08,.72,.3761],[.08,.08,.0002],[.1,.1,.1]);
assert.equal(pads.length,12);assert.equal(boxes[0].s[0],2.471);
let out='#VRML V2.0 utf8\n# ORIGINAL PROVISIONAL visualization, not supplier CAD or manufacturing geometry.\n# Flat absolute vertices in KiCad legacy units (2.54 mm); no transforms.\n';
for(const b of boxes){
  const v=[[0,0,0],[1,0,0],[1,1,0],[0,1,0],[0,0,1],[1,0,1],[1,1,1],[0,1,1]]
    .map(p=>p.map((x,i)=>(b.c[i]+(x-.5)*b.s[i])/2.54));
  out+=`# ${b.name}\nShape { appearance Appearance { material Material { diffuseColor ${b.color.join(' ')} } } geometry IndexedFaceSet { solid TRUE\ncoord Coordinate { point [\n${v.map(p=>p.map(x=>x.toFixed(12)).join(' ')).join(',\n')}\n] }\ncoordIndex [0,3,2,1,-1, 4,5,6,7,-1, 0,1,5,4,-1, 1,2,6,5,-1, 2,3,7,6,-1, 3,0,4,7,-1] } }\n`;
}
fs.writeFileSync(path.join(__dirname,'TI_YWP0012A_PROVISIONAL.wrl'),out);
console.log(JSON.stringify({parts:boxes.length,terminals:pads.length,bodyXY:[2.471,1.758],zMax:.3762,association:'scale1 rotation0 offset0'}));
