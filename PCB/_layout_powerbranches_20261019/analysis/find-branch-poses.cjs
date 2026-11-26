const fs=require('fs');
const snap=JSON.parse(fs.readFileSync('PCB/_layout_phase1_20261017/native-main-reopened.json')).snapshots.before;
const poses=JSON.parse(fs.readFileSync('PCB/_layout_powerbranches_20261019/analysis/live-poses.json'));
const inv=Object.fromEntries(poses.map(p=>[p.reference,p]));
function box(ref,p=inv[ref]) {let pts=snap.graphics[ref].graphics.filter(g=>g.layer==='F.CrtYd').flatMap(g=>g.points);let a=p.rotation*Math.PI/180;pts=pts.map(q=>({x:p.x+q.x*Math.cos(a)+q.y*Math.sin(a),y:p.y-q.x*Math.sin(a)+q.y*Math.cos(a)}));return {l:Math.min(...pts.map(q=>q.x)),r:Math.max(...pts.map(q=>q.x)),t:Math.min(...pts.map(q=>q.y)),b:Math.max(...pts.map(q=>q.y))};}
function hit(a,b,m=.35){return a.l<b.r+m&&a.r>b.l-m&&a.t<b.b+m&&a.b>b.t-m;}
function valid(ref,p,held=Object.keys(inv).filter(r=>r!==ref)){let a=box(ref,p);return a.l>=20.5&&a.r<=259.5&&a.t>=20.5&&a.b<=199.5&&!held.some(r=>hit(a,box(r)));}
for(let ref of ['F6','F8','RSH3','J4']){let out=[];for(let x=150;x<259;x+=2)for(let y=155;y<199;y+=2)for(let rotation of [0,90,180,270]){let p={x,y,rotation};if(valid(ref,p)){let a=box(ref,p);let score=ref==='F6'?Math.hypot(x+9.92-180.5,y-178.5):ref==='F8'?Math.hypot(x+9.92-234.5,y-167.15):ref==='RSH3'?Math.hypot(x-200.82,y-186.12):Math.min(a.l-20,260-a.r,a.t-20,200-a.b)+Math.hypot(x-211,y-190)*.2;out.push({...p,box:a,score});}}out.sort((a,b)=>a.score-b.score);console.log(ref,JSON.stringify(out.slice(0,12)));}
module.exports={snap,inv,box,hit,valid};
