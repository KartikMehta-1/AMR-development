const {inv,box,hit,valid}=require('./find-branch-poses.cjs');
const held=Object.keys(inv).filter(r=>!['F6','F8','RSH3','J4'].includes(r));
function point(p,q){let a=p.rotation*Math.PI/180;return{x:p.x+q.x*Math.cos(a)+q.y*Math.sin(a),y:p.y-q.x*Math.sin(a)+q.y*Math.cos(a)}}
function dist(a,b){return Math.hypot(a.x-b.x,a.y-b.y)}
let lists={};for(let ref of ['F6','F8','RSH3','J4']){lists[ref]=[];for(let x=150;x<258;x+=2)for(let y=155;y<199;y+=2)for(let rotation of [0,90,180,270]){let p={x,y,rotation};if(!valid(ref,p,held))continue;let b=box(ref,p);if(ref==='J4'&&Math.min(b.l-20,260-b.r,b.t-20,200-b.b)>3)continue;lists[ref].push(p)}}
let best=[];for(let j of lists.J4)for(let s of lists.RSH3){if(hit(box('J4',j),box('RSH3',s),1))continue;let cost=dist({x:200.82,y:186.12},point(s,{x:-2.985,y:-.635}))+dist(point(s,{x:2.985,y:.635}),point(j,{x:-5,y:0}));best.push({J4:j,RSH3:s,cost});}best.sort((a,b)=>a.cost-b.cost);best=best.slice(0,100);
let res=[];for(let b of best)for(let f of lists.F6){if(hit(box('F6',f),box('J4',b.J4),1)||hit(box('F6',f),box('RSH3',b.RSH3),1))continue;let inf=dist({x:73.85,y:98.625},point(f,{x:0,y:0}))+dist(point(f,{x:9.92,y:0}),{x:180.5,y:178.5});res.push({...b,F6:f,inboundPlusOutgoing:inf,total:inf+b.cost});}res.sort((a,b)=>a.total-b.total);console.log('COMBINED',JSON.stringify(res.slice(0,10)));
