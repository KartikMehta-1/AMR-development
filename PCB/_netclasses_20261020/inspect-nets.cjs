const fs=require('fs');
function parse(s){const t=s.match(/"(?:\\.|[^"\\])*"|[()]|[^\s()]+/g);let i=0;function r(){let v=t[i++];if(v!=='(')return v.startsWith('"')?JSON.parse(v):v;const a=[];while(t[i]!==')'){if(i>=t.length)throw Error('unbalanced');a.push(r());}i++;return a;}return r();}
const a=parse(fs.readFileSync(process.argv[2],'utf8'));
const child=(a,k)=>a.find(x=>Array.isArray(x)&&x[0]===k);
for(const n of child(a,'nets').slice(1)) console.log(JSON.stringify({name:child(n,'name')[1],nodes:n.filter(x=>Array.isArray(x)&&x[0]==='node').map(x=>child(x,'ref')[1]+'.'+child(x,'pin')[1])}));
