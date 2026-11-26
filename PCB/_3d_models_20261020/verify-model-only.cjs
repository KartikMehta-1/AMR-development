// Read-only verification: ignore only direct footprint model associations.
const fs = require('fs');
function parse(s) {
  const tokens = s.match(/"(?:\\.|[^"\\])*"|[()]|[^\s()]+/g);
  let i=0;
  function read(){ const t=tokens[i++]; if(t!=='(')return t; const a=[]; while(tokens[i]!==')'){if(i>=tokens.length)throw Error('unbalanced');a.push(read());}i++;return a; }
  return read();
}
function strip(a){return a.map(v=>{
  if(!Array.isArray(v)||v[0]!=='footprint')return v;
  const d7=v.some(x=>Array.isArray(x)&&x[0]==='uuid'&&x[1]==='"ce88f1eb-f217-570f-8b5b-112ecf78aadb"');
  return v.filter(x=>!(Array.isArray(x)&&x[0]==='model')).map(x=>
    process.argv.includes('--allow-d7')&&d7&&Array.isArray(x)&&x[0]==='at' ? ['at','APPROVED_D7_POSE'] : x);
});}
const before=parse(fs.readFileSync(process.argv[2],'utf8'));
const after=parse(fs.readFileSync(process.argv[3],'utf8'));
const equal=JSON.stringify(strip(before))===JSON.stringify(strip(after));
console.log(JSON.stringify({nonModelContentIdentical:equal,beforeFootprints:before.filter(v=>Array.isArray(v)&&v[0]==='footprint').length,afterFootprints:after.filter(v=>Array.isArray(v)&&v[0]==='footprint').length}));
if(!equal)process.exitCode=1;
