// Read-only saved-board inventory; no protected KiCad files are written.
const fs=require('fs'),path=require('path');
const boardArg=process.argv.indexOf('--board');
if(boardArg>=0&&!process.argv[boardArg+1])throw Error('--board requires a path');
const board=path.resolve(boardArg>=0?process.argv[boardArg+1]:'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb');
const tokens=fs.readFileSync(board,'utf8').match(/"(?:\\.|[^"\\])*"|[()]|[^\s()]+/g);let i=0;
function read(){const t=tokens[i++];if(t!=='(')return t.startsWith('"')?JSON.parse(t):t;const a=[];while(tokens[i]!==')'){if(i>=tokens.length)throw Error('unbalanced');a.push(read());}i++;return a;}
const root=read(),fps=root.filter(a=>Array.isArray(a)&&a[0]==='footprint');
const rows=fps.map(f=>{const props=f.filter(a=>Array.isArray(a)&&a[0]==='property');const ref=props.find(a=>a[1]==='Reference')?.[2];const models=f.filter(a=>Array.isArray(a)&&a[0]==='model').map(m=>({path:m[1],hidden:m.some(a=>Array.isArray(a)&&a[0]==='hide')}));return {reference:ref,uuid:f.find(a=>Array.isArray(a)&&a[0]==='uuid')?.[1],footprint:f[1],models};});
const groups={};for(const r of rows){const k=r.footprint;groups[k]??={footprint:k,refs:[],modelPaths:[]};groups[k].refs.push(r.reference);for(const m of r.models)if(!groups[k].modelPaths.includes(m.path))groups[k].modelPaths.push(m.path);}
const roots={KIPRJMOD:path.dirname(board),KICAD9_3DMODEL_DIR:'C:/Program Files/KiCad/9.0/share/kicad/3dmodels',KICAD10_3DMODEL_DIR:'C:/Users/Kartik/AppData/Local/Programs/KiCad/10.0/share/kicad/3dmodels'};
for(const r of rows)for(const m of r.models){m.resolved=m.path.replace(/\$\{([^}]+)\}/g,(s,k)=>roots[k]||s);m.fileExists=fs.existsSync(m.resolved);}
const summary={board,footprints:fps.length,withAssociation:rows.filter(r=>r.models.length).length,withoutAssociation:rows.filter(r=>!r.models.length).map(r=>r.reference),broken:rows.filter(r=>r.models.some(m=>!m.fileExists)).map(r=>r.reference),groups:Object.values(groups)};
console.log(JSON.stringify(summary,null,2));
if(process.argv.includes('--details'))console.log(JSON.stringify(rows));
