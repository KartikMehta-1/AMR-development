// Independent saved-project check, no protected-file writes.
const fs=require('fs'),path=require('path'),crypto=require('crypto');
const dir=path.resolve('PCB/AMR_Power_Safety_A/AMR_Power_Safety_A');
const backup=path.resolve('PCB/_netclasses_20261020/backup');
const filename='AMR_Power_Safety_A.kicad_pro';
const before=JSON.parse(fs.readFileSync(path.join(backup,filename),'utf8'));
const after=JSON.parse(fs.readFileSync(path.join(dir,filename),'utf8'));
const plan=JSON.parse(fs.readFileSync('PCB/_netclasses_20261020/assignments.json','utf8'));
const fail=[];
const bn=before.net_settings,an=after.net_settings;
const bd=bn.classes.find(c=>c.name==='Default'),ad=an.classes.find(c=>c.name==='Default');
if(JSON.stringify(bd)!==JSON.stringify(ad))fail.push('Default class changed');
const classes=new Map(an.classes.map(c=>[c.name,c]));
for(const name of plan.classes){const c=classes.get(name);if(!c){fail.push('missing '+name);continue;}for(const [k,v] of Object.entries(plan.settings)){const nativeKey=k==='trace_width'?'track_width':k;if(c[nativeKey]!==v)fail.push(name+' '+nativeKey+' mismatch');}}
if(classes.size!==plan.classes.length+1)fail.push('unexpected class count');
const patterns=an.netclass_patterns||[];
for(const a of plan.assignments){const matches=patterns.filter(x=>x.pattern===a.net);if(a.netclass==='Default'){if(matches.length)fail.push('NC assigned '+a.net);}else if(matches.length!==1||matches[0].netclass!==a.netclass)fail.push('assignment mismatch '+a.net);}
if(patterns.length!==117)fail.push('unexpected assignment count '+patterns.length);
delete before.net_settings;delete after.net_settings;
if(JSON.stringify(before)!==JSON.stringify(after))fail.push('changes outside net_settings');
const bcopy={...bn},acopy={...an};delete bcopy.classes;delete acopy.classes;delete bcopy.netclass_patterns;delete acopy.netclass_patterns;
if(JSON.stringify(bcopy)!==JSON.stringify(acopy))fail.push('other net_settings changed');
const hash=f=>crypto.createHash('sha256').update(fs.readFileSync(f)).digest('hex');
const changed=[];function scan(d){for(const f of fs.readdirSync(d,{withFileTypes:true})){const full=path.join(d,f.name);if(f.isDirectory())scan(full);else{const rel=path.relative(backup,full);const current=path.join(dir,rel);if(!fs.existsSync(current)||hash(full)!==hash(current))changed.push(rel);}}}scan(backup);
if(changed.length!==1||changed[0]!==filename)fail.push('unexpected native-file changes '+changed.join(','));
const result={passed:fail.length===0,failures:fail,classes:classes.size,exactAssignments:patterns.length,intentionalDefault:27,changedNativeFiles:changed,boardSha256:hash(path.join(dir,'AMR_Power_Safety_A.kicad_pcb')),projectSha256:hash(path.join(dir,filename))};
fs.writeFileSync('PCB/_netclasses_20261020/verification.json',JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result));if(fail.length)process.exitCode=1;
