// Authorized working-project edits are performed only by actual MCP tools.
import {Client} from 'file:///C:/Users/Kartik/.codex/tools/kicad-mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/index.js';
import {StdioClientTransport} from 'file:///C:/Users/Kartik/.codex/tools/kicad-mcp/node_modules/@modelcontextprotocol/sdk/dist/esm/client/stdio.js';
import {readFile, writeFile, readdir} from 'node:fs/promises';
import {createWriteStream} from 'node:fs';
import {execFileSync} from 'node:child_process';
import {dirname,join,resolve} from 'node:path';
import {fileURLToPath} from 'node:url';
const out=dirname(fileURLToPath(import.meta.url));
const project=resolve(out,'../AMR_Power_Safety_A/AMR_Power_Safety_A');
const install='C:/Users/Kartik/.codex/tools/kicad-mcp';
const plan=JSON.parse(await readFile(join(out,process.argv[2]),'utf8'));
const reads=new Set(['get_schematic_component','get_schematic_pin_locations','list_schematic_components','list_schematic_labels','list_schematic_wires','get_schematic_view','get_schematic_view_region','export_schematic_pdf','run_erc','get_sheet_properties']);
const writes=new Set(['set_schematic_property_position','batch_set_schematic_property_positions','add_schematic_net_label','delete_schematic_net_label','move_schematic_net_label','add_schematic_wire','delete_schematic_wire','edit_schematic_component','set_sheet_property','move_schematic_component','rotate_schematic_component']);
for(const op of plan.operations){
  if(!reads.has(op.name)&&!writes.has(op.name)) throw Error(`Unapproved tool: ${op.name}`);
  const path=resolve(project,op.sheet);
  if(dirname(path)!==project || !path.endsWith('.kicad_sch')) throw Error('Invalid sheet path');
  op.args={...op.args,schematicPath:path};
}
// Completed write plans are not idempotent; preserve their evidence and never replay.
let alreadyLogged=false;
try { await readFile(join(out,`${plan.id}-calls.json`)); alreadyLogged=true; }
catch (error) { if(error.code!=='ENOENT') throw error; }
if(alreadyLogged && plan.operations.some(op=>writes.has(op.name)))
  throw Error('This write plan already has an execution log. Do not replay completed repairs.');
async function unlocked(){
  if((await readdir(project)).some(n=>n.endsWith('.lck'))) throw Error('Active KiCad lock');
  const editors=execFileSync('powershell.exe',['-NoProfile','-Command',"Get-Process eeschema,pcbnew -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Name; exit 0"],{windowsHide:true,encoding:'utf8'});
  if(editors.trim()) throw Error('KiCad editor is open');
}
await unlocked();
const client=new Client({name:'amr-sheet-by-sheet-repair',version:'1.0'});
const transport=new StdioClientTransport({command:'C:/Program Files/nodejs/node.exe',args:[join(install,'dist/index.js')],cwd:install,env:{...process.env,KICAD_PYTHON:join(install,'.venv/Scripts/python.exe'),PYTHONNOUSERSITE:'1',KICAD_MCP_LOG_LEVEL:'error',KICAD_INTERACTIVE_SCHEMATIC:'0',KICAD_GUI_DRIVER_ENABLE:'0'},stderr:'pipe'});
const log=createWriteStream(join(out,`${plan.id}-stderr.log`));transport.stderr?.pipe(log);
let timer;
const ready=new Promise((yes,no)=>{timer=setTimeout(()=>no(Error('Backend startup timeout')),180000);transport.stderr?.on('data',b=>{if(b.toString().includes('KiCAD MCP SERVER READY')){clearTimeout(timer);yes();}})});
const records=[];
try{
  await client.connect(transport,{timeout:180000});await ready;
  console.log(`Connected to ${JSON.stringify(client.getServerVersion())}`);
  for(const op of plan.operations){
    if(writes.has(op.name)) await unlocked();
    const result=await client.callTool({name:op.name,arguments:op.args},undefined,{timeout:180000});
    const record={name:op.name,args:op.args,content:[],isError:!!result.isError};
    for(const block of result.content??[]){
      if(block.type==='image'){
        const path=join(out,op.image??`${plan.id}-${records.length}.png`);
        await writeFile(path,Buffer.from(block.data,'base64'));
        record.content.push({type:'image',path});console.log(`${op.name}: ${path}`);
      }else{record.content.push(block);if(block.type==='text') console.log(`${op.name}: ${block.text}`)}
    }
    records.push(record);await writeFile(join(out,`${plan.id}-calls.json`),JSON.stringify(records,null,2));
    if(result.isError||record.content.some(b=>b.type==='text'&&(/^(Failed|Error|ERC failed)/i.test(b.text)||b.text.includes('"success": false'))))throw Error(`Tool failed: ${op.name}`);
  }
}finally{clearTimeout(timer);await client.close();log.end()}
