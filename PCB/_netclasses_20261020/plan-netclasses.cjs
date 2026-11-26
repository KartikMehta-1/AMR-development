// Read-only native inspection plus authored assignment plan; never writes KiCad files.
const fs=require('fs');
function parse(s){const t=s.match(/"(?:\\.|[^"\\])*"|[()]|[^\s()]+/g);let i=0;function r(){let v=t[i++];if(v!=='(')return v.startsWith('"')?JSON.parse(v):v;const a=[];while(t[i]!==')'){if(i>=t.length)throw Error('unbalanced');a.push(r());}i++;return a;}return r();}
const root=parse(fs.readFileSync(process.argv[2],'utf8'));
const names=new Set();
function walk(a){if(!Array.isArray(a))return;if(a[0]==='net'&&a.length===2&&typeof a[1]==='string'&&a[1])names.add(a[1]);if(a[0]==='net'&&a.length===3&&typeof a[2]==='string'&&a[2])names.add(a[2]);for(const x of a)walk(x);}walk(root);
function classify(n){
 if(n.startsWith('unconnected-'))return 'Default';
 const leaf=n.split('/').pop().split('{slash}').pop();
 if(leaf==='PACK_NEG')return 'RETURN_UNSIZED';
 if(['PACK_RAW_POS','PACK_FUSED_POS','MASTER_CONTACT_OUT_POS','SYS_BUS_POS'].includes(leaf))return 'PWR_MAIN_UNSIZED';
 if(['DRIVE_FUSED_POS','DRIVE_SW_POS'].includes(leaf))return 'PWR_DRIVE_UNSIZED';
 if(leaf==='ARM_CONV_FUSED_POS')return 'PWR_ARM_IN_UNSIZED';
 if(['ARM_7V5_UNSW_POS','ARM_RELAY_OUT_POS','ARM_SHUNT_OUT_POS','ARM_PWR_OUT_POS'].includes(leaf))return 'PWR_ARM_OUT_UNSIZED';
 if(leaf==='ORIN_CONV_FUSED_POS')return 'PWR_ORIN_IN_UNSIZED';
 if(['ORIN_CONV_OUT_POS','ORIN_PWR_POS'].includes(leaf))return 'PWR_ORIN_OUT_UNSIZED';
 if(leaf==='USB_AUX_FUSED_POS')return 'PWR_USB_IN_UNSIZED';
 if(['USB_5V','HUB_SWITCH_OUT_POS','HUB_5V_PROT'].includes(leaf))return 'PWR_USB_OUT_UNSIZED';
 if(leaf==='LOGIC_CONV_FUSED_POS')return 'PWR_LOGIC_IN_UNSIZED';
 if(['LOGIC_5V','LOGIC_3V3'].includes(leaf))return 'PWR_LOGIC_OUT_UNSIZED';
 if(['PCB_B_5V_PROT','PANEL_5V_PROT'].includes(leaf))return 'PWR_AUX5V_UNSIZED';
 if(['MAIN_CTRL_FUSED_POS','MAIN_SW_CMD_POS','SAFETY_MON_FUSED_POS','DRIVE_ESTOP_OK_POS','ARM_ESTOP_OK_POS','K1_COIL_LOW','K3_COIL_LOW','K5_COIL_LOW'].includes(leaf))return 'SAFETY_COIL_UNSIZED';
 if(leaf==='LM2596_SW'||/^Net-\(MOD3-(CBOOT|RBOOT)\)$/.test(n))return 'SWITCH_LOCAL_UNSIZED';
 if(/SHUNT_KELVIN_[PN]$|SENSE_DIV$/.test(leaf)||/^Net-\(U[1278]-(Vbus|Vin[+-])\)$/.test(n))return 'SENSE_ANALOG';
 if(leaf==='FB_LOCAL'||n==='Net-(R91-Pad2)'||/^Net-\(U[569]-(ILIM|ILM|DVDT|OVLO)\)$/.test(n)||leaf==='USB_HUB_EN_UVLO'||/^Net-\(MOD3-RT\)$/.test(n)||/AUX_REF_(HI|LO)$|ESTOP_AUX_FILTER$/.test(leaf))return 'SENSE_ANALOG';
 return 'CONTROL_SIGNAL';
}
const plan=[...names].sort().map(net=>({net,netclass:classify(net)}));
const result={stage:'GROUPING_ONLY_NOT_ROUTING_APPROVAL',settings:{trace_width:0.2,clearance:0.2,via_diameter:0.6,via_drill:0.3},netCount:plan.length,classes:[...new Set(plan.map(x=>x.netclass))].filter(x=>x!=='Default').sort(),assignments:plan};
if(result.netCount!==144)throw Error('Unexpected current board net count: '+result.netCount);
if(process.argv[3])fs.writeFileSync(process.argv[3],JSON.stringify(result,null,2)+'\n');
console.log(JSON.stringify(result));
