// Preliminary external-copper screen, not an IPC-2152 or manufacturing approval.
const assert = require('node:assert/strict');
const rho = 1.724e-8 * (1 + 0.00393 * (70 - 20)); // ohm m, copper at 70 C
const thermal = (i, t) => Math.pow(i / (0.048 * Math.pow(10, 0.44)), 1 / 0.725) * 0.0254 ** 2 / t;
// thickness t in mm; length mm; result width mm.
const dropWidth = (i, t, len, drop) => rho * (len / 1000) * i / (t / 1000) / drop * 1000;
const rows = [
 ['Main trunk stress case',30,100,0.05],
 ['Drive stress case',15,100,0.05],
 ['Arm converter input screen',7.5,100,0.05],
 ['Arm 7.5 V output ceiling',5,100,0.025],
 ['Orin input 90 W / (0.85 x 11 V)',90/(0.85*11),100,0.05],
 ['Orin output reserve at 11.52 V',90/11.52,100,0.025],
 ['USB converter input 40 W / (0.85 x 11 V)',40/(0.85*11),100,0.05],
 ['USB converter output reserve',8,100,0.025],
 ['USB protected path nominal limit only',6,100,0.025],
 ['Logic converter input 10 W / (0.80 x 11 V)',10/(0.8*11),100,0.05],
 ['Logic 5 V stage goal',2,100,0.025],
 ['PCB-B protection screening case',1.5,100,0.025],
 ['Panel protection screening case',1,100,0.025],
 ['Monitor 3.3 V reserve',0.1,100,0.015],
 ['Safety/control screening case',2,100,0.05],
];
assert.ok(Math.abs(thermal(2,0.035)-0.78144)<0.00001);
assert.ok(Math.abs(dropWidth(1,0.035,100,0.025)-2.3575)<0.01);
for (const [name,i,l,d] of rows) {
 const vals=[0.035,0.070].map(t=>{
   const heat=thermal(i,t), volt=dropWidth(i,t,l,d);
   // Reserve 20% width loss to screen PCB Power's stated trace tolerance.
   const chosen=Math.ceil(Math.max(heat,volt,0.2)/0.8*4)/4;
   const resistance=rho*(l/1000)/((chosen*0.8/1000)*(t/1000));
   assert.ok(i*resistance<=d+1e-12);
   assert.ok(chosen*0.8+1e-12>=heat);
   return {thermal_mm:+heat.toFixed(3),drop_mm:+volt.toFixed(3),nominal_mm:chosen,drop_mV:+(i*resistance*1000).toFixed(2)};
 });
 console.log(JSON.stringify({name,current_A:+i.toFixed(3),one_oz:vals[0],two_oz:vals[1]}));
}
// Via DC-only screen: 1.6 mm barrel, 0.3 mm finished hole, 20 um plating.
const viaR=rho*0.0016/(Math.PI*(0.00017**2-0.00015**2));
console.log(JSON.stringify({via_ohms:viaR,via_1A_mW:viaR*1000,tests:'PASS'}));
