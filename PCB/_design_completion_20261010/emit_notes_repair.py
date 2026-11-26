"""Native explanatory-note/field repair packet; patch output only."""
import runpy
from pathlib import Path
T=runpy.run_path(str(Path(__file__).resolve().parents[2]/'PCB/_readability_cleanup_20261008/layout_tools.py'))
notes={
'UI MOTION / AUTOMATIC ACTUATOR POWER':'''UI MOTION / AUTOMATIC ACTUATOR POWER

DESIGN IN PROGRESS - NOT FOR FABRICATION

Panel: Main, E-stop, STM Reset, Orin request. UI controls MOTION only.
STM owns drive; Orin owns arm. IDEC XW1E-BV412MR mushroom: Sheet 07.

Main ON + emergency released + inhibits LOW restores actuator POWER.
Emergency removes power independently; release never grants permission.
Fresh acknowledged UI Enable required; no stale replay after reset/reconnect.

K4/K6 self-hold/start removed; J9.5/.8 unused. Reset pair J8 -> J10 retained.
U13 health buffer, 470-ohm remote EOL; physical qualification remains open.
Existing STM boots enabled: firmware commissioning HOLD, deferred by user.''',
'HARDWIRED DRIVE EMERGENCY STOP':'''HARDWIRED DRIVE EMERGENCY STOP

Panel IDEC XW1E-BV412MR: one independent NC contact dedicated to drive.
J9.3 feed -> NC -> J9.4 DRIVE_ESTOP_OK_POS. Press/open removes coil power
independently of STM, Orin and UI. Panel supported, not PCB-A mounted.

Release restores POWER if inhibit LOW; UI Disable stops motion, not power.
NC duty and actual suppressed release/endurance require qualification.
Returned voltage and separate auxiliary NO do not prove contact integrity.''',
'HARDWIRED ARM EMERGENCY STOP':'''HARDWIRED ARM EMERGENCY STOP

Same IDEC XW1E-BV412MR mushroom; SECOND independent NC dedicated to arm.
J9.6 feed -> NC -> J9.7 ARM_ESTOP_OK_POS is coil/control voltage, NOT
arm load power or GPIO. Press/open removes coil power independently.

Release restores POWER, not permission. Orin owns UI arm stop/hold/Enable.
NC duty and suppressed release/endurance require qualification.
Auxiliary NO/EOL remains a separate floating status circuit, not proof of NC.''',
'RELAY TURN-OFF VOLTAGE SUPPRESSION':'''RELAY TURN-OFF VOLTAGE SUPPRESSION

D4 SMAJ24CA is bidirectional suppression across the K3 coil; it limits the
turn-off spike without an ordinary slow-release flyback substitution.
Catalog supply + clamp screen: 14.7 + 38.9 = 53.6V; Q2 PMV280ENEA is 100V.
R5 is a 0.75W 1206 high-power part for negative coil-node stress as well.

These are static selection screens, not measured waveforms or release time.
Validate inductive energy, repetition, overshoot and emergency interruption.''',
'SEPARATE ORIN AND USB POWER SUPPLIES':'''SEPARATE ORIN AND USB POWER SUPPLIES

MOD2 is the supported TDK i1C daughtercard interface, NOT its raw six pins.
19V is a capacity-planning setpoint; 12/19V actual setting awaits carrier
identity. Keep Orin disconnected until its input and polarity are established.
RSH3 = 10mohm, four-terminal WSK2512; U7 measures Orin voltage/current.
Adapter EN/PGOOD pins5/6 remain NC; shutdown precedes main OFF.

MOD3 is the supported TDK i6A adapter; 5V +/-1% required. Converter 8A
reserve does not increase U9 nominal 6A hub limit. RSH4 = 5mohm; U8 monitors.
USB_5V is separate from LOGIC_5V and Orin USB VBUS; no backfeed permitted.
U9 R45=33.2k0.1%: OV nominal5.184V, static range about5.087-5.325V.
This is NOT a guaranteed5.25V clamp. Hub/cable/inrush/thermal gates remain.''',
'J9 HARDWIRED MAIN / EMERGENCY':'''J9 HARDWIRED MAIN / EMERGENCY

J9 pins: main1/2; driveNC3/4; armNC6/7; 5/8 unused. No start/self-hold.
IDEC XW1E-BV412MR: integral 2NC + 1NO, 22mm panel /40mm red head.
One panel-supported mushroom; screw terminals, NOT PCB-A BOM.
Separate floating NO/EOL uses J8.17/.18, never the battery coil loops.
Release restores POWER, not motion. Actual DC duty/release remains HOLD.
Main feed can remain live with mainOFF; physical harness release HOLD.''',
'P4 AUXILIARY WINDOW / SUPPLY VALIDITY DRAFT':'''P4 AUXILIARY WINDOW / SUPPLY VALIDITY DRAFT

Remote PCB-C: floating NO with 470-ohm1% EOL across contact. R63=4701%.
NO A-side EOL; broken harness must read HIGH/open. Do not join J8.18 to
C display/LED ground J8.2/.5: doing so masks an auxiliary return break.
Released1.65V; pressed/short0V; open3.3V; window0.825-2.475V nominal.
Closed contact approx7mA; released current3.5mA. OPEN contact sees only
about1.65V, below IDEC3V/5mA reference: low-level reliability remains HOLD.
U10 outputs + U11 A30 RESET_N form AUX_HEALTHY_NODE, pull-up100k.
U13 Schmitt buffer drives R60/Q12 AND R71/Q13 on AUX_HEALTHY_DRIVE.
U11 falling threshold3.08V,200ms; rising corner approx3.189V.
Static normal-rail logic margin improved; full-temperature proof NOT complete.
Below1.65V buffer undefined. Sweep brownout and opto/receiver leakage/CTR.
R64/C33 filter is NOT qualified cable ESD/short-to-battery protection.'''
}
parts=[]
for file in ['AMR_Power_Safety_A','03_drive_safety','04_arm_safety','06_regulators_logic','07_connectors']:
 r,e=T['load'](file+'.kicad_sch')
 for _,a in e:
  if a[0]=='text':
   for prefix,value in notes.items():
    if str(a[1]).startswith(prefix):a[1]=T['Quoted'](value);break
  if a[0]=='symbol':
   for p in T['children'](a,'property'):
    if p[1] not in ['Reference','Value']:
     effects=T['child'](p,'effects')
     if T['child'](effects,'hide') is None:effects.append(['hide','yes'])
  if a[0]=='label' and str(a[1]) in ['AUX_HEALTHY_DRIVE','AUX_HEALTHY_NODE','LOGIC_3V3','PACK_NEG'] and T['child'](a,'at')[3]=='180':
   T['justify'](a,'right','bottom')
 parts.append(T['emit'](file+'.kicad_sch',r,e))
print('*** Begin Patch\n'+''.join(parts)+'*** End Patch')
