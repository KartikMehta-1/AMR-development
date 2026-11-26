# Drive branch width reduction screen — 3 November 2026

## Current working choice — 6mm with a20C rise budget

Kartik's follow-up accepted moving to **6.0mm nominal F.Cu main runs** for F3 fused output -> K3 power contacts -> J2 positive, using a revised **20C allowable self-heating rise** for this drive-power corridor. Retain15A stress current,70um minimum finished outer-copper assumption,20% width-loss allowance, and approximately40mm combined uniform-conductor screen. This decision applies to this corridor, not all power nets or the shared return.

The same preliminary model estimates15.62C rise for6mm nominal/4.8mm screened etched width. With the provisional60C local baseline, using copper resistance at approximately75.62C gives approximately37.52mV drop over40mm, below the existing50mV conductor budget. Local baseline temperature, actual drive current/peaks, contacts, pad neck-downs, fuse-pad bridge, return path, fault-energy coordination and hardware thermal/drop validation remain open. This is a provisional routing choice, not a15A board rating or manufacturing release.

No KiCad track or netclass was changed by the assistant. Kartik performs the routing manually; existing tracks require explicit width edits rather than merely changing the toolbar. Refill/save/DRC and updated geometric readback are required after editing.

## Earlier comparison under the10C rise target — retained as history

The earlier recommendation was8.0mm nominal F.Cu main runs under a10C rise target. The calculations below document that comparison; the6mm/20C working choice above supersedes its recommendation and its instruction to retain8mm. No KiCad modifications were made.

## Evidence and assumptions

- Live IPC stackup readback: F.Cu and B.Cu0.070mm, four copper layers. Fabricator-guaranteed minimum finished copper is still a procurement assumption, not proven by KiCad settings.
- Current trace query: DRIVE_FUSED_POS has13.932mm of power-track centreline, including3.4mm of5mm-wide bridge between the duplicated fuse-output pads. DRIVE_SW_POS has21.222mm of main-track centreline; its0.25mm low-current branch is excluded. Combined existing main centreline approximately35.154mm.
- The existing11.25mm tracks terminate with broad overlapping ends rather than exactly at K3 pad centres. These centreline lengths are layout estimates, not exact effective electrical path lengths. Use40mm for the comparison and recheck final geometry after editing.
-15A continuous stress case;60C local air;10C rise target; copper resistivity at70C2.062766e-8ohm-m. Actual drive running/startup/stall/regenerative current remains unknown. A15A fuse is not a15A instantaneous current limiter.
- Same legacy IPC-2221 external-trace fit as `../PCB_A_ROUTING_SIZE_SCREEN.md`: I=0.048*rise^0.44*area_mil2^0.725. This is a preliminary comparison, not an IPC-2152/four-layer thermal simulation.
- Retain20% width-loss allowance: nominal8mm is screened as6.4mm finished etched width; copper thickness remains70um minimum assumption. No benefit from parallel layers, zones, contact conduction or inner-plane thermal spreading is credited.

The model requires6.29282mm etched width for15A/10C, or7.86602mm nominal including the width-loss allowance. Round upward to8.0mm. At40mm the voltage-drop requirement is less restrictive than the thermal screen, unlike the previous100mm11.25mm result.

|Nominal width mm|Screened minimum width mm|Model rise C|Drop mV at15A/40mm|Copper loss W at15A/40mm|
|---:|---:|---:|---:|---:|
|11.25|9.0|5.55|19.65|0.295|
|8.0|6.4|9.73|27.63|0.414|
|6.0|4.8|15.62|36.84|0.553|
|5.0|4.0|21.10|44.20|0.663|

These rows describe uniform main conductors only. The existing5mm fuse-pad bridge, pad neck-downs, thermal spokes, relay/fuse/terminal contact resistance and full-current return need individual review. Do not treat the uniform8mm row as an acceptance result for those different geometries. Fuse clearing-energy coordination and hot prototype thermal/drop checks remain open. Retain8mm instead of choosing6mm solely for appearance while the existing10C rise target is unchanged.

## Manual next step and verification

Kartik may set the main drive routing width to8mm, retaining the two separate nets on either side of K3. Toolbar width changes do not resize existing segments: use track Properties/native width editing for those main segments only. Keep unrelated small-signal branches unchanged. Route directly to the intended K3 contact pads, then save/refill and run native DRC; remeasure actual copper and check current entry/exit geometry before finalizing. Saved-file DRC from the preceding photo review excluded these then-unsaved placements/tracks and is not validation of this proposed change.

Read-only calculations reproduced the project equations and checked both thermal and drop constraints:8mm's screened6.4mm width exceeds6.29282mm;27.63mV is below50mV.6mm fails the retained10C rise screen. No electrical simulation, manufacturing release, hardware energizing or native design mutation occurred.

Primary method/limitations: [NVE high-current PCB conductor application note](https://www.nve.com/Downloads/SB-00-083_Precision_High_Current_Sensing_Over_PCB_Traces.pdf). Current quantities come from live Konnect trace/stackup readback in this interaction.
