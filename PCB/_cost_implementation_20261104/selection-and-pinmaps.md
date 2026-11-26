# Implemented cost selections and pin mapping

Prototype design migration, 4 November2026. No purchase or hardware qualification.

|References|Selected MPN|Footprint / remarks|
|---|---|---|
|R43|YageoRT0805BRD0727K4L|27.4k0.1%,25ppm/K,0.125W; existing0805|
|R44,R46|YageoRT0805BRD0710KL|10k samefamily; existing0805|
|R45|YageoRT0805BRD0733K2L|33.2k samefamily; existing0805|
|R47,R49|VishayCRCW08051K00FKEA|1k1%,control positions; existing0805|
|R48|VishayCRCW0805100KFKEA|100k1%,control position; existing0805|
|L5|BournsSRP1265A-3R3M|3.3uH; existing maker-based SRP1265A land, reused package model|
|MOD3|TI TPS56836RPAR|SameRPA0010A physical pins/passives; Out-of-Audio light-load mode|
|K1|HongfaHFV16-P/12-HST|New8-lead footprint; four logical terminals|
|K3,K5|HongfaHFKW/012-1ZW|New5-lead SPDT footprint; NC4 unused, NO5|
|F1|Littelfuse0299030.TXN + Keystone3555-2|Onboard MAXI30A32V fuse plus holder; both bought parts required|
|U14|TI TPS259824LNRGER retained|8A cheapercandidate rejected: worse thermal/current margin;90W/11V reserve exceeds8A before losses|

## Mechanical pin acceptance

Manufacturer-authored sources: [HongfaHFKW2025Rev2](https://source.hongfa.com/Uploads/Product/PDF/HFKW_en.pdf), p4; [HongfaHFV162025Rev1](https://source.hongfa.com/Uploads/Product/PDF/HFV16_en.pdf), p4; [Keystone3555-2RevC](https://www.farnell.com/cad/2017761.pdf); [BournsSRP1265A](https://www.bourns.com/docs/product-datasheets/srp1265a.pdf). Relay maker PCB drawings are BOTTOM views, reflected to TOP for KiCad. Extra rotation/translation below preserve practical old origin conventions, not old hole locations.

|Part|Maker lead/function|Symbol pin|Final footprint TOP X,Y mm|Drill mm|
|---|---|---|---|---|
|K1|30 COM three leads|30|(-3.8,0),(0,0),(3.8,0)|2.4|
|K1|87 NO three leads|87|(-17.9,-3.8),(-17.9,0),(-17.9,3.8)|2.4|
|K1|85 coil low|85|(-9.55,8.4)|2.2|
|K1|86 coil positive convention|86|(-9.55,-8.4)|2.2|
|K3/K5|1 coil positive convention|1|(-2.5,-5)|1.5|
|K3/K5|2 coil low|2|(-2.5,5)|1.5|
|K3/K5|3 COM|3|(0,0)|1.5|
|K3/K5|5 NO|5|(-12.7,-5)|1.5|
|K3/K5|4 NC unused|4|(-12.7,5)|1.5|
|F1|Raw-positive clip two leads|1|(-14.68,0),(-6.35,0)|3.86|
|F1|Fused-positive clip two leads|2|(6.35,0),(14.68,0)|3.86|
|L5|Unpolarized terminals|1,2|(-5.55,0),(5.55,0)|SMD3.1x5.0|

K1 has8physical pads/4symbol terminals: six power leads produce four intentional duplicate-pad entries, plus two coil leads. K3/K5 each5physical pads/5symbol pins; NC4 explicitly no-connect. F1 has4physical pads/2symbol terminals with2intentional duplicate-pad entries. No mechanical-only holes added. K1 holes lie within maker2.3+0.2/-0 load and2.1+0.2/-0 coil ranges. HFKW1.5 within1.4+0.2/-0. F1 finishedhole3.86+/-0.05 is maker requirement; confirm fabrication drill tolerance. Connect all parallel high-current leads with suitable copper in later routing.

All new relay/fuse models are explicitly marked manufacturer-drawing ENVELOPE_PROVISIONAL, not exact vendor STEP or fit qualification. F1 envelope includes installed fuse and access must remain available. Shared L4/L5 model represents identical SRP1265A package geometry only; L4 electrical33uH is unchanged.

## Preserved behavior and holds

Schematic graph is identical after mapping old K3/K5 output4 to physicalNO5; no emergency bypass or UI behavior change. K3/K5 retain Q2/Q4 PMV280ENEA and SMAJ24CA suppression.14.6+38.9=53.5V static drain screen below100V; actual pulse-energy/overshoot/release validation pending. HFKW full-pack continuous coil operation screened only at<=60C local air; do not claim85C operation at14.6V. K1 retains Q1/SS16 flyback; no unsuppressed release-time claim.

R43–R46 apply to USB U9, not Orin U14.25ppm resistors slightly widen UV/OV corners; USB guaranteed5.25V cutoff was already unclosed and remains a hold. L5 screen at14.6V,5V8A,500kHz gives about9.25A peak at-20%L, versus30A20%-drop reference; AC/core loss requires prototype thermal validation. Main30A MAXI fault/inrush/selectivity, hot carry, source lead protection and available battery fault current remain release holds. No fuse rating increase.

Indicative fitted-component budget changes from approximately10400 to8300–8500INR beforeGST, including holder+fuse and retaining U14. Approximately2000INR net reduction; not a checkout quote. Fabrication, assembly, freight, spares and harness remain excluded.
