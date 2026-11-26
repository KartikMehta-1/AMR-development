# Native library qualification — 2026-10-30

Scope: source/placement preparation only. Readback plus disposable native renders are accepted below; no manufactured fit, thermal or energizing test. Scratch project: library-qualification/Library_Qualification.kicad_pro. All native creation and changes through Konnect. Stock library search preceded custom creation.

## TPS56837RPAR / RPA0010A

Texas Instruments SLVSGM3B January2024 RevB, pin table4-1 p3; package drawing4224047/A January2018 pp31-33 in evidence/tps56837.pdf. Symbol AMR_CostMigration:TPS56837RPAR; footprint AMR_CostMigration:TI_RPA0010A_VQFN-HR_3x3mm. Package bottom view p31 is mirrored into component-top-view footprint per maker LAND PATTERN p32. Pin1 is upperleft side (left row from top tobottom1,2,3,4); top-left edge10,bottom-leftedge5,bottom-rightedge7. No genericEP.

| Lead | Function | Symbol number/name/type | Copper pad local X/Y mm and WxH mm | View/evidence |
|---|---|---|---|---|
|1|EN|1/EN/input|1:-1.4,-0.75;0.6x0.25|Componenttop, makerp32|
|2|FB|2/FB/input|2:-1.4,-0.25;0.6x0.25|Componenttop, makerp32|
|3|AGND|3/AGND/power_in|3:-1.4,+0.25;0.6x0.25|Componenttop, makerp32|
|4|PG|4/PG/open_collector|4:-1.4,+0.75;0.6x0.25|Componenttop, makerp32|
|5|SS|5/SS/passive|5:-0.93,+1.4;0.25x0.6|Componenttop, makerp32|
|6|SW|6/SW/power_out|6:+0.37,+0.85;0.25x1.7|Componenttop, makerp32|
|7|BOOT|7/BOOT/passive|7:+0.87,+1.4;0.25x0.6|Componenttop, makerp32|
|8|VIN comb land|8/VIN/power_in|8 backbone:+0.95,-0.65;0.4x2.1; three same8 armscenter+1.325 atY-0.75,-0.25,+0.25;0.75x0.25|Componenttop, makerp32; union copper samefunction|
|9|PGND land|9/PGND/power_in|9:-0.21,-0.65;0.4x2.1|Componenttop, makerp32|
|10|MODE|10/MODE/input|10:-0.93,-1.4;0.25x0.6|Componenttop, makerp32|

Counts:10physicalelectricalleads,10symbolpins,13copperpadprimitives (3extra same8 arms),4F.Paste-onlyapertures for6/9,17totalpadobjects,0mechanical. Pads6/9 stencil split per p33 approx89% area. Maker small corner rounds preserved on simple lands; backbone8 square interiorcorners are union equivalent nominal copper geometry. Paste-on8 primitives union must be independently checked before fabrication. No thermalvia/EPinvented. get_symbol_info/get_footprint_info readback accepted everyfunction/count/coordinate/layer. Disposable board PNG viewed actualpadunion andpin1indicator; scratch symbol rendered and corrected from initial crowded grounds to final separateleftsidegrounds. Re-embeddedwith update_symbols_from_library; scratch readback confirmed finalnewpositions. Models absent fornewTPS/inductor/holder and remainexplicit3Dcoveragehold.

## Keystone3557-2 ATO holder with separate Littelfuse0287 elements

Exact holder drawing3557-2 RevC02/24/2015 from evidence/keystone-3557-2-revC.pdf (Farnell primarymakerdrawing mirror https://www.farnell.com/cad/2292153.pdf). Two clips have two legsperclip; nonpolarized. Symbol Device:Fuse pins1,2. Footprint AMR_CostMigration:Keystone_3557-2_ATO_19.81x6.73mm.

| Physical leg | Function | Symbol/pad | X/Y mm | View/evidence |
|---|---|---|---|---|
|Left upper|ClipA|1/passive/1|-6.735,-1.70|Componenttop RevCmountingdetail|
|Left lower|ClipA|1/passive/1|-6.735,+1.70|Componenttop RevCmountingdetail|
|Right upper|ClipB|2/passive/2|+6.735,-1.70|Componenttop RevCmountingdetail|
|Right lower|ClipB|2/passive/2|+6.735,+1.70|Componenttop RevCmountingdetail|

Counts4physicallegs,2symbolpins,4copperpads,2duplicatepads,0mechanicalpegs. Drill1.70mm (maker1.60MIN); pad2.8mm; pitch13.47x3.40mm; body19.81x6.73,height7.37mm. get_footprint_info readback and disposable board render accepted. No mirror hazard for nonpolarizedtwo-terminal assembly. Holder30A catalog ceiling is not a PCB thermalrating; branchmax15A unchangedprovisional. ATO fullfuse installedaccessheight and retentionremainmechanicalhold. FLR178.6165 was rejected for unresolvedsnaplatch/1.6mm compatibility.

## Wurth744325330 WE-HCI1050

Evidence/we-744325330-maker-mirror.pdf manufacturerRev3.5 2014-09-16;2nonpolarizedterminals. AMR_CostMigration:Wurth_744325330_WE-HCI1050; Device:L.

| Lead | Function | Symbol/pad | X/Y mm; WxH | View/evidence |
|---|---|---|---|---|
|Left|SW side|1/passive/1|-3.825,0;3.85x4.0|Componenttop, makerRecommendedland|
|Right|Output side|2/passive/2|+3.825,0;3.85x4.0|Componenttop, makerRecommendedland|

Counts2physical,2symbol,2pads,0duplicates,0mechanical. Interpadgap3.8mm,centerpitch7.65mm. Conservativebody10.7mmsquarecoversold10.2+/-0.5mm. Readback exact and disposable render accepted; nonpolarized. Wrong e14 downloadnamed we-744325330-e14.pdf containsADP7105 and is rejected as evidence.


## 2026-10-31 independent corrections and additional assets

Keystone3557-2 courtyard corrected to+/-10.45x+/-3.9mm, enclosing its19.81x6.73mm body. Wurth744325330 courtyard corrected to+/-6.0x+/-5.6mm, enclosing conservative10.7mm body. Copper lands unchanged; prior pad-envelope-only courtyards were invalid for body placement.

TPS56837 customland has13explicit filled F.Mask polygon/rectangle openings expanded0.07mm around each COPPER primitive. Native supported mask graphics used because pad-mask-margin API absent; copper/paste-only windows untouched. Actual scratch Gerber audit confirms13regions and15pasteflashes. TRUE minimum maskweb0.085mm diagonal corners1/10 and4/5;0.11mm is parallel-land gap only. Meets publishedPCBPower0.08capability with small margin but below0.10guideline; vendor DFM/stencil/process confirmation HOLD. This is not a global mask setting or fabricated copper pad workaround.

CONNFLY DS1013-20SSIB1-B-0 and40 customlands:20/40uniquePTHpads,2.54mm pitch androw spacing,1.02mm drills,1.7mm pads; maker RevG2018 body33/58.4x9.1mm. Conservativecourtyard includesbodytolerance. PROJECTDEFINED PCB TOP view: squarepad1at0,0 upperleft;2at0,2.54;odd/even pairsright. Bottom+y silkVmarksKEY side only, not dimensioned physical key-slot geometry. Maker does not number contacts. NEW DS1016-20MA2BB/40MA2BB matched harness contract; wire-entry/matingface mirror/continuity/current/strain-relief/fit HOLD, notdropinMolex. ExactMPNfields and existinglogicalnets preserved onJ8/J10 (idc-graph-review.jsonPASS). Independent footprintreadbackPASS; modelsabsent ratherthanoldMolexbodyreused.

Canonical AMR_CostMigration LM51551DSSR andSTPS20L60CT symbols recreated throughKonnect from independentcandidateMCPreadback.13controllerpins:1BIAS2VCC3GATE4PGND5CS6COMP7AGND8FB9SS10RT11PGOOD12UVLO_EN13EP_AGND; diode1A1/3A2/2K_TAB. Exactpinpositions/types matchcandidate; nativeplacement stillpending.

Canonical TI_CSD18540Q5B_MakerLand createdthroughKonnectfromcandidateacceptedpad recipe.17padobjects:4uniqueS/Glands,5same-numberdrain copperpieces groupedpad5,8paste-onlywindows without electricalnumber. Exactpadlist andunorderedgraphics readback equalscandidate; sourceTI CSD18540Q5BRevB p9. Physicalpin1lowerright,4upperright,drain5–8left; no genericTDSONland assumedexact. Modelsabsent; process/paste/mask/thermalqualification remains HOLD. Controller uses exact stock DSS0012B WSON12land only aftercandidateprimarydrawingcomparison, not a genericfootprintguess.
