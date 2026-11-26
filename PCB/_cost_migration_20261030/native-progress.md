# PCB-A native cost migration current checkpoint

Updated2026-10-31. Canonical schematic/library writer: cost_finish. Native PCB write ownership handed to parent coordinator; no further schematic/project/board writes by this worker until ownership returns.

## Canonical source changes COMPLETE

- Four INA226 ICs U1/U2/U7/U8 and U3 LM2596 retain their electrical identities with cheaper supplier fields.
- F2–F9 select Littelfuse0287 ATOF elements and Keystone3557-2 holders, provisional amperes unchanged. F1 and Panasonic relays retained.
- Sheet09 replaces TPSM63610 with TPS56837RPAR, externalL5 and complete feedback/MODE/SS/EN/bootstrap/input/output networks.19physical parts,2flags. Existing U9/Q6 controls/protection and RSH4 preserved.8A converter reserve is not a higher protected hub limit.
- Sheet08 replaces TDK i1C with LM51551DSSR boost, L6/Q14/D14, complete controller/passives and U14 TPS26630 output isolation.47physical parts,3flags.63Wallocation retained;75Wcore sizing does not close75Wdelivered target. Carrier/input-precharge/OV/reverse-feed/thermal/process holds remain explicit.
- J8/J10 select CONNFLY DS1013-20SSIB1-B-0/40 with maker-derived lands and PROJECTDEFINED PCB TOP grid: key bottom+y, squarepad1upperleft,2below,odd/evenpairsright. New matchedDS1016IDCharness required; notfactorynumbering/dropinMolex. Fulllogicalpins unchanged. Actualwire-entry mirror/continuity/fit/current/drop/strainrelief remains HOLD.
- Sheet06 converter explanations updated; Sheet07 added new-harness/grid note. Rootport/net contracts unchanged. Canonical libraries are project-local AMR_CostMigration; no dependency on candidatefolder. Exact stock DSSland retained aftermakercomparison; newCSDmakerland groupedDpad5.

## Verified source evidence

Canonical final258components/177nets,45newrefs,R90/R92retired;66physicalconverterparts(19USB+47Orin). canonical-final.net / canonical-final-erc.json / canonical-final-bom.csv exported fresh. RootERC0errors/0warnings. USB29exacttranslationchecks, Orin55checks,192retainedexternalrefgraph PASS. Parent additionally established all258refs/177netmemberships EXACTLY match independently reviewedcandidate; preserves26extra cap/COMP/switch checks. Candidatealias normalized only. Native fresh renders canonical-08-final.png, canonical-06-final.png, canonical-07-idc-note.png saved. Prior Sheet01 clipping is pre-existing pixel-identical baseline and remains a presentation finding, not a new regression.

J8/J10 idc-graph-review.json confirms unchanged219reference/145net graph atthatstage. J8-J10-project-contact-grid.csv exports60exactlogical-to-PCBcontact positions; ribbonwire numbers intentionally UNASSIGNED until mating/harness verification.

## Libraries / process

Keystonecourtyard+/-10.45x+/-3.9mm; WE744325330courtyard+/-6.0x+/-5.6mm body-enclosing fixes saved. TPSRPAland has13explicit0.07mm-expandedF.Mask openings; unchangedcopper/paste. ActualGerberminimumweb0.085mm corners,0.11parallel; meetsPCBPower0.08publishedminimumbutbelow0.10guideline, DFMconfirmation HOLD. Newcustomparts/IDCmodels absent honestly; do notreuse retiredmodule/Molexmodels. NewCSDland exactcandidatepads/graphics readback. See library-qualification.md and reviewer evidence.

## PCB TRANSFER PENDING WITH PARENT

This worker made NO canonical PCB writes. Fullbefore snapshot board-before-full.json (215footprints) and project-before.json held byparent, boardpreimage d74b0819d1f254a433cf89f2bd56f99043c4c00a31833dfef43664104520af9d. MCPdryrun pcb-usb-idc-dry-run.json safely refused24old-ID/symbol-identityconflicts. Parent will use authorized nativeF8 preview/update for intended replacement/relink, preserve H1–H4, outline/keepouts/stack/settings/poses/models/unaffectedmetadata and TP position exclusions, then freshpreservation/DRC. Do not bypass identityguards bydelete/readd. No placement optimization/routing requested.

final-netclass-plan.json/csv proposes27newconnected-net assignments intoexisting20classes;15newNC nets stayDefault. Not applied. Recheckactualboardnames and apply onlyafterclean GUI save/close; preserve existingclassdefinitions/assignments. SWITCH_LOCAL_UNSIZED0.20mm remains placeholder especially high-currentUSB_SW; routing requires compactbroadcopper/neckdown/thermalassessment.

## Recovery / operating constraints

Verified76file baseline preserved. Earlier Sheet01missingfield and Sheet09dependentplacement incidents restored onlyaffectedfiles byte-identical; failures preserved. New-field creation oncompactlegacysymbol remainsquarantined; newlybuiltprettycomponents metadata path verified. Guarded canonical USB/Orin fullreplacement requests usedcompletecandidate/ERC/graph/visual/recoveryevidence and succeeded. Initialblankjunctionargument refusal corrected beforeanydependentcheck; final2junctions verified. No toolcode patch, native text repair, purchase, hardware runtime, energizing or fabrication release.
