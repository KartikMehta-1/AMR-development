# PCB-A physical-part selection and India sourcing

## Cost migration —2026-10-30, implementation in progress

The user approved implementing the [cost-reduction direction](_cost_review_20261030/cost-reduction-proposal.md).
The [current implementation plan](../docs/superpowers/plans/2026-10-30-pcb-a-cost-migration.md)
and [native progress](_cost_migration_20261030/native-progress.md) distinguish
applied source changes from pending integration. Older dated selections below
remain historical where superseded.

- Same-MPN local sourcing: INA226AIDGSR x4 at95each and TI
  LM2596SX-5.0/NOPB at141.74, catalogue INR before GST/shipping.
- Branch elements: Littelfuse0287, consumed eight-fuse basket333.85;
  minimum initial purchase972.39 including spare elements, before GST/shipping.
- Final branch holder selection is **Keystone3557-2**, allowance106.10each,
  eight848.80. It supersedes178.6165 because the latter's snap retention on
  our1.6mm board was not established. Fuse-plus-holder consumed basket1182.65.
- Main F1 external fuse loop and Panasonic K1/K3/K5 retained. Economical
  ordinary power/IDC connector substitutions still require native mapping.
- USB TPS56837RPAR and Orin LM51551DSSR with TPS26630RGER require complete
  support circuitry. Reprice all selected components; earlier600–900/1000–1800
  complete-stage allowances are not quotations and may be too low at quantity1.

Prices are sourcing evidence, not checkout/stock guarantees. Native symbol and
land qualification is separate from genuine-parts procurement, hot ratings,
assembly and protection coordination.

## Current assembly decision —2026-10-13

Kartik approved direct integration of the selected Orin TDK i1C and USB TI
TPSM63610 converter modules/support components into PCB-A. Their former
converter-card power headers, mates and harnesses are not required final-assembly
items. Exact module/passive selections are retained; MOD1 and real load-output
connectors remain. Source integration does not establish stock, hot ratings,
assembly capability or permission to order. Earlier instructions that raw lands
must be on separate daughtercards are superseded by this packaging approval.
[Current integration task](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md).

## USB source-design continuation —2026-10-13

Latest C8 choice is **KEMET C0805C104K5RACTU**,100nF50V X7R10%0805, replacing
the lifecycle-warned Murata candidate. Exact maker specsheet and dated Active/
stock entries on DigiKey India/Mouser India are recorded in
[selection evidence](_usb_startup_20261013/capacitor_selection.md). Converter
native delta is only three hidden fields; no graph, footprint or board change.
Observed stock/price does not mean reserved stock, landed price, manufacturer
lifecycle commitment or assembled-effective capacitance qualification.

The separate [startup proposal](_usb_startup_20261013/Startup_Detail/README.md)
selects TLV803EA24DCKR,74AUP1G07GW,125,CRCW0805150KFKEA/CRCW0805220KFKEA
and two of the same KEMET caps. Exact manufacturer pin/package maps checked.
The lead records an element14 India buffer listing; the supervisor appears in
Mouser India's TLV803E list. These are catalog observations, not Indian-warehouse
or delivery/checkout confirmation. Startup/leakage/dynamic/physical gates remain
HOLD; these parts have NOT been integrated, ordered or fabricated.
[Current exact catalog/source observations](_usb_startup_20261013/startup-procurement.md)
distinguish verified maker data, cached India listings and failed live fetches.

Other converter small-passive selections remain C9 C0805C220J5GACTU;
R4 CRCW080515K8FKEA; R5 CRCW0805100RFKEA. Native selection is NOT an order.
The later [RevB protection](../PCB/_usb_margin_20261013/OV_Revision_B/README.md)
uses TLV1812DR/SN74LVC1G97DBVR rather than TLV1821/Q6 wired-OR, still separate
and held; original2.21M0805 family choice was not frozen or fabricated.

The [USB daughtercard](AMR_USB_Converter/README.md) now draws TPSM63610RDFR,
Phoenix1720796 interfaces, UPW1H101MPD input bulk, selected Murata input/output
capacitors and TNPU feedback parts. Exact remaining small-passive MPNs and
current India stock/price/order quantities still need procurement confirmation;
no availability or checkout claim is inferred from an old page snapshot.
The separate [OV candidate](_usb_design_20261012/OV_Candidate/README.md) uses
REF5025EIDR/TLV1821DBVR and proposed BSS138BK,215 Q6 with330ohm/10k gate parts.
Those do NOT replace the existing main parts yet. Guaranteed leakage/reset/hot
bounds and complete monitor review precede integration/R45 change. Raw converter
lands belong on supported daughtercards, NOT the PCB-A MOD interface footprint.
No purchase, physical acceptance or fabrication release has been authorized.

## Current implementation -2026-10-10

[Component closure](PCB_A_COMPONENT_CLOSURE.md) supersedes older TBD entries:
IDEC assembly, SMAJ24CA/100V drivers, four-terminal WSK Orin/USB shunts,
R45 OVLO, U11A30/U13, SRP1265A inductor,35V bulk and PCB-mounted
EatonATM/Keystone3568 branch assemblies. No physical/thermal release or order.
MOD2/MOD3 MPNs select supported adapters, not maker raw-pin integration.

Date: 2026-10-09. Status: researched candidates, NOT an ordering or fabrication BOM.
Primary electrical integrator is the sole writer; relay and converter specialists
provided read-only research. Native relay symbols were subsequently integrated
2026-10-10; footprints and all other parts remain unchanged. Keep PCB-A/B/C and the
carrier-first architecture. Availability below is a public-page retrieval snapshot,
sometimes cached, not checkout confirmation or Indian warehouse stock.

## 1. Decisions and qualification boundary

- Continue K1 Panasonic CB and K3 Panasonic CP evaluation. Exact nominal
  Form-A maps are now established for K1/CP/CPH; see
  [physical pin-map closure](PCB_A_PHYSICAL_PIN_MAPS.md). Ratings remain open.
- User-approved common relay choice, recorded2026-10-10: K3 and K5 each use
  a separate CP1a-12V / ACP331. K5's CPH shortlist is superseded. Coil change
  and F9 budget are in [common relay update](PCB_A_COMMON_RELAY_UPDATE.md).
  Native K1/K3/K5 now use pin-complete A/B symbols, with blank footprints;
  this does not qualify physical duty. See the switching/suppression review.
- Propose separate mechanically incompatible connector families for J8/J10 logic,
  J9 battery-level switch loops, J2 drive, J3 arm and J6 USB power. Preserve logical
  positions; exact physical cavity/pad numbering needs drawing-level verification.
- First converter candidates: MOD2 TDK i1C buck-boost; MOD3 TDK i6A buck. Retain
  the existing MOD1 REES52 XL4016E1 assembly and integrated U3 LM2596 design.
- Reserve future cell/BMS monitoring as a requirement, not a new populated
  interface. Five wires do not establish a digital BMS interface or a safe pinout.

Design input: photo12.8 V/18 Ah/3C, normal CV-upper screen14.7 V, proposed40 C
external/60 C local electronics air. Loaded minimum, transient envelope, BMS
limits and actual carrier/hub identities remain unqualified. Room-temperature
part headlines are not installed continuous ratings. Nothing here authorizes
hot-plugging, purchase, supplier contact, pack opening or energized testing.

## 2. Relays: map and purchase-channel shortlist

| Role | Exact candidate | India-facing listing / retrieved status | Decision |
| --- | --- | --- | --- |
| K1 master | Panasonic CB1a-T-P-12V / ACB36101 | [DigiKey India](https://www.digikey.in/en/products/detail/panasonic-industry/CB1A-T-P-12V/647036):145 displayed in stock; single-unit listing;24-week manufacturer lead | Conditional preferred candidate; PCB-terminal version, not plug-in |
| K3 drive | Panasonic CP1a-12V / ACP331 | [element14 India2503620](https://in.element14.com/panasonic/acp331/relay-automotive-spst-no-14vdc/dp/2503620):122 displayed UK stock,4-6 business days,minimum1;27-week manufacturing lead; dated2026-10-09 snapshot | User-approved separate relay; nominal map and native A/B symbol integrated, duty/footprint qualification open |
| K5 arm | Panasonic CP1a-12V / ACP331 | Same exact listing as K3 above; stock remains the dated2026-10-09 observation | User-approved separate relay; native A/B symbol integrated,7.5V duty/thermal/suppression qualification open |
| Historical K5 alternative | Panasonic CP1aH-12V / ACPP341 | [DigiKey India](https://www.digikey.in/en/products/detail/panasonic-electric-works/CP1AH-12V/4758217):not normally stocked,24-week lead,price break exposed at1000 | Superseded for current K5 selection; retain drawing and corrected footprint evidence |

Exact Robu listings were not found in the bounded search. Similarly named
CP1AH12J listings claiming225 ohm/640 mW conflict with selected ACPP341's
320 ohm/450 mW; they are not approved electrical equivalents. Search-index and
opened-page stock counts differed: use these as sourcing leads, not promises.

### Logical-to-physical map (native A/B symbols integrated2026-10-10)

| Relay / old coil | COM net | NO net, all physical NO legs | Coil positive net | Coil low net |
| --- | --- | --- | --- | --- |
| K1 / L1 | PACK_FUSED_POS | MASTER_CONTACT_OUT_POS | MAIN_CTRL_FUSED_POS | K1_COIL_LOW |
| K3 / L2 | DRIVE_FUSED_POS | DRIVE_SW_POS | DRIVE_ESTOP_OK_POS | K3_COIL_LOW |
| K5 / L3 | ARM_7V5_UNSW_POS | ARM_RELAY_OUT_POS | ARM_ESTOP_OK_POS | K5_COIL_LOW |

K1 bottom-view manufacturer map:30 COM,87 NO,85/86 coil; Form A has four
terminals, not87a. For this unsuppressed coil use the documented project
convention86=positive and85=low; it is not an intrinsic polarity requirement.
Translate bottom-view geometry to PCB top view before creating the footprint.
Its PCB drawing uses rectangular2.6 x1.4 mm openings.
[Manufacturer CB catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf), October2024, printedp7.

Do **not** borrow CB automotive pad numbers or CPH geometry for standard CP.
The exact ACP331 Form-A pattern has four terminals. The exact-listed ACPP341
Form-A DXF has five: COM, two internally joined NO legs and two coil ends;
the NC-position leg is absent, not an unused dummy. Both NO legs must connect
to the same NO net if that historical option is revisited. Current K3/K5
both use four-leg CP, with no duplicate output pad. Rounded contact slots are
not round0.9mm holes.
The earlier six-position CPH drawing is shared Form C, not the exact Form A.
[CPH manufacturer catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cpp.pdf), September2024,p4.

Exact-part closure routes:

- [CP1a specification](https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v) and [standard CP catalog](https://industry.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cp.pdf).
- [ACP331 CAD centre](https://industry.panasonic.com/global/en/downloads?part_no=ACP331&small_g_cd=117&tab=cad):public metadata identifies Form-A DXF3037121.
- [ACPP341 CAD centre](https://industry.panasonic.com/global/en/downloads?part_no=ACPP341&small_g_cd=117&tab=cad):public metadata identifies Form-A DXF4178939.

Initial global CAD requests returned the download centre, not geometry; no
registration was accepted. Subsequent public Europe DXF retrieval closed the
nominal CP/CPH maps; source hashes, view conversion and isolated UNASSIGNED
candidates are in [physical pin-map closure](PCB_A_PHYSICAL_PIN_MAPS.md).
This progress does not close inrush/combined-current qualification. K3 needs actual driver
input capacitance/regeneration switching evidence; K5 needs servo backfeed and
low-load7.5 V duty qualification. Main/actuator release and suppression remain
as in the [relay report](PCB_A_RELAY_DRIVER_SELECTION.md).

Each K/L pair is now one four-pin native relay reference, A contact / B coil;
L1-L3 are retired representations, not purchased inductors. Footprints remain
unassigned. Fresh checks preserve135 named nets,192 components/ERC0 and
changed-sheet readability. [Switching/suppression review](PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md)
records the SMAJ18CA recommendation gap and physical holds. No purchase release.

## 3. Connector assemblies, not bare headers

The following are proposed families/assemblies. Final footprint coordinates,
physical pin1 and mating-view numbering, wire lengths, derating, crimp tools,
strain support and powered-off interfaces remain release gates. Do not equate
the temporary odd/even generic symbol with a manufacturer's cavity numbering.

| Ref / purpose | Proposed PCB part and cable mate | Status / constraints |
| --- | --- | --- |
| J1 battery,2 positions | AMASS XT60PW PCB-terminal family; [Robu XT60PW30 male candidate](https://robu.in/product/amass-xt60pw30-male-connector-xt60pw-m-g-y/) | Retain XT60 interface; installed battery mate/polarity must confirm board sex and exact suffix. [AMASS technical source](https://www.china-amass.com/biao/289.html). Do not assume60 A installed capability; stock not exposed in usable extract |
| J2 drive,2 potentials | Phoenix PC5/2-GF-7.62 header1720796 + PC5/2-STF1-7.62 screw-flange plug1777833 | Preferred high-current connector candidate; current manufacturer nominal32 A, not vendor headline41 A. Three solder pins per potential: generic2-pad footprint is WRONG. Source-side power pins require touch/short-risk assessment; never unplug energized |
| J3 arm7.5 V,2 positions | Molex Micro-Fit3.0 header43650-0215 + housing43645-0200 +2 contacts43030-0007 | Provisional5 A branch screen, not proof from fuse7.5 A. Contacts state7 A maximum versus header8.5 A headline; assembly/wire/60 C derating governs.20-24 AWG contact range; tentative20 AWG subject to length/drop/crimp checks |
| J4 Orin,2 logical positions | TBD exact carrier-approved input connector and polarity | Do not guess a barrel diameter or install the same connector as5 V USB; actual carrier remains unidentified |
| J5 | Retired | Protected PCB-B supply is in J10; do not reintroduce a separate harness |
| J6 USB5 V,2 positions | Molex Mini-Fit Jr header39-28-1023 + housing39-01-2020 +2 contacts39-00-0039 | Separate from arm connector;9 A manufacturer contact maximum is not installed rating. Candidate18 AWG power wires subject to length/drop/thermal checks. Current U9 nominal6 A path is NOT an8 A-approved path |
| J7 auxiliary | DNP / defer physical family | No implemented protected supply; do not order or merge with HUB_5V_PROT |
| J8 PCB-C logic/UI,20 positions | Molex C-Grid III shrouded header90130-1120 + housing90142-0020 +90119-0109 contacts | Preserve20-position capacity and P4 allocation, including unused positions. Cavity mapping and low-level-contact suitability still to qualify |
| J9 PCB-C battery-level loops,8 positions | Molex Mini-Fit Jr header39-30-1080 + housing39-01-2080 +39-00-0039 contacts | Physically incompatible with J8/J10. Six allocated positions,5/8 remain unconnected; no auxiliary EOL ground-sharing or MCU injection |
| J10 PCB-B power/control,40 positions | Molex C-Grid III shrouded header90130-1140 + housing90142-0040 +90119-0109 contacts | Preserve40-position P4 capacity. Supply and load-return contacts each need protected-branch rating; signal returns do not establish a load-current allowance |
| J11 Orin contact,2 logical positions | DNP / carrier-dependent | Floating contact reservation only; no raw carrier pin assignment |

Primary technical references:

- [Phoenix1720796](https://www.phoenixcontact.com/en-us/products/pcb-header-pc-5-2-gf-762-1720796) explicitly lists [1777833 mate](https://www.phoenixcontact.com/de-de/produkte/leiterplattenstecker-pc-5-2-stf1-762-1777833). Verify all three pads per potential and screw support. The supplier's41 A caption is not the current manufacturer32 A nominal value.
- Molex [43650-0215](https://www.molex.com/en-us/products/part-detail/436500215), [43645-0200](https://www.molex.com/en-us/products/part-detail/436450200), [43030-0007](https://www.molex.com/en-us/products/part-detail/430300007).
- Molex [39-28-1023](https://www.molex.com/en-us/products/part-detail/39281023), [39-01-2020](https://www.molex.com/en-us/products/part-detail/39012020), [39-30-1080](https://www.molex.com/en-us/products/part-detail/39301080), [39-00-0039](https://www.molex.com/en-us/products/part-detail/39000039). Latter contact accepts18/20/22/24 AWG; choose actual wire, not just pitch.
- Molex [90130-1120](https://www.molex.com/en-us/products/part-detail/901301120), [90130-1140](https://www.molex.com/en-us/products/part-detail/901301140), [90142-0020](https://www.molex.com/en-us/products/part-detail/901420020), [90142-0040](https://www.molex.com/en-us/products/part-detail/901420040), [90119-0109](https://www.molex.com/en-us/products/part-detail/901190109). This contact accepts22/24 AWG, insulation1.02-1.47 mm; bag alternative90119-2109 needs its own procurement check. Positive locking/polarization is not a unique key code between all connectors; part pages state keying=No.

### Indian connector sourcing evidence

| Assembly item | Indian listing | Retrieved status / procurement caveat |
| --- | --- | --- |
| Drive plug1777833 | [element14 2534740](https://in.element14.com/phoenix-contact/pc-5-2-stf1-7-62/terminal-block-pluggable-2pos/dp/2534740) |100 displayed UK stock,minimum1; header availability must close separately |
| Drive header1720796 | [TME India](https://www.tme.com/in/en/details/pc5_2-gf-7.62/pluggable-terminal-blocks/phoenix-contact/1720796/) |0 displayed stock; other-region Mouser listing is not proof of Indian orderability |
| Arm contacts43030-0007 | [element14 2101869](https://in.element14.com/molex/43030-0007/contact-socket-24-20awg-crimp/dp/2101869) |Stock shown,minimum1; header43650-0215 identified as element14 order1462894 in category result, exact orderability still to confirm |
| Arm housing43645-0200 | [Mouser India](https://www.mouser.in/en/ProductDetail/Molex/43645-0200?qs=4XSMV6Twtb2TZ7elJDViLw%3D%3D) |Stock shown; complete housing/contact/header kit still required |
| USB header39-28-1023 | [element14 9732080](https://in.element14.com/molex/39-28-1023/conn-pcb-hdr-2pos-2row-4-2mm-tht/dp/9732080) |Stock shown;minimum10/multiple10. Exact mate/contact small-quantity India routes still to close |
| J8 header90130-1120 | [element14 3049387](https://in.element14.com/molex/90130-1120/connector-header-20pos-2row-2/dp/3049387) |112 displayed UK stock,minimum1 |
| J8 housing90142-0020 | [element14 3291637](https://in.element14.com/molex/90142-0020/conn-housing-rcpt-20pos-2-54mm/dp/3291637) |Stock shown;minimum10/multiple10 |
| J9 housing39-01-2080 | [element14 151869](https://in.element14.com/molex/39-01-2080/conn-housing-rcpt-8pos-4-2mm-natural/dp/151869) |Stock shown;minimum10/multiple10. Header exact-MPN Mouser India search result showed stock; complete India kit remains conditional |
| J10 header90130-1140 | [element14 3049391](https://in.element14.com/molex/90130-1140/wtb-conn-header-40pos-2row-2-54mm/dp/3049391) |1950 displayed UK stock,minimum1 |
| J10 housing90142-0040 | [element14 2779910](https://in.element14.com/molex/90142-0040/conn-housing-rcpt-40pos-2-54mm/dp/2779910) |Exact listing identified; opened extract unavailable,stock unverified |
| C-Grid contacts90119-0109 | [Mouser India](https://www.mouser.in/en/ProductDetail/Molex/90119-0109?qs=zi95yC3thwGcnt5bUk4RBg%3D%3D) |Exact listing identified;stock unverified. Element14 category identifies order2060659 cut-tape; confirm compatible tooling |

For a board-to-board cable, both endpoints need a PCB header, cable housing and
one crimp contact per populated cavity at **each** cable end. Fully populated
J8/J10 cables need40/80 crimp contacts respectively; reserved positions need not
be populated. J9's six used positions require12 cable-end contacts. These are
planning counts, not order quantities. Budget spares, correct tool/applicator,
crimp pull-check criteria, pin1 marking and strain relief; generic Dupont leads
are not the proposed mating assembly. Confirm the supplier can provide a
validated harness or suitable hand-crimp tooling before selecting the family.

### Saved logical power and J9 pin allocation

Saved XML confirms J1.1 PACK_RAW_POS; J2.1 DRIVE_SW_POS; J3.1 ARM_PWR_OUT_POS;
J4.1 ORIN_PWR_POS; J6.1 HUB_5V_PROT. Pin2 is PACK_NEG on those generic connectors.
These are schematic pin numbers, not automatically physical cavities.

J9 logical1=MAIN_CTRL_FUSED_POS,2=MAIN_SW_CMD_POS,3=SAFETY_MON_FUSED_POS,
4=DRIVE_ESTOP_OK_POS,5=NC,6=SAFETY_MON_FUSED_POS,7=ARM_ESTOP_OK_POS,8=NC.
Preserve separate main and drive/arm NC paths. Mushroom contacts still need actual
DC inductive rating including suppression excursions. J8 auxiliary contact/EOL
pair stays floating on PCB-C, not tied to local display ground. Full J8/J10
logical maps remain in [connector P4 contract](PCB_A_CONNECTOR_PLAN.md).

## 4. Converter shortlist

| Branch / exact part | Manufacturer electrical envelope | India-facing listing / decision |
| --- | --- | --- |
| MOD1 retained REES52 XL4016E1 assembly | Buck-only,7.5 V arm; actual PCB revision, terminal coordinates and thermal capacity unverified | Keep installed module; no generic marketplace replacement or module footprint freeze |
| U3 retained LM2596 circuit | Integrated5 V logic branch; validate inductor/diode/capacitors and2 A design target | No change to architecture or return to a loose LM2596 board |
| MOD2 first:TDK I1C2W010A120V-001-R | Buck-boost9-36 V; adjustable9.6-28 V; stated10 A/200 W maximum,20 A input maximum | [element144853368](https://in.element14.com/tdk-lambda/i1c2w010a120v-001-r/dc-dc-converter-9-6-to-28v-10a/dp/4853368):8 displayed UK stock,4-6 days;28-week replenishment lead. Conditional19 V reference candidate, NOT proven75 W at60 C |
| MOD2 backup:TDK I7C2W020A120V-001-R | Use10-36 V pending9 V catalogue/detailed-table discrepancy;8-24 V output,20 A/300 W maximum,30 A input maximum | [element144349458](https://in.element14.com/tdk-lambda/i7c2w020a120v-001-r/dc-dc-converter-8-to-24v-20a/dp/4349458):available to order,32-week lead. Not a practical immediate backup |
| MOD3 first:TDK I6A24014A033V-001-R | Use10-40 V pending9 V catalogue/detailed-table discrepancy;3.3-24 V output,14 A/250 W maximum,15 A input maximum | [element142664686](https://in.element14.com/tdk-lambda/i6a-240-14a-033v-001-r/dc-dc-converter-3-3v-to-24v-14a/dp/2664686):31 displayed UK stock,4-6 days. Conditional5 V/8 A target, NOT warm-enclosure approval |
| MOD3 alternative:XP JWL5024S05-HK | Isolated9-36 V input,5 V/10 A/50 W; use-HK heatsink variant for40 W at60 C reference screen | [element142679792](https://in.element14.com/xp-power/jwl5024s05/dc-dc-converter-5v-10a/dp/2679792) lists BARE version,available to order30 weeks. Exact-HK India orderability unverified; do not substitute bare |

Manufacturer sources: [TDK i1C specification](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i1c_spec.pdf),
[i7C20 A specification](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i7c_20a_spec.pdf),
[i6A14 A specification](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i6a14a_spec.pdf),
[XP JWL50 datasheet](https://www.xppower.com/portals/0/pdfs/SF_JWL50.pdf).

The XP maker graph, visually checked by the converter specialist, gives an
interpolated38.1 W bare versus46.9 W with-HK at60 C in its reference conditions;
bare fails our40 W screen. These are graph calculations, not AMR thermal tests.
TDK graph imagery was not reliably inspected;60 C output capability remains
open. Its natural-convection reference includes about0.3 m/s airflow, not a
sealed stagnant enclosure. Headline power/current maxima are not simultaneous
guarantees at every input/output/temperature.

### Converter pin-function progress, not footprint-coordinate sign-off

| Part option | Manufacturer pin functions | Draft connection policy |
| --- | --- | --- |
| i1C -001 |1 VIN+,2 VIN-,3 ON/OFF,4 VOUT-,5 TRIM,6 VOUT+ | MOD2 VIN+ from ORIN_CONV_FUSED_POS; common negative PACK_NEG; VOUT+ to existing ORIN_CONV_OUT_POS before RSH3, whose downstream net is ORIN_PWR_POS. Pin3 grounded=ON,open=OFF; configure documented trim for carrier-approved voltage |
| i6A14 A -001 |1 VIN+,2 ON/OFF,3 VIN-,4 VOUT-,6 TRIM,7 SENSE+,8 VOUT+ | MOD3 VIN+ from USB_AUX_FUSED_POS; VOUT+ to existing USB_5V/U9 path; negatives PACK_NEG. Pin2 grounded=ON; local sense7 to8 if no remote sensing; configure5 V trim |
| i7C20 A -001 |Same seven functional pin numbers as i6A above | MOD2 alternative; do not borrow i6A mechanical geometry. Ground2=ON; local sense7 to8; trim required |
| XP JWL50 |Bottom-view1 VIN+,2 VIN-,3 REMOTE,4 VOUT+,5 VOUT-,6 TRIM | Open3=ON,short3 to2=OFF; high-level control3.5-12 V,never direct14.7 V. If used here, intentionally bond isolated output return to PACK_NEG at defined point; isolation not claimed |

Power-net names above are verified against current native XML; this function
table does not rename existing nets. Do not connect internally
biased enable pins directly to STM; use maker-approved local always-ON wiring
for the approved main-on policy, with exact decoupling/trim/control circuits
reviewed before native implementation. USB service OFF stays at U9, not MOD3.
Keep Orin powered through emergency stop; no automatic shutdown cutoff added.

i1C envelope26.42 x26.42 x10.2 mm;six THT pins. i6A detailed drawing33 x22.9
x12.1 mm; i7C34 x36.8 x14.7 mm; these need visual drawing/orientation checks.
XP bare50.8 x25.4 x11 mm;-HK expands mounting/height envelope. All modules must
be mechanically mounted to PCB-A with supported pins or a verified daughtercard,
not loose chassis-to-converter power wiring. Budget connector/lug support,
airflow and EMI/filter space; module pin count alone is not a footprint.

At reference19 V,75/90 W requires3.95/4.74 A output. At illustrative10 V and90%
efficiency, MOD2 input is8.33/10 A and MOD3 40 W input4.44 A. These are budget
screens, not fuse or BMS selections. Check low-voltage capability, inrush,
capacitance, ripple/overshoot, fault behavior, combined-pack demand and cooling.
Current U9 approximately6 A setting remains unchanged;8 A converter spare
capacity does not grant an8 A hub path. Select the actual hub/ports/backfeed
contract and then revisit U9/RSH4/F8/current paths if required.

Manufacturer fuse requirements also matter: i1C requires an external fast-blow
input fuse no greater than25 A; i6A specifies external normal-blow no greater
than30 A. These are upper bounds/type requirements, NOT recommended robot fuse
values. Existing provisional automotive F6/F8 cannot be assumed compatible
merely because their printed ampere values are lower; qualify time-current,
inrush, interruption and harness coordination before adoption. Neither module
is internally fused. Complete maker input/output capacitors, trim tolerance and
sense-open/fault handling rather than treating either as a four-wire plug-in board.

## 5. Future five-wire battery monitoring

User believes the unused battery connection has five wires. On a4S pack, five
conductors can represent stack negative plus four cumulative cell taps; this
is an inference, NOT this pack's pinout. They may instead serve other functions.
Do not name or wire physical pins from count, color or a generic balance plug.
Require external connector photos, exact pack/BMS documentation and a supervised
identification plan; do not open the pack or bridge live taps.

If confirmed raw taps, reserve a dedicated protected high-impedance multicell
monitor front end on PCB-A or its supported daughtercard, with tap-fault,
connection sequence, voltage-range and BMS-ground/port review. **Never route raw
cell taps directly to STM ADC, INA226 I2C or existing J8/J9/J10.** Example
[TI multicell-monitor documentation](https://www.ti.com/lit/ds/symlink/bq76920.pdf)
distinguishes cell-sense pins from host I2C; it is not a selected part or evidence
of this installed BMS. No new connector reference, pinout, AFE or BOM item is frozen.

After identification choose either documented protected BMS communications or
protected cell sensing, not both by default. Host gets conditioned digital
telemetry through a subsequently allocated interface. Proposed data: individual
cell voltages/spread and valid fault/status information; temperature only if
verified available. Voltage imbalance is useful diagnostics, not by itself
capacity/state-of-health or reliable LiFePO4 state-of-charge. Monitoring never
replaces the pack BMS or hardwired robot emergency stop.

## 6. Next implementation order and evidence

2026-10-10 follow-up: provisional off-board ABB emergency mushroom assembly
and unchanged J8/J9 mapping are annotated in native Sheets03/04/07/root.
See [emergency selection register](PCB_A_ESTOP_SELECTION.md). Standard-contact
minimum-load use at both pack-level NC and 3.3 V auxiliary NO remains HOLD;
no purchase or auxiliary circuit redesign is approved by these notes.

1. Common CP choice and native pin-complete relay symbols are integrated;
   qualify actual coil/suppression/load duty and footprint fit. See the common
   relay update and switching/suppression review. No footprint is assigned.
2. Verify physical connector numbering at both ends, full assembly orderability,
   tooling, current/low-level derating and wire budget. J2 has6 solder pins;
   J8/J10 generic odd/even numbering must not be assumed compatible.
3. Confirm installed Orin carrier, powered hub and retained XL4016 board labels.
   Select output voltages/modules; close warm/low-input and control-pin design.
4. With editors closed, make fresh verified native backup, implement exact
   symbols/footprints and converter support circuits in serialized batches.
   Compare BOM/pad mapping, root netlist/ERC and changed-sheet renders.
5. Progress mounting/thermal/copper constraints; separately qualify physical
   operation later. Five-wire battery-interface work follows these priorities.

Source check2026-10-09: fresh netlist/ERC PASS195 components/135 named nets/0
violations; all14 tracked native files byte-identical to the prior battery
checkpoint. Evidence `_india_parts_20261009/audit.json`, `current.xml`,
`current-erc.json`, `audit_sources.py`. No native edit or fresh all-sheet visual
review. Simulation/hardware/purchase/fabrication NOT RUN/NOT AUTHORIZED.
Independent selection review and final documentation checks are recorded in
`../docs/agentic/work/pcb-a-india-parts-20261009.md`.
