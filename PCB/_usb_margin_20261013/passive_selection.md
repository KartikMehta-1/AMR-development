# USB small-passive source closure

2026-10-13. Source selection only, not an order or rating/process release.
Primary manufacturer evidence reviewed; distributor checkout/Indian stock not
confirmed. Preserve exact resistor value, package, tolerance and TCR when buying.

## Converter selections ready for native metadata

| Ref | Exact candidate | Requirement/evidence |
| --- | --- | --- |
| C8 | GRM21BR71H104KA01L |100nF50V X7R±10%,0805,1.25mm nominal high; maker reference sheet identifies L packaging |
| C9 | C0805C220J5GACTU |22pF±5%50V C0G0805, KEMET exact-part maker specsheet; feedback circuit unchanged |
| R4 | CRCW080515K8FKEA |15.8k1%100ppm/K0805, maker family range and ordering code; nominal RT setting unchanged |
| R5 | CRCW0805100RFKEA |100ohm1%100ppm/K0805, maker family range and ordering code; bootstrap circuit unchanged |

[Murata primary reference sheet](https://pim.murata.com/asset/pim4/ceramicCapacitorSMD/GRM21BR71H104KA01-01-EN_PDF_CERAMICCAPACITORSMD?lastModifiedDatetime=20250707233810)
and [Vishay CRCW maker20035, Rev14-Apr-2026](https://www.vishay.com/docs/20035/dcrcwe3.pdf).
[KEMET exact C9 specsheet](https://search.kemet.com/component-documentation/download/specsheet/C0805C220J5GACTU)
and [maker0805 sample-kit table](https://content.kemet.com/datasheets/CER_ENG_KIT_30.pdf)
confirm value/package/tolerance/voltage. No adjacent2200pF part is substituted.
These ordering strings do not prove current lifecycle/stock, capacitor effective
value, assembled RT/frequency accuracy or BOOT switching loss. Native0805 nominal
land remains a source-design interface, not sample/process acceptance.

## Protection procurement constraint

Current [TNPW e3 maker28758, Rev10-Apr-2026](https://www.vishay.com/docs/28758/tnpw_e3.pdf)
specifies0805 precision range ending1M. Do NOT invent TNPW08052M21BEEA for the
earlier2.21M hysteresis proposal. A different qualified family/series chain or
revised monitor network is needed before that part's procurement freeze. Lead
owns the revised monitor topology; no native resistor substitution made here.

TNPU feedback/sense selections remain within maker0805 range100ohm–332k:
[TNPU maker28779, Rev04-Mar-2025](https://www.vishay.com/docs/28779/tnpue3.pdf).
The already drawn converter divider values and precision budgets are unchanged.
