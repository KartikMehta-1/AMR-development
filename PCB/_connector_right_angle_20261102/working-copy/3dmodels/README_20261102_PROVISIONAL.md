# Drawing-derived models added 2 November 2026

These nine WRLs are original, simplified provisional visualization assets.
They are not downloaded manufacturer STEP files. Provenance, drawing revisions,
dimensions, omissions, transforms and SHA256s are recorded in
[source manifest](../../../_mod3_caps_3d_20261102/models/SOURCE_MANIFEST.md) and
[model mapping](../../../_mod3_caps_3d_20261102/models/model-mapping.json).

| Model family | Board references |
|---|---|
| Wurth 691218410002 | J2 |
| Wurth 691137710002 | J3, J4, J6; MOD1 twice at X offsets 0 and 20 mm |
| Wurth 744325330 | L5 |
| Keystone 3557-2 holder plus assumed installed Littelfuse 0287 fuse | F2-F9 |
| CONNFLY DS1013 project-grid IDC | J8 and J10, distinct 20/40-contact models |
| TI RPA0010A, body only | MOD3 |
| TI RGE0024M with two exposed pads | U14 |

All attachments use scale 1 and zero rotation/offset, except the second MOD1
terminal offset. WRL coordinates are millimetres divided by 2.54. KiCad applies
the footprint's own rotation. Every model is explicitly named PROVISIONAL.

Installed fuse seating is assumed: plastic lower face at Z=7.37 mm, top at
19.67 mm. The maker drawings do not establish assembled seating. Neutral gray
does not indicate a fuse rating or operating state. MOD1 depicts its PCB-A
terminal connections, not the REES52 module, its heatsink or mounting hardware.
MOD3 omits complex bottom terminal geometry. Connector mating, tools, cables,
tolerances, thermal and mechanical clearance qualification remain open.

Exact public Wurth STEP links returned HTML challenge pages and were rejected;
Keystone's STEP route required a contact submission, which was not sent.
No CAPTCHA or authentication barrier was bypassed. These visual additions
do not alter component selection, footprint lands or electrical connectivity.

Coverage after this task: 197 modeled populated references; only TP1-TP20 and
H1-H4 intentionally have no body model. Existing model files are unchanged.
[Completed integration evidence](../../../_mod3_caps_3d_20261102/status.md).
