# Sheet08 MPN update — 2026-10-31

Authorized field-only edit, editors closed and no locks present. Native writes
performed by Konnect batch_edit_schematic_components, create_missing=true.
All eight items applied with no per-item errors.

Updated MPN, Manufacturer Part Number and Manufacturer for U14,D15,D16,C85,
R112,R113,R114,R115. The two MPN fields match for every item. R115 manufacturer
corrected from Yageo to Vishay. Selections are the previously reviewed table in
../_placement_readiness_20261031/mpn-review.md; no new parts chosen here.

Verification:

-65-file dependency backup with SHA256 copy verification, excluding historic
backup folders; baseline-hashes.json binds the saved preimage.
-Fresh root before/after netlists:223components and149nets; exact names and
pin memberships preserved. Values, footprint IDs, symbol IDs, instance stamps
and hierarchy paths preserved. Unrelated exported custom fields preserved.
-Fresh223-row BOM: eight MPN pairs and manufacturers match intent.
-verify_fields.py passed; only08_orin_converter.kicad_sch changed among the
65project files. Project, PCB, libraries and all other sheets byte-identical.
-Fresh root ERC:0errors,0warnings (KiCad10.0.6).
-sheet08-after.png visually inspected; new procurement properties remain hidden
and do not add visible overlap. No visual edits were made to other sheets.

D6,D9 remain pending LED physical polarity/land qualification. No PCB transfer,
DRC, new sourcing research, purchasing or hardware validation performed.
