"""Read-only preservation and hierarchy checks for PCB-A sheet completion.

Run after fresh KiCad XML/ERC exports. This is not rating or safety approval.
"""
import hashlib
import importlib.util
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
REPORT = Path(__file__).resolve().parent
PROJECT = REPO / "PCB/AMR_Power_Safety_A/AMR_Power_Safety_A"
BACKUP = PROJECT.parent / "backup-before-sheet-completion-20261008-131900"
spec = importlib.util.spec_from_file_location(
    "inspect_schematic", REPO / "PCB/_review_ui_controls/inspect_schematic.py")
parser = importlib.util.module_from_spec(spec)
spec.loader.exec_module(parser)


def load_netlist(path):
    tree = ET.parse(path)
    values = {c.get("ref"): c.findtext("value")
              for c in tree.findall("./components/comp")}
    nets = [{(n.get("ref"), n.get("pin")) for n in net.findall("node")}
            for net in tree.findall("./nets/net")]
    lookup = {pin: net for net in nets for pin in net}
    return values, nets, lookup


def erc_signatures(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    return {(s["path"], v["severity"], v["type"], v["description"],
             tuple(sorted((i.get("uuid", ""), i["description"])
                          for i in v.get("items", []))))
            for s in data["sheets"] for v in s["violations"]}


before_values, before_nets, before_lookup = load_netlist(REPORT / "before.xml")
after_values, after_nets, after_lookup = load_netlist(REPORT / "after.xml")
assert set(before_values) <= set(after_values), "Existing component removed"
# Explicit presentation-only shortening of long vertical capacitor values.
# No extra voltage/dielectric/rating may be invented in these exceptions.
shortened_values = {
    "C9": ("100 nF U1_PACK_MON_DECOUPLING - PROVISIONAL", "100 nF - PROVISIONAL"),
    "C10": ("100 nF U2_ARM_MON_DECOUPLING - PROVISIONAL", "100 nF - PROVISIONAL"),
    "C11": ("4.7 uF MONITOR_3V3_BULK - PROVISIONAL", "4.7 uF - PROVISIONAL"),
    "C24": ("100 nF 10 V X7R ORIN MON DECOUPLING", "100 nF 10 V X7R"),
    "C25": ("100 nF 10 V X7R USB MON DECOUPLING", "100 nF 10 V X7R"),
}
for ref, value in before_values.items():
    if ref in shortened_values:
        assert (value, after_values[ref]) == shortened_values[ref], \
            f"Unexpected capacitor-value edit: {ref}"
    else:
        assert after_values[ref] == value, f"Existing component value changed: {ref}"

# Only these existing connector/module endpoints may be retired or conditioned.
# Adding component pins to a preserved net is allowed; splitting other nets is not.
allowed = ({("J8", str(pin)) for pin in [6, 7, 8, 9, 10, 11, 15, 16, 17, 18]}
           | {("J10", str(pin)) for pin in [19, 26, 29, 33, 34, 35, 36, 37, 39]}
           | {("MOD2", "5"), ("MOD2", "6"), ("J7", "1"),
              ("J11", "1"), ("J11", "2")})
preserved_destinations = {}
for net in before_nets:
    preserved = net - allowed
    if preserved:
        actual = after_lookup.get(next(iter(preserved)), set())
        assert preserved <= actual, f"Existing net split: {sorted(preserved)}"
        destination = frozenset(actual)
        assert destination not in preserved_destinations, \
            f"Existing nets accidentally merged: {sorted(preserved)}"
        preserved_destinations[destination] = preserved


def joined(*pins):
    actual = after_lookup.get(pins[0], set())
    assert set(pins) <= actual, f"Missing connection: {pins}"


for group in [
    (("J9", "4"), ("L2", "1"), ("R5", "1")),
    (("J9", "7"), ("L3", "1"), ("R12", "1")),
    (("J8", "12"), ("J10", "31")),
    (("J8", "13"), ("J10", "32")),
    (("J10", "27"), ("R47", "2")),
    (("J10", "28"), ("R49", "2")),
    (("U9", "5"), ("U9", "12"), ("MOD3", "3")),
    (("U9", "6"), ("U9", "11"), ("RSH4", "1")),
    (("RSH4", "4"), ("J6", "1"), ("R41", "1")),
]:
    joined(*group)
for pin in ["5", "8"]:
    assert not after_lookup.get(("J9", pin), set()) - {("J9", pin)}, \
        "Retired physical start pin reconnected"
assert "K4" not in after_values and "K6" not in after_values
for pin in ["12", "13"]:
    assert ("J1", "2") not in after_lookup[("J8", pin)], "Reset pair grounded"
for monitor, resistors in [("U1", ("R18", "R19")),
                           ("U2", ("R20", "R21")),
                           ("U7", ("R36", "R37")),
                           ("U8", ("R38", "R39"))]:
    joined((monitor, "10"), (resistors[0], "2"))
    joined((monitor, "9"), (resistors[1], "2"))
for pin in [("U1", "1"), ("U1", "2"), ("U2", "1"), ("U7", "2")]:
    joined(pin, ("J1", "2"))
for pin in [("U2", "2"), ("U7", "1"), ("U8", "1"), ("U8", "2")]:
    joined(pin, ("U4", "5"))

# New conditioned panel circuitry must be connected, not just placed nearby.
joined(("J8", "1"), ("J8", "11"), ("U6", "6"))
assert ("J1", "2") not in after_lookup[("J8", "11")], "Lamp supply grounded"
for pin, transistor in [("6", "Q7"), ("7", "Q8"), ("8", "Q9"),
                        ("9", "Q11"), ("10", "Q10")]:
    joined(("J8", pin), (transistor, "3"))
    joined((transistor, "2"), ("J1", "2"))
joined(("J8", "18"), ("J1", "2"))
joined(("J10", "19"), ("U12", "3"))
assert ("U4", "5") not in after_lookup[("J10", "39")], \
    "PCB-B receiver bias tied to PCB-A 3.3V"
assert ("J1", "2") not in after_lookup[("J10", "39")], "Receiver bias grounded"
joined(("U10", "1"), ("U10", "7"), ("U11", "2"))
joined(("U10", "8"), ("U11", "3"), ("U4", "5"))
joined(("U10", "4"), ("U11", "1"), ("J1", "2"))
joined(("J8", "15"), ("J11", "1"))
joined(("J8", "16"), ("J11", "2"))
for pin in ["15", "16"]:
    assert ("J1", "2") not in after_lookup[("J8", pin)], "Orin contact grounded"

root = PROJECT / "AMR_Power_Safety_A.kicad_sch"
sheet_count = 0
for path in PROJECT.glob("*.kicad_sch"):
    content = path.read_text(encoding="utf-8")
    list(parser.nodes(content))  # balanced S-expressions
    uuids = re.findall(r'\(uuid "([^"]+)"\)', content)
    assert len(uuids) == len(set(uuids)), f"Duplicate UUID: {path.name}"
for sheet in parser.nodes(root.read_text(encoding="utf-8")):
    if not sheet.startswith("(sheet\n"):
        continue
    filename = re.search(r'\(property "Sheetfile" "([^"]+)"', sheet)[1]
    parent_ports = set(re.findall(r'\(pin "([^"]+)" (\w+)', sheet))
    child_ports = set()
    for node in parser.nodes((PROJECT / filename).read_text(encoding="utf-8")):
        match = re.match(r'\(hierarchical_label "([^"]+)"\s+\(shape (\w+)\)', node)
        if match:
            child_ports.add(match.groups())
    assert parent_ports == child_ports, f"Hierarchy mismatch: {filename}"
    sheet_count += 1
assert sheet_count == 7
list(parser.nodes((PROJECT / "AMR_Power.kicad_sym").read_text(encoding="utf-8")))

for filename in ["AMR_Power_Safety_A.kicad_pcb", "AMR_Power_Safety_A.kicad_pro",
                 "AMR_Power_Safety_A.kicad_prl", "sym-lib-table"]:
    assert hashlib.sha256((PROJECT / filename).read_bytes()).digest() == \
        hashlib.sha256((BACKUP / filename).read_bytes()).digest(), \
        f"Out-of-scope native change: {filename}"

old_erc = erc_signatures(REPORT / "before-erc.json")
new_erc = erc_signatures(REPORT / "after-erc.json")
assert not new_erc, "Final source draft must have zero ERC findings"
print(json.dumps({
    "preservation_and_hierarchy": "PASS",
    "components_before": len(before_values), "components_after": len(after_values),
    "nets_before": len(before_nets), "nets_after": len(after_nets),
    "erc_before": len(old_erc), "erc_after": len(new_erc),
    "erc_removed": len(old_erc - new_erc),
    "erc_added_count": len(new_erc - old_erc),
    "erc_added_preview": sorted(new_erc - old_erc)[:8],
    "added_components": sorted(set(after_values) - set(before_values)),
    "scope": "Source checks only; no ratings, safety, fabrication or hardware approval",
}, indent=2))
