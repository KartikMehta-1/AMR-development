"""Read-only migration gate over KiCad CLI-exported .net files only."""
import argparse
import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
HELPER = HERE.parent / '_direct_converter_integration_20261013' / 'verify_integration.py'
spec = importlib.util.spec_from_file_location('export_graph', HELPER)
net = importlib.util.module_from_spec(spec)
spec.loader.exec_module(net)


def sheet(component):
    return net.scalar(net.one(component, 'sheetpath'), 'names')


def audit(before, after):
    old, oldnets = net.graph(before)
    new, newnets = net.graph(after)
    converter_sheets = {'/Orin Converter/', '/USB Converter/'}
    old_converter = {r for r, c in old.items() if sheet(c) in converter_sheets}
    new_converter = {r for r, c in new.items() if sheet(c) in converter_sheets}
    stable = set(old) - old_converter
    missing = sorted(stable - set(new))
    failures = [f'Non-converter reference missing: {r}' for r in missing]

    # Compare whole connectivity equivalence classes restricted to retained
    # external pins; this detects accidental joins/splits regardless of net code.
    def groups(nets):
        return {frozenset(p for p in members if p[0] in stable)
                for members in nets.values()} - {frozenset()}
    lost_groups = groups(oldnets) - groups(newnets)
    added_groups = groups(newnets) - groups(oldnets)
    if lost_groups or added_groups:
        failures.append('Connectivity between retained external pins changed')

    # Named interfaces also remain traceable, even if their connected converter
    # pins are deliberately replaced by a different IC topology.
    interface_deltas = []
    for name, members in oldnets.items():
        retained = frozenset(p for p in members if p[0] in stable)
        if retained and not name.startswith('unconnected-'):
            actual = frozenset(p for p in newnets.get(name, ()) if p[0] in stable)
            if actual != retained:
                interface_deltas.append(name)
    if interface_deltas:
        failures.append('Retained named-interface membership changed')

    unexpected_additions = sorted(set(new) - set(old) - new_converter)
    if unexpected_additions:
        failures.append('New reference outside converter sheets requires explicit review')
    return {
        'status': 'PASS_EXTERNAL_GRAPH' if not failures else 'FINDINGS',
        'before': str(before), 'after': str(after),
        'counts': {'old_components': len(old), 'new_components': len(new),
                   'old_nets': len(oldnets), 'new_nets': len(newnets)},
        'retained_nonconverter_references': len(stable),
        'old_converter_refs': sorted(old_converter),
        'new_converter_refs': sorted(new_converter),
        'missing_retained_refs': missing,
        'new_nonconverter_refs_requiring_review': unexpected_additions,
        'changed_named_interfaces': interface_deltas,
        'lost_external_groups': [sorted(g) for g in lost_groups],
        'added_external_groups': [sorted(g) for g in added_groups],
        'failures': failures,
        'scope_limit': 'External connectivity only; new converter pin functions, values, footprints, ERC, readability and PCB preservation require separate checks.'
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('after', type=Path)
    parser.add_argument('--before', type=Path, default=HERE / 'before.net')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = audit(args.before, args.after)
    rendered = json.dumps(result, indent=2)
    if args.output:
        args.output.write_text(rendered + '\n', encoding='utf-8')
    print(rendered)
    raise SystemExit(bool(result['failures']))
