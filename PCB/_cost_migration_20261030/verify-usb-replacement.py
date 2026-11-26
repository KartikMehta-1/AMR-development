"""Check the reviewed buck circuit against a native exported KiCad netlist.

Read-only: no native KiCad file is opened or changed. This is an electrical
translation gate, not a switching/thermal simulation or hardware qualification.
"""
import argparse
import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location(
    'graph_helpers', HERE.parent / '_direct_converter_integration_20261013' / 'verify_integration.py')
graph = importlib.util.module_from_spec(spec)
spec.loader.exec_module(graph)


def check(path):
    comps, nets = graph.graph(path)
    errors = []
    checks = []

    def mpn(ref):
        f = graph.fields_by_name(comps.get(ref, []))
        return f.get('MPN') or f.get('Manufacturer Part Number') or ''

    def expect(description, result):
        checks.append({'check': description, 'pass': bool(result)})
        if not result:
            errors.append(description)

    def node(ref, pin):
        found = [name for name, members in nets.items() if (ref, str(pin)) in members]
        if len(found) != 1:
            errors.append(f'{ref}.{pin} expected one net, got {found}')
            return None
        return found[0]

    def equal(description, *pins):
        names = [node(*p) for p in pins]
        expect(description, None not in names and len(set(names)) == 1)

    expect('MOD3 is the exact TPS56837RPAR', mpn('MOD3') == 'TPS56837RPAR')
    expect('Obsolete series feedback R92 removed', 'R92' not in comps)
    equal('F8 feeds VIN/input capacitors/EN upper', ('F8', 2), ('MOD3', 8),
          ('C56', 1), ('C57', 1), ('C58', 1), ('C65', 1), ('R96', 1))
    equal('EN divider midpoint drives EN', ('MOD3', 1), ('R96', 2), ('R97', 1))
    equal('Both grounds share common return', ('MOD3', 3), ('MOD3', 9),
          ('J1', 2), ('C56', 2), ('R97', 2), ('R93', 2), ('R94', 2), ('C66', 2))
    equal('Switch node only intended local components', ('MOD3', 6), ('L5', 1), ('C63', 2))
    equal('Bootstrap uses populated 0R feed', ('MOD3', 7), ('R95', 1))
    equal('Bootstrap cap upper connected after feed resistor', ('R95', 2), ('C63', 1))
    equal('Buck output reaches existing protection input', ('L5', 2), ('U9', 5),
          ('C59', 1), ('C60', 1), ('C61', 1), ('C62', 1), ('R91', 1), ('C64', 1))
    equal('Feedback divider and feedforward reach FB', ('MOD3', 2), ('R91', 2),
          ('R93', 1), ('C64', 2))
    equal('MODE resistor reaches MODE pin', ('MOD3', 10), ('R94', 1))
    equal('Soft-start capacitor reaches SS pin', ('MOD3', 5), ('C66', 1))
    switch_members = nets.get(node('MOD3', 6), ())
    expect('No unintended switch-node connections',
           set(switch_members) == {('MOD3', '6'), ('L5', '1'), ('C63', '2')})
    expect('PG intentionally unused', len(nets.get(node('MOD3', 4), ())) == 1)
    expect('VIN/output/ground distinct',
           len({node('MOD3', 8), node('U9', 5), node('MOD3', 9)}) == 3)
    expected = {
        'R91': 'RT0805BRD0773K2L', 'R93': 'RT0805BRD0710KL',
        'R94': 'CRCW080530K1FKEA', 'R95': 'CRCW08050000Z0EA',
        'R96': 'CRCW0805100KFKEA', 'R97': 'CRCW080527K4FKEA',
        'L5': '744325330', 'C66': 'C0805C473K5RACTU',
        'C64': 'C0805C151J5GACTU',
        **{f'C{i}': 'GRM32ER71E226KE15L' for i in range(59, 63)},
    }
    for ref, selected in expected.items():
        expect(f'{ref} exact selected MPN {selected}', mpn(ref) == selected)
    return {'status': 'PASS_TRANSLATION' if not errors else 'FINDINGS',
            'source_export': str(path), 'checks': checks, 'failures': errors,
            'limits': 'Exact translation only; ERC/readability/library/PCB and physical qualification separate.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('netlist', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = check(args.netlist)
    text = json.dumps(result, indent=2)
    if args.output:
        args.output.write_text(text + '\n', encoding='utf-8')
    print(text)
    raise SystemExit(bool(result['failures']))
