"""Independent recipe-to-netlist checks; exported evidence only, no CAD writes."""
import argparse
import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
s = importlib.util.spec_from_file_location('graph', HERE.parent / '_direct_converter_integration_20261013' / 'verify_integration.py')
g = importlib.util.module_from_spec(s)
s.loader.exec_module(g)


def check(path):
    comps, nets = g.graph(path)
    checks = []

    def expect(label, result):
        checks.append({'check': label, 'pass': bool(result)})

    def n(r, p):
        found = [name for name, members in nets.items() if (r, str(p)) in members]
        return found[0] if len(found) == 1 else None

    def same(label, *pins):
        names = [n(*p) for p in pins]
        expect(label, None not in names and len(set(names)) == 1)

    def mpn(ref):
        f = g.fields_by_name(comps.get(ref, []))
        return f.get('MPN') or f.get('Manufacturer Part Number') or ''

    def bridge(ref, a, b):
        actual = {n(ref, 1), n(ref, 2)}
        expect(f'{ref} connects only required endpoints',
               None not in actual and len(actual) == 2 and actual == {n(*a), n(*b)})

    expected = {'MOD2': 'LM51551DSSR', 'U14': 'TPS26630RGER',
                'Q14': 'CSD18540Q5B', 'D14': 'STPS20L60CT',
                'L6': 'SRP1770TA-6R8M', 'R100': 'WSL2512R0080FEA',
                'R109': 'RT0805BRD07180KL', 'R110': 'RT0805BRD0710KL',
                'R112': 'RT0805BRD074K7L',
                'R113': 'RT0805BRD07140KL', 'R114': 'RT0805BRD0710KL',
                'R115': 'RT0805BRD07150KL', 'R116': 'RT0805BRD072K49L',
                'R117': 'RT0805BRD0710KL', 'R118': 'RT0805BRD07140KL',
                'R119': 'RT0805BRD0710KL'}
    for ref, value in expected.items():
        expect(f'{ref} selects {value}', mpn(ref) == value)
    same('F6 feeds boost inductor', ('F6', 2), ('L6', 1))
    same('Switch node joins inductor, drain, parallel diode anodes',
         ('L6', 2), ('Q14', 5), ('D14', 1), ('D14', 3))
    same('MOSFET sources join upper current sense',
         ('Q14', 1), ('Q14', 2), ('Q14', 3), ('R100', 1))
    same('Common source-resistor return and controller grounds',
         ('R100', 2), ('J1', 2), ('MOD2', 4), ('MOD2', 7), ('MOD2', 13), ('U14', 8), ('U14', 25))
    same('Rectifier cathode feeds raw bank and eFuse IN/IN_SYS',
         ('D14', 2), ('U14', 1), ('U14', 2), ('U14', 5))
    same('eFuse output feeds retained Orin shunt', ('U14', 17), ('U14', 18), ('RSH3', 1))
    expect('Raw input, protected output and common return remain distinct',
           None not in {n('U14', 1), n('U14', 17), n('J1', 2)} and
           len({n('U14', 1), n('U14', 17), n('J1', 2)}) == 3)
    bridge('R102', ('MOD2', 3), ('Q14', 4))
    bridge('R103', ('Q14', 4), ('Q14', 1))
    bridge('R104', ('F6', 2), ('MOD2', 1))
    bridge('R105', ('R100', 1), ('MOD2', 5))
    bridge('R106', ('F6', 2), ('MOD2', 12))
    bridge('R107', ('MOD2', 12), ('J1', 2))
    bridge('R108', ('MOD2', 10), ('J1', 2))
    bridge('R109', ('U14', 1), ('MOD2', 8))
    bridge('R110', ('MOD2', 8), ('J1', 2))
    bridge('R112', ('U14', 10), ('J1', 2))
    bridge('R113', ('U14', 1), ('U14', 6))
    bridge('R114', ('U14', 6), ('J1', 2))
    # OVP two series uppers have an intentional intermediate node.
    ov_150 = {n('R115', 1), n('R115', 2)}
    ov_249 = {n('R116', 1), n('R116', 2)}
    intersection = ov_150 & ov_249
    expect('OVP upper chain raw ->150k ->2.49k ->OVP',
           len(intersection) == 1 and None not in ov_150 | ov_249 and
           n('U14', 1) in ov_150 and n('U14', 7) in ov_249 and
           n('U14', 1) != n('U14', 7))
    bridge('R117', ('U14', 7), ('J1', 2))
    bridge('R118', ('U14', 17), ('U14', 15))
    bridge('R119', ('U14', 15), ('J1', 2))
    for pin in (3, 4, 11, 12, 13, 14, 16, 19, 20, 21, 22, 23, 24):
        name = n('U14', pin)
        expect(f'U14.{pin} deliberately unused', name is not None and len(nets[name]) == 1)
    name = n('MOD2', 11)
    expect('Boost PGOOD deliberately unused', name is not None and len(nets[name]) == 1)
    orin_refs = {ref for ref, c in comps.items()
                 if g.scalar(g.one(c, 'sheetpath'), 'names') == '/Orin Converter/'}
    expect('Every physical Orin part has a selected MPN', all(mpn(ref) for ref in orin_refs))
    expect('Every physical Orin part has a footprint',
           all(g.scalar(comps[ref], 'footprint') for ref in orin_refs))
    failures = [c['check'] for c in checks if not c['pass']]
    return {'status': 'PASS_TRANSLATION' if not failures else 'FINDINGS',
            'source_export': str(path), 'checks': checks, 'failures': failures,
            'limits': 'Power/controller/divider mapping only. COMP/cap-bank mapping, library geometry, readability, startup/OV/thermal and PCB preservation need separate evidence.'}


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('netlist', type=Path)
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    result = check(a.netlist)
    text = json.dumps(result, indent=2)
    if a.output:
        a.output.write_text(text + '\n', encoding='utf-8')
    print(text)
    raise SystemExit(bool(result['failures']))
