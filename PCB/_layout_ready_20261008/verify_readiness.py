"""Source-only comparison; writes verification evidence, never native files."""
import copy
import hashlib
import json
import runpy
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

OUT = Path(__file__).resolve().parent
H = runpy.run_path(str(OUT.parent / '_readability_cleanup_20261008/layout_tools.py'))
C, CS, P = H['child'], H['children'], H['prop']


def graph(path):
    root = ET.parse(path)
    comps = {a.get('ref'): (a.findtext('value'), a.findtext('footprint'),
                           a.findtext('datasheet'), a.find('libsource').attrib)
             for a in root.findall('./components/comp')}
    nets = {a.get('name'): frozenset((n.get('ref'), n.get('pin')) for n in a.findall('node'))
            for a in root.findall('./nets/net')}
    return comps, nets


def verify(prefix, directory):
    before = graph(OUT / 'before.xml')
    after = graph(OUT / (prefix + '.xml'))
    intended_changes = []
    if prefix == 'final':
        old_value = '1N5824 5A 40V CATCH DIODE - PROVISIONAL'
        new_value = '1N5824 5A 30V CATCH DIODE - PROVISIONAL'
        assert before[0]['D10'][0] == old_value and after[0]['D10'][0] == new_value
        before[0]['D10'] = (new_value,) + before[0]['D10'][1:]
        intended_changes = ['D10 caption corrected from 40V to manufacturer-rated 30V; part and connectivity unchanged']
    assert before == after, ('Component or named-net membership changed',
                            [n for n in before[1].keys() | after[1].keys() if before[1].get(n) != after[1].get(n)])
    old = H['parse']((OUT / 'baseline/AMR_Power_Safety_A.kicad_sch').read_text(encoding='utf-8'))
    new = H['parse']((directory / 'AMR_Power_Safety_A.kicad_sch').read_text(encoding='utf-8'))
    def sheets(root):
        result = {}
        for s in CS(root, 'sheet'):
            d = copy.deepcopy(s)
            d[:] = [a for a in d if not (isinstance(a, list) and a[0] in ['at', 'size'])]
            for p in CS(d, 'property'):
                p[:] = p[:3]
            for p in CS(d, 'pin'):
                p[:] = [a for a in p if not (isinstance(a, list) and a[0] in ['at', 'effects'])]
            result[C(s, 'uuid')[1]] = d
        return result
    assert sheets(old) == sheets(new), 'Hierarchy identities/types/instances changed'
    assert C(old, 'uuid') == C(new, 'uuid')
    assert CS(old, 'symbol') == CS(new, 'symbol')
    assert CS(old, 'lib_symbols') == CS(new, 'lib_symbols')
    old_notes = {C(n, 'uuid')[1]: n[1] for n in CS(old, 'text')}
    new_notes = {C(n, 'uuid')[1]: n[1] for n in CS(new, 'text')}
    assert all(new_notes.get(k) == v for k, v in old_notes.items()), 'Original warning text changed'
    labels = CS(new, 'label')
    wires = CS(new, 'wire')
    ports = [p for s in CS(new, 'sheet') for p in CS(s, 'pin')]
    assert len(labels) == len(wires) == len(ports) == 90
    for p in ports:
        xy = tuple(map(float, C(p, 'at')[1:3]))
        linked = [w for w in wires if xy in [tuple(map(float, q[1:])) for q in C(w, 'pts')[1:]]]
        assert len(linked) == 1, ('Missing or ambiguous stub', p[1])
        endpoints = [tuple(map(float, q[1:])) for q in C(linked[0], 'pts')[1:]]
        ex = next(q for q in endpoints if q != xy)
        lab = [l for l in labels if tuple(map(float, C(l, 'at')[1:3])) == ex]
        assert len(lab) == 1 and lab[0][1].rsplit('/', 1)[-1] == p[1], ('Stub net label mismatch', p[1])
    for original in (OUT / 'baseline').iterdir():
        if original.name == 'AMR_Power_Safety_A.kicad_sch':
            continue
        if prefix == 'final' and original.name == '06_regulators_logic.kicad_sch':
            original_text = original.read_text(encoding='utf-8')
            assert original_text.count(old_value) == 1
            assert original_text.replace(old_value, new_value) == (directory / original.name).read_text(encoding='utf-8'), 'Sheet 06 changed beyond the exact D10 caption'
            continue
        assert original.read_bytes() == (directory / original.name).read_bytes(), ('Non-root native changed', original.name)
    erc = {label: sum(len(s['violations']) for s in json.loads((OUT / path).read_text())['sheets'])
           for label, path in [('before', 'before-erc.json'), ('after', prefix + '-erc.json')]}
    assert erc == {'before': 0, 'after': 0}, erc
    hashes = {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in directory.iterdir()
              if f.is_file() and (OUT / 'baseline' / f.name).exists()}
    result = dict(electrical_identity='PASS', components=len(after[0]), named_nets=len(after[1]),
                  erc=erc, hierarchy_identity='PASS', original_notes='preserved',
                  child_and_other_native_files='exact D10 caption exception only' if intended_changes else 'byte-identical', connected_labelled_stubs=len(ports),
                  intended_changes=intended_changes,
                  native_source_hashes=hashes, visual_gate='separate review required')
    (OUT / (prefix + '-verification.json')).write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'native_source_hashes'}, indent=2))


if __name__ == '__main__':
    mode = sys.argv[1]
    directory = OUT / mode if mode.startswith('candidate-') else OUT.parent / 'AMR_Power_Safety_A/AMR_Power_Safety_A'
    verify(mode, directory)
