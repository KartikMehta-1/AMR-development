"""Check the approved common-relay plan; never edit the working KiCad project."""
from pathlib import Path
import importlib.util
import json
import math
import subprocess

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
spec = importlib.util.spec_from_file_location(
    'prior_audit', REPO / 'PCB/_relay_selection_20261009/audit_relay_selection.py')
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)


def main():
    initial = prior.hashes()
    previous = REPO / 'PCB/_physical_maps_20261009'
    assert initial == json.loads((previous / 'audit.json').read_text())['native_source_hashes']
    root = prior.NATIVE / 'AMR_Power_Safety_A.kicad_sch'
    subprocess.run([str(prior.CLI), 'sch', 'export', 'netlist', '--format',
                    'kicadxml', '-o', str(OUT / 'current.xml'), str(root)], check=True)
    subprocess.run([str(prior.CLI), 'sch', 'erc', '--format', 'json', '-o',
                    str(OUT / 'current-erc.json'), str(root)], check=True)
    graph = prior.graph(OUT / 'current.xml')
    assert graph == prior.graph(previous / 'current.xml')
    gate_values = {'R1': '4.7k', 'R5': '4.7k DRIVE_GATE_FEED - PROVISIONAL',
                   'R12': '4.7 kOhm ARM_GATE_FEED - PROVISIONAL'}
    for ref, expected in gate_values.items():
        assert graph[0][ref]['value'] == expected, (ref, graph[0][ref]['value'])
    pulldown_values = {'R2': '100 kOhm gate pull-down',
                       'R6': '100k DRIVE_GATE_PULLDOWN - PROVISIONAL',
                       'R13': '100 kOhm ARM_GATE_PULLDOWN - PROVISIONAL'}
    for ref, expected in pulldown_values.items():
        assert graph[0][ref]['value'] == expected, (ref, graph[0][ref]['value'])
    erc = json.loads((OUT / 'current-erc.json').read_text(encoding='utf-8'))
    violations = sum(len(s['violations']) for s in erc['sheets'])
    assert violations == 0
    name = 'Panasonic_CP1a_ACP331_REVIEW_ONLY'
    geometry = json.loads((previous / 'candidate-map.json').read_text())[name]
    assert len(geometry['pads']) == 4
    assert {p['pad'] for p in geometry['pads']} == {'1', '2', '3', '4'}
    maps = {}
    branches = {
        'K3': ('L2', 'DRIVE_ESTOP_OK_POS', 'K3_COIL_LOW', 'DRIVE_FUSED_POS', 'DRIVE_SW_POS'),
        'K5': ('L3', 'ARM_ESTOP_OK_POS', 'K5_COIL_LOW', 'ARM_7V5_UNSW_POS', 'ARM_RELAY_OUT_POS')}
    for ref, (coil, positive, low, com, no) in branches.items():
        for symbol, required in ((coil, {positive, low}), (ref, {com, no})):
            actual = {net for net, nodes in graph[1].items() if any(r == symbol for r, _ in nodes)}
            # Sheet-local labels export with their hierarchy prefix.
            assert {net.rsplit('/', 1)[-1] for net in actual} == required, (symbol, actual)
        nets = dict(zip(('1', '2', '3', '4'), (positive, low, com, no)))
        qualified = {}
        for pad, label in nets.items():
            symbol = coil if pad in ('1', '2') else ref
            matches = [net for net, nodes in graph[1].items()
                       if net.rsplit('/', 1)[-1] == label and any(r == symbol for r, _ in nodes)]
            assert len(matches) == 1, (ref, pad, matches)
            qualified[pad] = matches[0]
        maps[ref] = dict(selected_part='Panasonic CP1a-12V / ACP331',
                         native_implementation='NOT ASSIGNED; conceptual K/L pair retained',
                         footprint=name, physical_legs=4,
                         project_pad_map=[dict(p, net=nets[p['pad']], exported_net=qualified[p['pad']])
                                          for p in geometry['pads']])
    screens = {}
    for voltage in (12.0, 14.7):
        cb, cp, cph = (voltage ** 2 / r for r in (103, 225, 320))
        # Include100k pulldown below the ideal12V clamp threshold.
        gate_v = min(12, voltage * 100000 / 104700)
        gate_i = (voltage - gate_v) / 4700
        screens[str(voltage)] = dict(
            reference_temperature_C=20, CP_each_A=voltage/225, CP_each_W=cp,
            superseded_CPH_each_A=voltage/320, superseded_CPH_each_W=cph,
            K5_increment_A=voltage/225-voltage/320, K5_increment_W=cp-cph,
            F9_two_CP_coils_A=2*voltage/225, F9_two_CP_coils_W=2*cp,
            F9_coils_minus10percent_R_A=2*voltage/(225*.9),
            F9_coils_minus10percent_R_W=2*cp/.9,
            all_three_coils_A=voltage/103+2*voltage/225,
            all_three_coils_W=cb+2*cp,
            all_three_coils_minus10percent_R_A=(voltage/103+2*voltage/225)/.9,
            all_three_coils_minus10percent_R_W=(cb+2*cp)/.9,
            F9_coils_plus_two_ideal_gate_feeds_W=2*cp+2*voltage*gate_i,
            all_coils_plus_three_ideal_gate_feeds_W=cb+2*cp+3*voltage*gate_i)
    assert math.isclose(screens['12.0']['K5_increment_W'], .19)
    assert math.isclose(screens['14.7']['all_three_coils_W'], 4.018761165048544)
    assert initial == prior.hashes()
    result = dict(native_source_hashes=initial, native_unchanged=True,
                  exact_components_and_connectivity_preserved=True, components=len(graph[0]),
                  named_nets=len(graph[1]), erc_violations=violations, relay_maps=maps,
                  arithmetic_screening=screens,
                  assumptions='Fixed20C coil resistance;14.7V normal CV screen, not transient ceiling; '
                  'ideal12V gate clamp plus100k pulldown, not a validated low-current zener model; excludes LEDs/status/monitor '
                  'loads and wiring/contact loss. Does not qualify hot pickup, cold extrema, inductive '
                  'energy, F2/F9 ratings or the old5W allowance.',
                  active_footprint_assignment='NOT DONE', simulation='NOT RUN', hardware='NOT RUN')
    (OUT / 'audit.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ('native_source_hashes', 'relay_maps')}, indent=2))


if __name__ == '__main__':
    main()
