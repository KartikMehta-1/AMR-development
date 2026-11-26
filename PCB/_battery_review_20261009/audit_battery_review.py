"""Saved-source audit and illustrative battery/thermal calculations; no native edits."""
from pathlib import Path
import importlib.util
import json
import math
import subprocess
import sys

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
PRIOR = REPO / 'PCB/_relay_selection_20261009'
spec = importlib.util.spec_from_file_location('relay_audit', PRIOR / 'audit_relay_selection.py')
relay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(relay)


def calculations():
    vmax = 14.7  # Charger nominal CV plus stated tolerance; not transient ceiling.
    resistances = {'K1_CB': 103, 'K3_CP': 225, 'K5_CPH': 320}
    coils = []
    for temp in (-20, 0, 20, 60):
        for tolerance in (1.0, 0.9):
            row = {'initial_coil_C': temp, 'reference_R_factor': tolerance}
            row['coils'] = {ref: {'R_ohm': r * tolerance * (1 + 0.00393 * (temp - 20)),
                                     'power_W': vmax ** 2 / (r * tolerance * (1 + 0.00393 * (temp - 20)))}
                            for ref, r in resistances.items()}
            row['total_W'] = sum(v['power_W'] for v in row['coils'].values())
            coils.append(row)

    gate = []
    for rfeed in (100, 4700):
        feed_i = (vmax - 12) / rfeed
        pz = 12 * (feed_i - 12 / 100000)
        low_12V_point_pz = 11.4 * ((vmax - 11.4) / (rfeed * 0.99) - 11.4 / 101000)
        gate.append(dict(feed_ohm=rfeed, zener_ideal12V_W=pz,
                         resistor_ideal12V_W=feed_i ** 2 * rfeed,
                         network_input_ideal12V_W=vmax * feed_i,
                         illustrative_11p4V_point_minus1pct_feed_W=low_12V_point_pz,
                         standard_pad_Tj_at60C_ideal_C=60 + 330 * pz,
                         standard_pad_Tj_at60C_illustrative_point_C=60 + 330 * low_12V_point_pz,
                         unclamped_gate_at10V_nominal_V=10 * 100000 / (100000 + rfeed),
                         unclamped_gate_at10V_resistor_tolerance_V=10 * 99000 / (99000 + rfeed * 1.01),
                         feed_parallel_pull_ohm=1 / (1 / rfeed + 1 / 100000),
                         illustrative_344pF_small_signal_RC_us=(1 / (1 / rfeed + 1 / 100000)) * 344e-12 * 1e6))
        gate[-1]['any_passive_DC_clamp_power_bound_W'] = vmax ** 2 / (4 * rfeed * 0.99)
        gate[-1]['gate_shorted_feed_resistor_power_bound_W'] = vmax ** 2 / (rfeed * 0.99)
    assert math.isclose(gate[0]['zener_ideal12V_W'], 0.32256)
    assert gate[0]['standard_pad_Tj_at60C_ideal_C'] > 150
    assert gate[1]['any_passive_DC_clamp_power_bound_W'] < 0.012

    scenarios = []
    for name, load, eta in (
            ('allocated_with_arm_ceiling', dict(logic=6.4, usb=23, orin=63, arm=37.5),
             dict(logic=0.85, usb=0.9, orin=0.9, arm=0.85)),
            ('converter_capacity_case', dict(logic=10, usb=40, orin=75, arm=37.5),
             dict(logic=0.85, usb=0.9, orin=0.9, arm=0.85))):
        input_p = sum(load[k] / eta[k] for k in load) + 5
        loss = sum(load[k] / eta[k] - load[k] for k in load)
        rows = []
        for v in (14.7, 12.8, 11.0, 10.0):
            nonmotor = input_p / v
            for drive in (0, 5, 10, 15):
                rows.append(dict(voltage_V=v, illustrative_drive_bus_A=drive,
                                 non_drive_A=nonmotor, total_A=nonmotor + drive,
                                 margin_to_24A_typical_65C_fuse_load_A=24 - nonmotor - drive))
        scenarios.append(dict(name=name, output_allowances_W=load,
                              assumed_efficiencies=eta, non_drive_battery_W=input_p,
                              converter_loss_only_W=loss, rows=rows))

    return dict(
        assumptions='All scenarios are algebraic screens, NOT measurements or simulations. '
                    '14.7V provisional upper normal CV scenario from charger tolerance, not pack/transient maximum; coil initial temperatures '
                    'and 0.00393/C copper model do not define the robot ambient requirement. '
                    'Coil self-heating, harness drop and temperature-dependent zener curves omitted. '
                    '11.4V zener point is a 25C datasheet-point illustration, not a hot clamp bound. '
                    '344pF RC uses typical nonlinear-device capacitance and is not switching timing proof. '
                    'Battery power retains unqualified historical5W control allowance; drive currents '
                    'are hypothetical branch-input cases, not motor ratings. Fuse24A is maker typical '
                    'load figure at65C, not an electronic cutoff or guaranteed clearing threshold.',
        photo_nominal_energy_Wh=12.8 * 18,
        provisional_upper_normal_CV_V=vmax,
        photo_3C_arithmetic_A=3 * 18,
        coil_scenarios=coils, gate_feed_comparison=gate,
        battery_scenarios=scenarios,
        main_small_zener_standard_pad_power_at60C_absolute_ceiling_W=(150 - 60) / 330,
        revised_all_gate_inputs_plus_nominal_coils_W=sum(vmax ** 2 / r for r in resistances.values())
                                                      + 3 * gate[1]['network_input_ideal12V_W'])


def main():
    after = '--after' in sys.argv
    prefix = 'final' if after else 'current'
    initial = relay.hashes()
    root = relay.NATIVE / 'AMR_Power_Safety_A.kicad_sch'
    subprocess.run([str(relay.CLI), 'sch', 'export', 'netlist', '--format', 'kicadxml',
                    '-o', str(OUT / f'{prefix}.xml'), str(root)], check=True)
    subprocess.run([str(relay.CLI), 'sch', 'erc', '--format', 'json',
                    '-o', str(OUT / f'{prefix}-erc.json'), str(root)], check=True)
    current = relay.graph(OUT / f'{prefix}.xml')
    prior = relay.graph(PRIOR / 'current.xml')
    changed_comps = sorted(ref for ref in current[0].keys() | prior[0].keys()
                           if current[0].get(ref) != prior[0].get(ref))
    changed_nets = sorted(net for net in current[1].keys() | prior[1].keys()
                          if current[1].get(net) != prior[1].get(net))
    erc = json.loads((OUT / f'{prefix}-erc.json').read_text(encoding='utf-8'))
    violations = sum(len(s['violations']) for s in erc['sheets'])
    assert initial == relay.hashes(), 'Native changed during saved-source audit'
    result = dict(native_source_hashes=initial, native_unchanged_during_audit=True,
                  components=len(current[0]), named_nets=len(current[1]), erc_violations=violations,
                  changed_components_vs_relay_review=changed_comps,
                  changed_nets_vs_relay_review=changed_nets,
                  calculations=calculations(), visual='NOT VERIFIED',
                  hardware='NOT RUN', simulation='NOT RUN')
    (OUT / ('final-audit.json' if after else 'audit.json')).write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k not in ('native_source_hashes', 'calculations')}, indent=2))
    print(json.dumps(result['calculations']['gate_feed_comparison'], indent=2))
    print(json.dumps([{k: v for k, v in case.items() if k != 'rows'}
                      for case in result['calculations']['battery_scenarios']], indent=2))
    if after:
        assert changed_comps == ['R1'] and not changed_nets
        expected = dict(prior[0]['R1'], value='4.7k')
        assert current[0]['R1'] == expected, 'Only R1 value may differ electrically'
        before = json.loads((OUT / 'before-audit.json').read_text(encoding='utf-8'))
        assert [name for name in initial if initial[name] != before['native_source_hashes'][name]] == ['01_pack_entry.kicad_sch']
    else:
        assert not changed_comps and not changed_nets, 'Saved electrical source changed; inspect before design edits'
    assert violations == 0, 'Fresh ERC findings require review'


if __name__ == '__main__':
    main()
