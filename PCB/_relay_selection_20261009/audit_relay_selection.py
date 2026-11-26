"""Generate source-only relay review evidence; never modify native KiCad files."""
from pathlib import Path
import hashlib
import json
import math
import subprocess
import xml.etree.ElementTree as ET

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
NATIVE = REPO / 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
CLI = Path('C:/Program Files/KiCad/9.0/bin/kicad-cli.exe')
NAMES = [f'{n:02d}_{s}.kicad_sch' for n, s in enumerate(
    ['pack_entry', 'branch_fuses', 'drive_safety', 'arm_safety',
     'current_monitoring', 'regulators_logic', 'connectors'], 1)] + [
    'AMR_Power_Safety_A.kicad_sch', 'AMR_Power.kicad_sym', 'AMR_Power.bak',
    'AMR_Power_Safety_A.kicad_pcb', 'AMR_Power_Safety_A.kicad_pro',
    'AMR_Power_Safety_A.kicad_prl', 'sym-lib-table']


def hashes():
    return {name: hashlib.sha256((NATIVE / name).read_bytes()).hexdigest()
            for name in NAMES}


def graph(path):
    doc = ET.parse(path)
    comps = {}
    for comp in doc.findall('./components/comp'):
        comps[comp.get('ref')] = dict(
            value=comp.findtext('value'), footprint=comp.findtext('footprint'),
            datasheet=comp.findtext('datasheet'),
            libsource=comp.find('libsource').attrib,
            properties=sorted((p.get('name'), p.get('value'))
                              for p in comp.findall('property')))
    nets = {net.get('name'): sorted((node.get('ref'), node.get('pin'))
                                  for node in net.findall('node'))
            for net in doc.findall('./nets/net')}
    return comps, nets


def close(actual, expected):
    assert math.isclose(actual, expected, rel_tol=0.0001), (actual, expected)


def main():
    initial = hashes()
    root = NATIVE / 'AMR_Power_Safety_A.kicad_sch'
    subprocess.run([str(CLI), 'sch', 'export', 'netlist', '--format',
                    'kicadxml', '-o', str(OUT / 'current.xml'), str(root)], check=True)
    subprocess.run([str(CLI), 'sch', 'erc', '--format', 'json', '-o',
                    str(OUT / 'current-erc.json'), str(root)], check=True)
    current = graph(OUT / 'current.xml')
    prior = graph(REPO / 'PCB/_layout_ready_20261008/final.xml')
    changed_comps = sorted(ref for ref in current[0].keys() | prior[0].keys()
                           if current[0].get(ref) != prior[0].get(ref))
    changed_nets = sorted(net for net in current[1].keys() | prior[1].keys()
                          if current[1].get(net) != prior[1].get(net))
    erc = json.loads((OUT / 'current-erc.json').read_text(encoding='utf-8'))
    violations = sum(len(s['violations']) for s in erc['sheets'])
    refs = ['K1', 'L1', 'K3', 'L2', 'K5', 'L3', 'Q1', 'Q2', 'Q4',
            'D1', 'D3', 'D4', 'D5', 'D7', 'D8', 'R1', 'R2', 'R5', 'R12']
    inventory = {ref: dict(current[0][ref], pins={pin: net
                 for net, nodes in current[1].items()
                 for node_ref, pin in nodes if node_ref == ref}) for ref in refs}
    # Screening at reference-temperature resistance: NOT a thermal simulation.
    vmax = 14.6
    cb_power = vmax ** 2 / 103
    cp_power = vmax ** 2 / 225
    cph_power = vmax ** 2 / 320
    working_coils = cb_power + cp_power + cph_power
    gate_i = (vmax - 12) / 100
    gate_zener_power = 12 * (gate_i - 12 / 100000)
    gate_resistor_power = gate_i ** 2 * 100
    close(cb_power, 2.0695145631)
    close(cp_power, 0.9473777778)
    close(cph_power, 0.666125)
    close(working_coils, 3.6830173409)
    close(gate_zener_power, 0.31056)
    close(gate_resistor_power, 0.0676)
    screening = dict(
        full_charge_V=vmax,
        CB_103ohm_each_W=cb_power,
        CP_225ohm_each_W=cp_power,
        CPH_320ohm_each_W=cph_power,
        three_CB_W=3 * cb_power,
        working_CB_CP_CPH_coils_W=working_coils,
        working_coils_minus10pct_resistance_W=working_coils / 0.9,
        illustrative_minus40C_minus10pct_coils_W=working_coils / (0.9 * (1 - 60 * 0.00393)),
        F2_CB_coil_plus_existing_gate_network_W=cb_power + vmax * gate_i,
        F9_CP_CPH_coils_W=cp_power + cph_power,
        F9_two_gate_inputs_ideal12V_W=2 * vmax * (vmax - 12) / 4700,
        working_coils_and_three_gate_inputs_ideal12V_W=(working_coils + vmax * gate_i
                                                     + 2 * vmax * (vmax - 12) / 4700),
        main_ideal12V_zener_W=gate_zener_power,
        main_100ohm_gate_resistor_W=gate_resistor_power,
        low_current_clamp_each_ideal_W=12 * max(0, (vmax - 12) / 4700 - 12 / 100000),
        TVS18_table_screen_MOS_VDS_V=vmax + 29.2,
        assumptions='Reference-temperature coil resistance; ideal 12V gate clamp; '
                    'Nominal values omit harness drop, tolerance, hot/cold and inductive energy; '
                    'separate tolerance and -40C figures are explicitly illustrative copper models, '
                    'not requirements or manufacturer guarantees. '
                    'TVS table clamp screen is not measured or temperature-qualified.')
    assert initial == hashes(), 'Native files changed during audit'
    result = dict(native_source_hashes=initial, native_unchanged_during_audit=True,
                  components=len(current[0]), named_nets=len(current[1]),
                  changed_components_vs_dated_checkpoint=changed_comps,
                  changed_nets_vs_dated_checkpoint=changed_nets,
                  erc_violations=violations, relay_inventory=inventory,
                  arithmetic_screening=screening,
                  visual_gate='NOT VERIFIED by this bounded source/part review',
                  hardware='NOT RUN', simulation='NOT RUN')
    (OUT / 'audit.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items()
                      if k not in ['native_source_hashes', 'relay_inventory']}, indent=2))
    assert not changed_comps and not changed_nets, 'Electrical checkpoint differs; inspect before relying on it'
    assert violations == 0, 'Fresh ERC findings require review'


if __name__ == '__main__':
    main()
