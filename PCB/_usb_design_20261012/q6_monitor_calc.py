"""Q6 + full 2.21M OV-monitor interval screen; JSON stdout, no writes.

Current source remains untouched. Positive nodal currents inject into a node;
Q6 drain leakage is a NONNEGATIVE sink, not a symmetric noise source.
Bounds retain usb_coordination_calc.py reference/bias/resistor allocations.
Catalog conditions and unresolved qualifications are stated in the output.
"""
import itertools
import json
import sys

sys.stdout.reconfigure(encoding="utf-8")


def corners(nom, tol):
    return (nom * (1 - tol), nom * (1 + tol))


raw = [vfb * (1 + rt / rb) + ifb * rt
       for vfb, rt, rb, ifb in itertools.product(
           (.985, 1.015), corners(100249, .0015),
           corners(24600, .0015), (-50e-9, 50e-9))]
raw_normal = (min(raw) - .015, max(raw) + .015)


def monitor_screen(q6_leak_max):
    rows, enable, slopes = [], [], []
    q6_values = (0.0,) if q6_leak_max == 0 else (0.0, q6_leak_max)
    for rt, rb, rr, rd, rh, en_t, en_b, vr, vos, ibp, ibm, ien, iq6 in itertools.product(
        corners(11000, .0015), corners(10000, .0015),
        corners(4990, .0035), corners(1e6, .0035), corners(2.21e6, .0035),
        corners(27400, .0035), corners(10000, .0035),
        corners(2.5, .0008), (-.00407, .00407),
        (-1.2e-9, 1.2e-9), (-1.2e-9, 1.2e-9),
        (-.1001e-6, .1001e-6), q6_values,
    ):
        gf, gd, gh, gt, gb = 1 / rr, 1 / rd, 1 / rh, 1 / en_t, 1 / en_b
        a, d = gf + gd + gh, gt + gb + gh
        det = a * d - gh * gh
        # Net EN injection = U9/comparator signed allocation MINUS Q6 sink.
        ien_net = ien - iq6
        alpha = gh * gt / det
        beta = (gf * vr * d + ibp * d + gh * ien_net) / det
        k, rs = rb / (rt + rb), rt * rb / (rt + rb)
        rising = (beta + vos + ibm * rs) / (k - alpha)
        # While output LOW, EN is clamped: Q6 leakage changes output current,
        # not the clamped-node threshold. Retain independent VOL=0..0.25V.
        falls = [((gf * vr + gh * vol + ibp) / a + vos + ibm * rs) / k
                 for vol in (0.0, .25)]
        rows.append((rising, min(falls), max(falls)))
        for vin in raw_normal:
            enable.append((a * (gt * vin + ien_net) + gh * (gf * vr + ibp)) / det)
        slopes.append(-gh / det / (k - alpha))
    return {
        "corners": len(rows),
        "q6_sink_A": [0.0, q6_leak_max],
        "rising_V": [min(r[0] for r in rows), max(r[0] for r in rows)],
        "falling_V": [min(r[1] for r in rows), max(r[2] for r in rows)],
        "released_EN_V": [min(enable), max(enable)],
        "EN_margin_above_U9_max_1p23V": min(enable) - 1.23,
        "static_reset_margin_V": min(r[1] for r in rows) - raw_normal[1],
        "normal_peak_to_earliest_OV_V": min(r[0] for r in rows) - raw_normal[1],
        "rising_sensitivity_V_per_Q6_sink_A": [min(slopes), max(slopes)],
    }


# OFF sink check includes all original EN-node paths plus new hysteresis path.
def forced_low_screen(rq):
    vals, currents = [], []
    for rr, rd, rh, et, eb, vr, ibp, ien in itertools.product(
        corners(4990, .0035), corners(1e6, .0035), corners(2.21e6, .0035),
        corners(27400, .0035), corners(10000, .0035),
        corners(2.5, .0008), (-1.2e-9, 1.2e-9), (-.1001e-6, .1001e-6),
    ):
        gf, gd, gh, gt, gb = 1 / rr, 1 / rd, 1 / rh, 1 / et, 1 / eb
        a, d = gf + gd + gh, gt + gb + gh + 1 / rq
        ve = (a * (gt * 23.0 + ien) + gh * (gf * vr + ibp)) / (a * d - gh * gh)
        vals.append(ve)
        currents.append(ve / rq)
    return {"effective_R_ohm": rq, "max_EN_V": max(vals),
            "max_Q6_sink_A": max(currents), "shutdown_margin_V": .54 - max(vals)}


# Both gates resolve Value/procurement mismatch to1%; same100K TCR allocation.
# IGSS is a deliberately conservative diagnostic allocation, not a hot
# VGS0/drain-live manufacturer limit. VDD-0.4 is ST's <=4mA GPIO DC screen.
def gate_screen(r47_nom, r48_nom):
    gate, lowrail, req_voh, dc_load = [], [], [], []
    for r47, r48, ig in itertools.product(corners(r47_nom, .02), corners(r48_nom, .02), (-10e-6, 10e-6)):
        ratio, rth = r48 / (r47 + r48), r47 * r48 / (r47 + r48)
        gate.append(3.3 * ratio - ig * rth)
        lowrail.append((3.3 * .95 - .4) * ratio - ig * rth)
        req_voh.append((2.5 + ig * rth) / ratio)
        dc_load.append(3.3 * 1.05 / (r47 + r48) + ig * ratio)
    return {
        "R47_R48_ohm": [r47_nom, r48_nom],
        "nominal3p3V_driver_gate_V": [min(gate), max(gate)],
        "minimum_VOH_for_VGS2p5_V": max(req_voh),
        "STM_VDD_assumed_min_V": 3.3 * .95,
        "STM_VOH_screen_V": 3.3 * .95 - .4,
        "gate_at_minVDD_and_ST_VOH_bound_V": [min(lowrail), max(lowrail)],
        "gate_margin_above2p5V_at_minVDD_V": min(lowrail) - 2.5,
        "minimum_STM_VDD_with0p4V_drop_V": max(req_voh) + .4,
        "max_DC_GPIO_source_A": max(dc_load),
        "instantaneous_gate0_step_upper_A": 3.3 * 1.05 / (r47_nom * .98),
        "HiZ_gate_10uA_injection_upper_V": 10e-6 * r48_nom * 1.02,
        "brownout_VDD2p7_VOH2p3V_meets2p5_gate": False,
    }


legacy_gate = gate_screen(1000, 100000)
candidate_gate = gate_screen(330, 10000)

baseline = monitor_screen(0.0)
hot = monitor_screen(10e-6)
room = forced_low_screen(6.5)
hot_accept = forced_low_screen(100.0)
assert hot["rising_V"][0] < baseline["rising_V"][0]
assert abs(baseline["rising_V"][0] - 5.197616127202516) < 1e-12
assert abs(baseline["falling_V"][0] - 5.191058531759173) < 1e-12
assert hot["falling_V"] == baseline["falling_V"]
assert hot["static_reset_margin_V"] > 0
assert hot["EN_margin_above_U9_max_1p23V"] > 0
assert room["max_EN_V"] < .54 and hot_accept["max_EN_V"] < .54
assert candidate_gate["gate_margin_above2p5V_at_minVDD_V"] > 0
assert candidate_gate["max_DC_GPIO_source_A"] < .004
print(json.dumps({
    "method": "independent deterministic interval corners, not Monte Carlo or device simulation",
    "selected_Q6_MPN": "Nexperia BSS138BK,215",
    "pinmap": {"1": "G", "2": "S", "3": "D"},
    "retained_R47_R48_ohm": [1000, 100000],
    "preferred_candidate_R47_R48_ohm": [330, 10000],
    "R47_R48_proposed_tolerance": "1%; gate screen +1% TCR allocation over100K",
    "monitor_preserved_allocations": {
        "reference_relative": .0008, "comparator_offset_V": .00407,
        "input_bias_abs_A": 1.2e-9, "U9_and_HiZ_signed_A": .1001e-6,
        "sense_R_relative": .0015, "other_monitor_R_relative": .0035,
        "hysteresis_R_ohm": 2210000,
    },
    "raw_converter_DC_V": [min(raw), max(raw)],
    "raw_with_allocated_AC_V": raw_normal,
    "previous_Q6_excluded_screen": baseline,
    "Q6_hot10uA_VGS0_screen": hot,
    "legacy_gate_screen": legacy_gate,
    "preferred_candidate_gate_screen": candidate_gate,
    "Q6_25C_RDS6p5ohm_screen": room,
    "Q6_hot_acceptance_100ohm_NOT_catalog_guarantee": hot_accept,
    "absolute_effective_hot_R_limit_from0p9mA_0p54V_ohm": .54 / .0009,
    "qualification_holds": [
        "BSS138BK 2.5V RDS6.5ohm guaranteed at25C only; no hot2.5V RDS maximum",
        "100ohm hot effective sink ceiling is proposed bench acceptance, not extrapolated maker guarantee",
        "10uA IDSS at150C/60V assumes VGS0; even candidateHiZ gate~0.102V is not that test condition",
        "gate IGSS10uA catalog test is25C/20V, not guaranteed hotHiZ gate injection",
        "STM VDD3.135Vmin, pushpull <=4mA VOH=VDD-0.4 screen assumes actual pin/grade and PCB-B supply qualify",
        "candidate 330ohm initial gate step~10.7mA is transient estimate, not a guaranteed settling-time or GPIO compliance result",
        "comparator HiZ0.1nA is TYP, MAX blank: retained allocation is not a catalog bound or POR/poweroff qualification",
        "aging, solder shift, thermal hysteresis, ground offset and extra resistor drift excluded",
        "AC15mV allocation, converter fault slew, comparator/reference POR and U9 turnoff delay unqualified",
        "raw-input/U9 fault voltage limited to23V in sink calculation; transient qualification still required",
        "no5.25V clamp, no6A continuous guarantee, no fabrication readiness",
    ],
}, indent=2))
