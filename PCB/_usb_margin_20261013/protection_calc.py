"""USB protection revision: deterministic interval screens, JSON stdout only.

No model writes, external modules, Monte Carlo, or device simulation.
Specified static bounds are separated from unresolved analogue/startup limits.
"""
import itertools
import json

# R16 EN pull-down revision:1% initial +100ppm/K over100K =2%.
EN_PD_OHM = 33000
EN_PD_RELATIVE = .02
LOGIC_ZERO_RAIL_OUTPUT_IOFF_ABS_A = 10e-6
U9_EN_LEAK_ABS_A = .1e-6


def c(value, relative):
    return (value * (1-relative), value * (1+relative))


raw = [fb*(1+rt/rb)+ib*rt for fb, rt, rb, ib in itertools.product(
    (.985, 1.015), c(100249, .0015), c(24600, .0015), (-50e-9, 50e-9))]
normal = (min(raw)-.015, max(raw)+.015)


def thresholds(extra_offset=0.0):
    rises, falls, hyst = [], [], []
    for rt, rb, rr, rd, rh, vr, vos, ip, im in itertools.product(
        c(11000, .0015), c(10000, .0015), c(499, .0035),
        c(100000, .0035), c(1000000, .0035), c(2.5, .0008),
        (-.00407-extra_offset, .00407+extra_offset),
        (-1.2e-9, 1.2e-9), (-1.2e-9, 1.2e-9)):
        a = 1/rr+1/rd+1/rh
        k, rth = rb/(rt+rb), rt*rb/(rt+rb)
        def threshold(vy):
            ref = (vr/rr+vy/rh+ip)/a
            return (ref+vos+im*rth)/k
        rises.extend(threshold(vy) for vy in (vr-.1, vr))
        falls.extend(threshold(vy) for vy in (0, .1))
        hyst.append(threshold(vr-.1)-threshold(.1))
    return {"rising_V": [min(rises), max(rises)],
            "falling_V": [min(falls), max(falls)],
            "minimum_same_corner_hysteresis_V": min(hyst),
            "reset_margin_V": min(falls)-normal[1],
            "normal_peak_to_rise_V": min(rises)-normal[1],
            "static_upper_trip_margin_to5p25_V": 5.25-max(rises),
            "additional_input_offset_abs_V": extra_offset}


def enable():
    hi, lo, source, sink = [], [], [], []
    for vr, rs, pd, rr, rd, rh, ip, iu in itertools.product(
        c(2.5, .0008), c(100, .02), c(EN_PD_OHM, EN_PD_RELATIVE),
        c(499, .0035), c(100000, .0035), c(1000000, .0035),
        (-1.2e-9, 1.2e-9), (-.1e-6, .1e-6)):
        # U9 positive current injects into EN; feedback taken BEFORE series R.
        a = 1/rr+1/rd+1/rh
        for vy in (vr-.1, vr, 0, .1):
            ven = (vy/rs+iu)/(1/rs+1/pd)
            vref = (vr/rr+vy/rh+ip)/a
            iy = (vy-ven)/rs+(vy-vref)/rh
            if vy >= vr-.1:
                hi.append(ven)
                source.append(iy)
            else:
                lo.append(ven)
                sink.append(-iy)
    return {"high_EN_V": [min(hi), max(hi)], "low_EN_V": [min(lo), max(lo)],
            "enable_margin_V": min(hi)-1.23,
            "shutdown_margin_V": .54-max(lo),
            "maximum_gate_source_A": max(source),
            "maximum_gate_sink_A": max(sink)}


def levels():
    highs, lows, upper, load = [], [], [], []
    # 1% initial +1% TCR allocation over100K, not a maker selection.
    for rt, rb, ii in itertools.product(c(34800, .02), c(10000, .02), (-5e-6, 5e-6)):
        ratio, rth = rb/(rt+rb), rt*rb/(rt+rb)
        highs.append((10-.25)*ratio-ii*rth)
        lows.append(.25*ratio-ii*rth)
        upper.append(23*ratio-ii*rth)
        load.append(23/(rt+rb)+5e-6)
    return {"HIGH_at_PACK10_V": [min(highs), max(highs)],
            "LOW_max_V": max(lows), "input_max_at_PACK23_V": max(upper),
            "max_comparator_source_A": max(load),
            "adjacent3V_VTplus1p87_screen_margin_V": min(highs)-1.87,
            "adjacent2p3V_VTminus0p58_screen_margin_V": .58-max(lows),
            "threshold_at_exact2p5V_is_not_interpolated_guarantee": True}


def service():
    thresholds_, high, hiz = [], [], []
    for top, bot, vr, vos, ib in itertools.product(
        c(10000, .0035), c(10000, .0035), c(2.5, .0008),
        (-.00407, .00407), (-1.2e-9, 1.2e-9)):
        thresholds_.append(vr*bot/(top+bot)+vos+ib*top*bot/(top+bot))
    for rs, pd, ib in itertools.product(c(4700, .02), c(10000, .02), (-1.2e-9, 1.2e-9)):
        high.append(2.735*pd/(rs+pd)-ib*rs*pd/(rs+pd))
        hiz.append((10e-6+ib)*pd)
    return {"OFF_SENSE_trip_V": [min(thresholds_), max(thresholds_)],
            "minimum_OFF_SENSE_with_STM_VOH2p735_V": min(high),
            "HiZ10uA_gpio_injection_max_V": max(hiz),
            "release_margin_under10uA_allocation_V": min(thresholds_)-max(hiz),
            "OFF_margin_V": min(high)-max(thresholds_),
            "unpowered_A_GPIO_clamp_current_upper_A": 3.465/(4700*.98),
            "GPIO10uA_not_yet_actual_pin_grade_bound": True}


screen, en, lev, svc = thresholds(), enable(), levels(), service()
zero_total_injection = LOGIC_ZERO_RAIL_OUTPUT_IOFF_ABS_A + U9_EN_LEAK_ABS_A
# Conservative EN upper bound: ignore the parallel 1M feedback return.
# VCC is externally held at exactly0V; this does not cover an open reference.
zero_EN_upper = zero_total_injection * EN_PD_OHM * (1+EN_PD_RELATIVE)
old_zero_EN_upper = zero_total_injection * 100000 * (1+EN_PD_RELATIVE)
ref_known_load_upper = (2.502/(20000*.9965) + 2.502/(100000*.9965)
                        + en["maximum_gate_source_A"])
assert old_zero_EN_upper > .54
assert zero_EN_upper < .54
assert en["maximum_gate_source_A"] < 100e-6
assert en["maximum_gate_sink_A"] < 100e-6
assert en["enable_margin_V"] > 1 and en["shutdown_margin_V"] > .4
assert screen["reset_margin_V"] > .007321011044733261
assert screen["static_upper_trip_margin_to5p25_V"] > 0
assert lev["max_comparator_source_A"] < .004
assert lev["input_max_at_PACK23_V"] < 5.5
assert svc["release_margin_under10uA_allocation_V"] > 1
print(json.dumps({
    "status": "isolated source proposal; static specified-envelope screen, NOT full-error closure",
    "parts": ["REF5025EIDR", "TLV1812DR", "SN74LVC1G97DBVR"],
    "normal_raw_with15mV_AC_allocation_V": normal,
    "previous_dated_conditional_reset_margin_V": .007321011044733261,
    "previous_dated_conditional_enable_margin_V": .021463375812667218,
    "revised_threshold_screen": screen,
    "revised_EN_guaranteed_drive_screen": en,
    "R16_EN_pulldown_ohm": EN_PD_OHM,
    "zero_logic_VCC_EN_screen": {
        "logic_output_IOFF_abs_A": LOGIC_ZERO_RAIL_OUTPUT_IOFF_ABS_A,
        "U9_EN_leak_abs_A": U9_EN_LEAK_ABS_A,
        "total_worst_positive_injection_A": zero_total_injection,
        "R16_upper_ohm": EN_PD_OHM*(1+EN_PD_RELATIVE),
        "EN_upper_V_ignoring_parallel_feedback_return": zero_EN_upper,
        "complete_shutdown_margin_V": .54-zero_EN_upper,
        "old100k_EN_upper_V": old_zero_EN_upper,
        "requires_VCC_held_exactly_zero_not_open_or_partial_brownout": True,
    },
    "level_translation_screen": lev,
    "service_input_screen": svc,
    "unallocated_input_error1mV_sensitivity_NOT_catalog_max": thresholds(.001),
    "reference_load_allocation_A_NOT_logic_current_guarantee": .0012,
    "reference_known_external_load_upper_A_excluding_logic_ICC": ref_known_load_upper,
    "remaining_logic_ICC_allowance_A_NOT_guarantee": .0012-ref_known_load_upper,
    "reference_accuracy_budget_normal14p7V_ppm": 250+165*2.5+(14.7-2.75)*5+1.2*35,
    "reference_accuracy_budget23V_ppm": 250+165*2.5+(23-2.75)*5+1.2*35,
    "holds": [
        "VOS full-temperature table is at VCM=VS/2; supply/CM translation not fully bounded by typical PSRR/no CMRR maximum",
        "Schmitt thresholds tabulated at2.3/3V: exact2.5V threshold screen needs supplier/physical confirmation",
        "logic ICC at intermediate2.5V-domain input levels is not closed by rail-input10uA max;1.2mA load is allocation",
        "reference ramp1.23..1.65V overlaps possible U9 enable while logic undefined; no ramp/POR-safe claim",
        "A unpowered with B input high may backfeed TLV1812 through upper diode; current limiting is not isolation",
        "raw-fault sense above comparator PACK supply violates input commonmode/clamp requirements; higher sense impedance limits damage, not functional phase inversion",
        "aging/solder/thermal hysteresis, ground offsets, dynamic delay/overshoot and reference load transient unqualified",
        "no5.25V clamp/no6A continuous/no native integration/no fabrication readiness"
    ]
}, indent=2))
