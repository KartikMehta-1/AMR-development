"""Source-only interval screen; stdout JSON. No native files or hardware touched."""
import itertools
import json
import sys

sys.stdout.reconfigure(encoding="utf-8")

def corners(nom, tol):
    return (nom * (1 - tol), nom * (1 + tol))

# Independent resistor extrema include initial tolerance and 100 K from 25 C.
# Precision TNPU: 0.1% + 5 ppm/K. Other monitor resistors: 0.1% + 25 ppm/K.
monitor = []
for rt, rb, rr, rd, rh, en_t, en_b, vr, vos, ibp, ibm, ien in itertools.product(
    corners(11000, .0015), corners(10000, .0015),
    corners(4990, .0035), corners(1e6, .0035), corners(2.21e6, .0035),
    corners(27400, .0035), corners(10000, .0035),
    corners(2.5, .0008), (-.00407, .00407),
    (-1.2e-9, 1.2e-9), (-1.2e-9, 1.2e-9), (-.1001e-6, .1001e-6),
):
    gf, gd, gh, gt, gb = 1/rr, 1/rd, 1/rh, 1/en_t, 1/en_b
    a, d = gf + gd + gh, gt + gb + gh
    det = a * d - gh * gh
    alpha = gh * gt / det
    beta = (gf * vr * d + ibp * d + gh * ien) / det
    k, rs = rb / (rt + rb), rt * rb / (rt + rb)
    rising = (beta + vos + ibm * rs) / (k - alpha)
    falling = [((gf*vr + gh*vol + ibp)/a + vos + ibm*rs)/k
               for vol in (0, .25)]
    monitor.append((rising, min(falling), max(falling)))

# External converter feedback is NOT included in the module reference bound.
nom = 1 + (100000 + 249) / 24600
raw = [vfb * (1 + rt/rb) + ifb * rt
       for vfb, rt, rb, ifb in itertools.product(
           (.985, 1.015), corners(100249, .0015), corners(24600, .0015),
           (-50e-9, 50e-9))]
rawlo, rawhi = min(raw), max(raw)
shuntmax = .005 * (1 + .01 + 35e-6 * 100)
u9max_screen = .020  # Datasheet max at 3 A; use at 6 A is conditional.
ac_allocation = .015  # Engineering target, NOT guaranteed ripple/transient.
pathmax = (rawlo - ac_allocation - 4.75) / 6
out = {
    "method": "deterministic independent interval corners; not Monte Carlo",
    "monitor_hysteresis_resistor_ohm": 2210000,
    "excluded_qualification_terms": [
        "Q6 hot off-state drain leakage: exact MPN and worst-case bound unresolved",
        "aging, solder shift, thermal hysteresis, ground offset and extra resistor drift",
        "converter dynamic peaks and U9 6A hot on-resistance require measurement",
    ],
    "nominal_converter_setpoint_V": nom,
    "converter_dc_feedback_screen_V": [rawlo, rawhi],
    "raw_dc_plus_allocated_15mV_V": [rawlo-ac_allocation, rawhi+ac_allocation],
    "primary_ov_rising_V": [min(v[0] for v in monitor), max(v[0] for v in monitor)],
    "primary_ov_falling_V": [min(v[1] for v in monitor), max(v[2] for v in monitor)],
    "monitor_corners": len(monitor),
    "backup_ov_R45_36k5_R46_10k_V": [1.18*(1+36500*.999/(10000*1.001)),
                                     1.23*(1+36500*1.001/(10000*.999))],
    "6A_total_loop_R_budget_ohm": pathmax,
    "6A_U9_plus_RSH4_loop_R_screen_ohm": u9max_screen + shuntmax,
    "6A_remaining_ALL_headers_mates_wires_copper_return_loop_R_ohm": pathmax-u9max_screen-shuntmax,
    "6A_hub_V_at_35mohm_loop_screen": rawlo-ac_allocation-6*.035,
    "existing_MiniFit_pair_20mohm_before_extra_harness_6A_V_screen":
        rawlo-ac_allocation-6*(u9max_screen+shuntmax+.020),
    "4p6A_same_MiniFit_pair_before_extra_harness_V_screen":
        rawlo-ac_allocation-4.6*(u9max_screen+shuntmax+.020),
    "U9_ILIM_A_806ohm_1pct_device_10pct": [4834/(806*1.01)*.9, 4834/806, 4834/(806*.99)*1.1],
    "U9_loss_W_6A_20mohm_screen": 36*.020,
    "RSH4_loss_W_6A_max": 36*shuntmax,
    "F8_input_A_10V_at_efficiency_illustrative_90pct": {
        "6A_output": 6*nom/10/.9, "8A_output": 8*nom/10/.9},
    "6A_input_ceramic_rms_A_near_50pct_duty": 3,
    "100uF_input_bulk_charge_C_at14p7V": 100e-6*14.7,
    "100uF_input_bulk_energy_J_at14p7V": .5*100e-6*14.7**2,
}
print(json.dumps(out, indent=2))
