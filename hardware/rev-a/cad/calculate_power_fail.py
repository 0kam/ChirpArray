"""Power-fail design trade-off; analytical estimates, not circuit qualification.

The supervisor, gate and recovery latch are in A-routing-11; transient behavior is unqualified.
Run with Python 3; writes only reports/power-fail-estimates.json.
"""
import itertools
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def thresholds(top, top_tcr=25e-6):
    # Vbattery = Vsense*(1 + Rtop/Rbottom) + Isense*Rtop.
    # 5% overdrive applies to the threshold, NOT to the leakage offset.
    # 0.1% initial tolerance + 25 ppm/C * 60 C from 25 C to 85 C.
    # R104=1M/25ppm, R108=909k/50ppm; R105=100k/25ppm.
    # Series upper resistance uses a resistance-weighted TCR bound.
    r_error = .001 + 25e-6*60
    top_error = .001 + top_tcr*60
    corners = list(itertools.product(
        (.405*.98, .405*1.02), (top*(1-top_error), top*(1+top_error)),
        (100_000*(1-r_error), 100_000*(1+r_error)), (-25e-9, 25e-9)))
    def sweep(factor):
        values = [v*factor*(1+r/b)+i*r for v, r, b, i in corners]
        return {"min_V": min(values), "max_V": max(values)}
    return {"Rtop_ohm": top, "Rbottom_ohm": 100_000,
            "upper_resistor_total_error_fraction": top_error,
            "lower_resistor_total_error_fraction": r_error,
            "nominal_V": .405*(1+top/100_000),
            "falling": sweep(1), "falling_5pct_overdrive": sweep(.95),
            "release_with_max_2p5pct_hysteresis": sweep(1.025)}


def hold_up(start, capacitance, load, esr=.1):
    # Constant-power envelope, including an independent AON load allowance.
    # End capacitor voltage includes worst allocated I*ESR at the 6 V bus guard.
    power = 5.4*load/.8 + .1
    end = 6 + power/6*esr
    energy_per_farad = max(0, (start**2-end**2)/2)
    return {"load_5V_A": load, "input_power_W": power,
            "effective_C_uF": capacitance*1e6, "allocated_ESR_ohm": esr,
            "end_capacitor_V": end, "hold_us": capacitance*energy_per_farad/power*1e6,
            "required_effective_C_uF_for_75us":
                75e-6*power/energy_per_farad*1e6 if energy_per_farad else None}


def standby(top, battery_v, eta, supervisor_ua, leakage_ua):
    pullup, pulldown = 100_000, 330_000
    divider_ua = battery_v/(top+100_000)*1e6
    aon_ua = 3.3/(pullup+pulldown)*1e6 + supervisor_ua + leakage_ua
    added_ua = divider_ua + 3.3*aon_ua/(battery_v*eta)
    return {"battery_V": battery_v, "assumed_incremental_efficiency": eta,
            "divider_uA": divider_ua, "added_AON_load_uA": aon_ua,
            "added_battery_uA": added_ua, "added_battery_mW": added_ua*battery_v/1000}


def main():
    choices = [thresholds(r) for r in (2_130_000, 2_000_000, 1_910_000)]
    selected = thresholds(1_909_000, (1_000_000*25e-6 + 909_000*50e-6)/1_909_000)
    start = selected["falling_5pct_overdrive"]["min_V"]
    cases = [hold_up(start, c*1e-6, load)
             for load in (.25, .5, 1) for c in (20, 30.2, 47, 68)]
    # Reuse the accepted BLE/always-on baseline without rewriting its artifacts.
    baseline_path = ROOT/'docs/simulations/standby-20260909/simulate_selected_ble.py'
    sys.path.insert(0, str(baseline_path.parent))
    import simulate_selected_ble as baseline
    added = standby(1_909_000, 12, .85, .6, .6)
    # Ioff uses a maximum allocation; the result is a MIXED estimate, not typical.
    base = baseline.budget(1)
    high_added = standby(1_909_000, 12, .65, 1.5, .6+.3)
    high_base = baseline.budget(1, case='stress')
    out = {
        "status": "GUARD_AND_LATCH_IN_CAD_HOLDUP_AND_TIMING_NOT_QUALIFIED",
        "sources": {
            "TPS3808E": "https://www.ti.com/lit/ds/symlink/tps3808e-q1.pdf",
            "SN74AUP1G97": "https://www.ti.com/lit/ds/symlink/sn74aup1g97.pdf",
            "SN74AUP1G17": "https://www.ti.com/lit/ds/symlink/sn74aup1g17.pdf",
            "SN74AUP1G74": "https://www.ti.com/lit/ds/symlink/sn74aup1g74.pdf",
            "CXD5247": "https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf"},
        "thresholds": choices,
        "chosen_divider": selected,
        "current_input_bank": {
            "10uF_refs": ["C101", "C102", "C120"], "100nF_refs": ["C103", "C121"],
            "nominal_total_uF": 30.2,
            "note": "Shared VIN_PROTECTED bank; 30.2 uF is not an effective-capacitance guarantee."},
        "hold_model": {
            "bus_guard_V": 6, "output_voltage_envelope_V": 5.4,
            "assumed_buck_efficiency": .8, "AON_power_allowance_W": .1,
            "allocated_total_detection_us": 75,
            "supervisor_max_us_at_5pct_overdrive": 50,
            "unqualified_sense_lag_allowance_us": 10,
            "buffer_latch_gate_and_mux_allocation_us": .2,
            "remaining_allocation_us": 14.8,
            "cases": cases,
            "limitations": "Constant-power/ESR envelope. No transient regulation, DC-bias capacitor model, ramp-delay guarantee, or silicon model."},
        "PG_logic": {
            "function": "U11_EN = MIC_PATH_EN_N if MIC_POWER_ARMED else HIGH",
            "gate_pins_DCK_DBV": {"1": "1V8_IO (B)", "2": "GND", "3": "MIC_PATH_EN_N (A)",
                                  "4": "U11_EN (Y)", "5": "1V8_IO", "6": "MIC_POWER_ARMED (C)"},
            "latch": "PG LOW clears U20; PG recovery alone does not set Q; a request HIGH-to-LOW after PG release sets Q.",
            "pullup_ohm": 100_000, "pulldown_ohm": 330_000,
            "nominal_high_V": 3.3*330_000/430_000,
            "high_V_with_0p8uA_sink_nominal_resistors": 3.3*330_000/430_000-.8e-6/(1/100_000+1/330_000),
            "disconnected_highest_V_at_0p5uA_1pct_resistor": .5e-6*330_000*1.01,
            "supervisor_VOL_max_V": .4, "U21_VTminus_min_V_at_1p65V": .47,
            "allocated_total_PG_capacitance_pF": 50,
            "disconnected_nominal_decay_us_to_0p47V": 330_000*50e-12*math.log((3.3*330/430)/.47)*1e6,
            "note": "The decay is an RC illustration, not a disconnected-harness guarantee. Keep 1V8_IO regulated until isolation."},
        "standby": {
            "baseline_battery_uA": base['battery_ua'], "added_mixed_estimate": added,
            "combined_mixed_battery_uA": base['battery_ua']+added['added_battery_uA'],
            "stress_baseline_battery_uA": high_base['battery_ua'], "added_stress_estimate": high_added,
            "combined_stress_battery_uA": high_base['battery_ua']+high_added['added_battery_uA'],
            "exclusions": "New capacitor leakage, PCB contamination, battery BMS, connected BLE, and unmodeled temperature effects. Stress is not a guaranteed maximum."},
        "covered_event_candidate": "Battery open-circuit/BMS disconnect while PWR12-to-carrier harness stays connected.",
        "not_covered": ["5V-only harness removal with AON/PG still powered", "Input short discharging the hold bank through Q101",
                        "Unexpected audio-DVDD-only shutdown", "Low-temperature negative analog clamp qualification"],
    }
    # Independent energy sanity check and the actual design decision boundary.
    h = hold_up(8, 100e-6, 1, esr=0)
    assert math.isclose(h['hold_us'], 100e-6*(64-36)/2/6.85*1e6)
    assert cases[-3]['hold_us'] < cases[-2]['hold_us'] < 75 < cases[-1]['hold_us']
    assert selected['release_with_max_2p5pct_hysteresis']['max_V'] < 9
    assert choices[0]['release_with_max_2p5pct_hysteresis']['max_V'] > 9
    assert hold_up(5, 68e-6, 1)['hold_us'] == 0
    assert all((req if armed else 1) == (req or not armed)
               for armed, req in itertools.product((0, 1), repeat=2))
    assert out['PG_logic']['disconnected_highest_V_at_0p5uA_1pct_resistor'] < .47
    assert added['added_battery_uA'] > 0
    path = HERE/'reports/power-fail-estimates.json'
    path.write_text(json.dumps(out, indent=2)+'\n')
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
