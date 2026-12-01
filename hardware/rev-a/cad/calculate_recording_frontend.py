"""Closed-form first-order estimates, NOT a SPICE or hardware validation.

CXD5247 Rin is a typical value, not a guaranteed DC bias resistance.
The resistor-noise result is unweighted and must not be compared directly
with microphone A-weighted SNR as if it were a complete system SNR.
"""
import json
import math
from pathlib import Path


def resistor_case(resistance):
    load = 1 / (1 / 50_000 + 1 / 1_000_000)
    gain = load / (load + resistance + 100)
    fc = 1 / (2 * math.pi * 1e-6 * (load + resistance + 100))
    bw = 19_980 - fc * (math.atan(20_000/fc)-math.atan(20/fc))
    capsule_noise = math.sqrt(4*1.380649e-23*298.15*resistance*bw)*1e6
    return {'RA_ohm':resistance,'gain_dB':20*math.log10(gain),'highpass_Hz':fc,
            'RA_noise_capsule_uVrms_gain1':capsule_noise,
            'RA_noise_capsule_uVrms_gain4p01':capsule_noise/4.01,
            'series_current_uA_3p3V_at_assumed_0p24V':(3.3-.24)/(resistance*.99+100*.99)*1e6}


def isolated_clamp_duration(step, capacitance):
    # U11 is open, leaving only RB=1 Mohm. The diode is an ideal fixed 0.24 V
    # clamp. This diagnoses time scale; it does NOT predict BAT54S voltage.
    rs, rb, vf = 33_100, 1_000_000, .24
    if step*rb/(rs+rb) <= vf:return 0.0
    return rs*capacitance*math.log((step-vf)*rb/(vf*rs))


def bias_transition(source_before, bias_before, rin_before,
                    source_after, bias_after, rin_after, resistance=33_000):
    """Instantaneous step with continuous capacitor voltage; hypothetical DC ADC model.

    The published 50 kohm input impedance is NOT a specified DC Thevenin
    resistance. None for Rin means the ADC is disconnected, not an IC model.
    No diode recovery, switch charge injection, or supply dynamics are included.
    """
    def load(bias, rin):
        if rin is None:return 1_000_000, 0
        r = 1/(1/rin+1/1_000_000)
        return r, bias*r/rin
    _, before = load(bias_before, rin_before)
    r, after = load(bias_after, rin_after)
    rs = resistance+100
    capacitor_voltage = source_before-before
    driving_voltage = source_after-capacitor_voltage
    voltage = (rs*after+r*driving_voltage)/(rs+r)
    vf = .24
    clamp_current = max(0, (-vf-driving_voltage)/rs+(-vf-after)/r)
    return {'RA_ohm':resistance,'source_before_V':source_before,
            'source_after_V':source_after,'bias_before_V':bias_before,
            'bias_after_V':bias_after,'Rin_before_ohm':rin_before,'Rin_after_ohm':rin_after,
            'initial_node_V':before,'initial_capacitor_voltage_V':capacitor_voltage,
            'unclamped_node_immediately_after_V':voltage,
            'node_with_ideal_lower_clamp_V':max(-vf,voltage),
            'ideal_lower_clamp_current_uA':clamp_current*1e6,
            'VF_assumed_V':vf}


def main():
    load = 1 / (1 / 50_000 + 1 / 1_000_000)
    series = 33_000 + 100
    total = series + load
    gain = load / total
    fc = 1 / (2 * math.pi * 1e-6 * total)
    f1,f2 = 20,20_000
    effective_bw = (f2-f1)-fc*(math.atan(f2/fc)-math.atan(f1/fc))
    noise_at_input = math.sqrt(4 * 1.380649e-23 * 298.15 * 33_000 * effective_bw) * gain
    out = {
        'model': 'first-order linear estimates; physical validation pending',
        'assumptions': {'adc_rin_ohm_typical':50_000,'bleed_ohm':1_000_000,'series_ohm':33_000,
            'adapter_output_ohm':100,'coupling_F_nominal':1e-6,'temperature_K':298.15,'noise_band_Hz':[20,20_000]},
        'load_ohm':load,'passband_gain':gain,'passband_dB':20*math.log10(gain),'highpass_Hz':fc,
        'RA_only_noise_adc_uVrms':noise_at_input*1e6,
        'RA_only_noise_capsule_uVrms_gain1':noise_at_input/gain*1e6,
        'RA_only_noise_capsule_uVrms_gain4p01':noise_at_input/gain/4.01*1e6,
        'effective_capacitance_sweep':[
            {'cap_uF':c,'highpass_Hz':fc/c,'phase_deg_at_20Hz':math.degrees(math.atan(fc/c/20)),
             'phase_deg_at_100Hz':math.degrees(math.atan(fc/c/100))} for c in [0.5,1.0,1.1]],
        # IF is a room-temperature candidate calculation, not a clamp guarantee.
        'clamp_assumption': {'step_V':3.3,'VF_assumed_V':.24,'resistor_min_ohm':33_000*.99,
            'IF_uA_at_assumed_VF':(3.3-.24)/(33_000*.99)*1e6,
            'VF_datasheet_test':'25 C; <=300 us pulse; duty<=0.02; IF=0.1 mA',
            'full_temperature_protection':'NOT QUALIFIED'},
        'upper_clamp_injection':{'four_channels_uA_bound_assumed':400,
            'rail_V_if_sunk_only_by_1kohm':.4,'note':'transient rail rise; not a steady OFF voltage prediction'},
        'series_resistance_comparison':[resistor_case(r) for r in (1000,4700,10000,33000)],
        'isolated_negative_step_model':{
            'assumptions':'U11 open; RB=1 Mohm to GND; initial capacitor voltage=step; ideal VF=0.24 V; RA+Rout=33100 ohm; nominal parts',
            'equation':'t_clamp=Rs*C*ln((step-VF)*RB/(VF*Rs)), if unclamped initial output exceeds VF',
            'results':[{'step_V':step,'C_uF':c,'ideal_clamp_duration_ms':1000*isolated_clamp_duration(step,c*1e-6)}
                       for step in (1.65,3.3) for c in (.5,1,1.1)],
            'qualification':'NOT QUALIFIED; not a diode model, a powered ADC model, or a prediction of its input voltage'},
        'bias_transition_sensitivity':{
            'qualification':'Hypothetical DC Thevenin ADC model only. Published AC Rin and bias do not specify shutdown behavior. No protection qualification.',
            'capacitance_note':'Ideal step amplitude is independent of C; C sets subsequent recovery time. Finite input edge speed is not modeled.',
            'cases':{
                'adapter_off_bias_retained':bias_transition(1.65,.9,50_000,0,.9,50_000),
                'adapter_and_bias_off_Rin_retained':bias_transition(1.65,.9,50_000,0,0,50_000),
                'adapter_and_ADC_off_Rin_open':bias_transition(1.65,.9,50_000,0,0,None),
                'U11_previously_isolated':bias_transition(1.65,0,None,0,0,None),
                'U11_isolated_full_3p3V_charge':bias_transition(3.3,0,None,0,0,None)},
            'resistance_sweep_bias_retained':[
                bias_transition(1.65,.9,50_000,0,.9,50_000,r) for r in (1000,4700,10000,33000)]},
        'SD_buck_nominal':{'VIN_V':5.25,'VOUT_V':3.3,'L_uH':2.2,'f_MHz_typical':1.8,'load_A':.5,
            'ripple_A_pp':3.3*(1-3.3/5.25)/(2.2e-6*1.8e6),
            'peak_A':.5+3.3*(1-3.3/5.25)/(2.2e-6*1.8e6)/2,
            'note':'nominal PWM estimate; no guaranteed f minimum; not startup/fault qualification'},
        'recording_data_rate':{'fs_Hz':48000,'channels':8,'PCM16_bytes_per_s':48000*8*2,
            'PCM24_packed_bytes_per_s':48000*8*3,'PCM32_bytes_per_s':48000*8*4},
    }
    # Basic physical checks: zero/sub-threshold steps never turn on the clamp;
    # smaller series R reduces resistor noise but increases transient current.
    assert isolated_clamp_duration(0,1e-6)==isolated_clamp_duration(.1,1e-6)==0
    assert 0 < isolated_clamp_duration(1.65,1e-6) < isolated_clamp_duration(3.3,1e-6)
    cases=out['series_resistance_comparison']
    assert all(a['RA_noise_capsule_uVrms_gain1']<b['RA_noise_capsule_uVrms_gain1'] and
               a['series_current_uA_3p3V_at_assumed_0p24V']>b['series_current_uA_3p3V_at_assumed_0p24V']
               for a,b in zip(cases,cases[1:]))
    assert math.isclose(cases[-1]['gain_dB'],out['passband_dB'])
    # An unchanged source/bias cannot create a capacitor transient. With the
    # ADC absent, a falling step reduces to the original passive divider.
    same=bias_transition(1.65,.9,50_000,1.65,.9,50_000)
    assert math.isclose(same['unclamped_node_immediately_after_V'],same['initial_node_V'])
    disconnected=bias_transition(1.65,0,None,0,0,None)
    assert math.isclose(disconnected['unclamped_node_immediately_after_V'],-1.65*1e6/(1e6+33_100))
    assert disconnected['ideal_lower_clamp_current_uA'] > 0
    path=Path(__file__).parent/'reports'/'recording-estimates.json'
    path.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2))


if __name__=='__main__':main()
