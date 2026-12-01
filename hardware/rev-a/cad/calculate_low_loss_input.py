"""Compare input topologies; not a circuit release or a transient qualification.

Rin, microphone impedances and switch resistance are model inputs. In particular,
the ADC's published 50 kohm AC impedance is not a specified DC bias resistance.
The noise ceiling deliberately excludes electronics other than the ADC: it must
not be presented as achieved system SNR or as a prediction at nonzero PGA gain.
"""
import csv
import hashlib
import json
import math
from pathlib import Path

from calculate_power_guard import analog, parallel

HERE = Path(__file__).resolve().parent
BASE = HERE / 'input-review-candidate/recording-bom.csv'
REMOVED = {'UA1', 'UA2', 'C1', 'C2', 'C6', 'C7', 'C8', 'R2', 'R4', 'R5', 'R6', 'R7'}


def db(value):
    return 20 * math.log10(abs(value))


def transfer(frequency, source, series, load, capacitance):
    return load / (source + series + load + 1 / (2j * math.pi * frequency * capacitance))


def gain(frequency, microphone, topology, cap=2.2e-6):
    # R3=100 ohm is retained in both active and passive comparison adapters.
    # 20 ohm is an assumed total switch resistance, not an all-corner limit.
    source = microphone['source_ohm_assumed']
    if topology == 'passive_low_loss':
        return transfer(frequency, source, 1120, 50000, cap)
    amp_input = transfer(frequency, source, 0, 100000, 1e-6)
    if topology == 'A16':
        return amp_input * transfer(frequency, 100, 33002, parallel(50000, 1e6), 1e-6)
    if topology == 'A17':
        # CB is treated as an AC short, matching the earlier high-band model.
        return amp_input * transfer(frequency, 100, 15020,
                                    parallel(50000, 1e6, 4700, 47000), 1e-6)
    if topology == 'active_low_loss':
        return amp_input * transfer(frequency, 100, 1020, 50000, cap)
    if topology == 'A18_linear':
        # Actual A18 nominal CA+CB and CF. DA1-4 are DNP. Switch and PCB leakage/parasitics remain
        # outside this linear model; this is not qualification.
        load = 1 / (1 / (50000 + 20) + 2j * math.pi * frequency * 1e-9)
        return amp_input * transfer(frequency, 100, 1000, load, 2e-6) * 50000 / 50020
    raise ValueError(topology)


def snr_ceiling(sensitivity_dbv_pa, microphone_snr, signal_gain, adc_noise):
    sensitivity = 10 ** (sensitivity_dbv_pa / 20)
    mic_noise = sensitivity / 10 ** (microphone_snr / 20)
    noise = math.hypot(mic_noise, adc_noise / signal_gain)
    return db(sensitivity / noise)


def main():
    microphones = {
        'PUI': {'sensitivity_dBV_Pa': -24, 'snr_dBA': 80, 'source_ohm_assumed': 2200},
        'CMC': {'sensitivity_dBV_Pa': -42, 'snr_dBA': 70, 'source_ohm_assumed': 2200},
        # 3.9k is the baseline bias resistor, used as a conservative comparison
        # source impedance, not a newly verified EM272J impedance specification.
        'EM272': {'sensitivity_dBV_Pa': -28, 'snr_dBA': 80, 'source_ohm_assumed': 3900},
    }
    fs_rms = (1.8 / 2) / (2 * math.sqrt(2))
    adc_noise = fs_rms / 10 ** (90 / 20)
    rows = []
    for name, mic in microphones.items():
        for topology in ('A16', 'A17', 'active_low_loss', 'passive_low_loss', 'A18_linear'):
            h = abs(gain(1000, mic, topology))
            rows.append({'mic': name, 'topology': topology,
                'gain_dB': {str(f): db(gain(f, mic, topology)) for f in (20, 100, 1000, 8000, 20000)},
                'adc_plus_mic_only_snr_ceiling_dBA_at_PGA0': snr_ceiling(
                    mic['sensitivity_dBV_Pa'], mic['snr_dBA'], h, adc_noise),
                'adc_nominal_fullscale_SPL_at_PGA0': 94 + db(fs_rms / (h * 10 ** (mic['sensitivity_dBV_Pa']/20))),
                'qualification': 'Linear comparison only; clipping, DC headroom, frequency-dependent mic noise and all other electronics noise excluded.'})
    components = list(csv.DictReader(BASE.open(encoding='utf-8-sig')))
    removed = {}
    for board in ('A-PUI', 'A-CMC', 'A-EM272'):
        parts = {r['reference']: r for r in components if r['board'] == board}
        assert parts['R7']['value'] == '0', 'Re-evaluate comparison after baseline gain changes'
        assert REMOVED <= parts.keys()
        removed[board] = {ref: parts[ref]['mpn'] for ref in sorted(REMOVED)}
    out = {
        'status': 'TOPOLOGY_STUDY_A18_CAD_EXISTS_NOT_ADOPTED',
        'baseline_bom_sha256': hashlib.sha256(BASE.read_bytes()).hexdigest(),
        'assumptions': {'microphones': microphones, 'ADC_Rin_ohm_typical': 50000,
            'ADC_fullscale_Vpp_typical': .9, 'ADC_fullscale_sine_Vrms': fs_rms,
            'ADC_noise_Vrms_A_derived_at_PGA0_20Hz_20kHz': adc_noise,
            'low_loss_CA_nominal_uF': 2.2, 'low_loss_series_RA_ohm': 1000,
            'switch_series_ohm_assumed': 20,
            'low_loss_shunts': 'All bias/bleed/clamp loads omitted for comparison, NOT permission to remove them from CAD.',
            'source_definition': 'Microphone terminal voltage under its specified bias/load, before extra electronics load; bias RL is not counted a second time.'},
        'comparison': rows,
        'A18_linear_model': {
            'CA_plus_CB_F':2e-6, 'CF_F':1e-9, 'RA_ohm':1000,
            'adapter_R3_ohm':100, 'U11_Ron_ohm_assumed':20,
            'DA':'DA1-4 DNP in CAD/BOM; no external diode load or overload protection. Switch/PCB leakage still requires evaluation.',
        },
        'A18_source_bleed': {
            'status':'NOT_ADOPTED_EXISTING_R7_R6_R5_PATH_FOUND',
            'position':'AOUT before RA and coupling capacitor; NOT ANA_IN or ADC',
            'ohm':10000, 'nominal_extra_loss_dB_ignoring_other_load':-db(10000/10100),
            'four_channel_current_mA_at_1_65V':4*1.65/10000*1000,
            'five_V_input_extra_mW_ignoring_LDO_and_DCDC_loss':5*4*1.65/10000*1000,
            'sleep_current_added_A':0,
            'discharge_tau_s_allocation':(11000*1.02+4.9)*2e-6*1.1*1.15,
            'residual_V_after_250ms_from_3_6V':3.6*math.exp(-.250/((11000*1.02+4.9)*2e-6*1.1*1.15)),
            'scope':'Discharges CA+CB while U24 is ON and source amplifier is unpowered/high impedance with no sustained back-feed. Total adapter power-down, source energy and LDO behavior are separate; 250ms is not yet an approved main-off delay.'
        },
        'A18_control_stable_DC': {
            'sources': ['https://www.ti.com/lit/ds/symlink/sn74aup1g97.pdf',
                        'https://www.ti.com/lit/ds/symlink/tmux1111.pdf',
                        'https://www.ti.com/lit/ds/symlink/tmux1574.pdf'],
            'temperature_C':[-25,85], 'IO_rail_V':[1.62,1.98],
            'U24_supply_V':[4.5,5.5], 'R20_ohm':120000,
            'resistance_tolerance_plus_temperature_allocation_fraction':.02,
            'sink_current_uA_max':1.98/(120000*.98)*1e6 + 2 + 4*.06,
            'old_100k_sink_current_uA_max':1.98/(100000*.98)*1e6 + 2 + 4*.06,
            'source_load_uA_max':2 + 4*.06,
            'VOH_min_V':1.62-.1, 'VOL_max_V':.1,
            'U24_HIGH_margin_V':1.62-.1-1.49,
            'U24_LOW_margin_V':.87-.1,
            'U11_HIGH_margin_V':1.62-.1-1.2,
            'U11_LOW_margin_V':.45-.1,
            'scope':'Both rails stable and U19 actively driving. TI 20 uA load specification. Excludes startup, brownout, ground shift, dynamic loading and floating output; R20 alone is not a guaranteed HIGH against worst-case input leakage.'
        },
        'low_loss_cap_sensitivity': [{'C_uF': c, 'carrier_only_dB_20Hz': db(transfer(20,100,1020,50000,c*1e-6))}
                                   for c in (1.1, 2.2, 2.42)],
        'series_RA_noise_uVrms_unweighted': {str(r): {str(upper): math.sqrt(4*1.380649e-23*298.15*r*(upper-20))*1e6
                                          for upper in (8000,20000)} for r in (1000,15000,33000)},
        'DC_sensitivity_not_ADC_model': {'A17_nominal_offset_V': analog()['dc_offset_V'],
            'ground_bleed_offsets_V': {str(rb): .9*parallel(50000,rb)/50000-.9 for rb in (1e6,10e6)},
            'no_external_DC_load': 'Ideal zero added offset only; switch/diode leakage and PCB leakage remain unevaluated.'},
        'overload_counterexample': {'source_supply_V':1.827, 'carrier_gain':50000/(50000+1120),
            'assumed_ADC_VCM_range_V':[.81,.99], 'DVDD_min_V':1.62,
            'symmetric_halfrail_min_V':.81-1.827/2*50000/(50000+1120),
            'symmetric_halfrail_max_V':.99+1.827/2*50000/(50000+1120),
            'full_rail_step_min_V':.81-1.827*50000/(50000+1120),
            'full_rail_step_max_V':.99+1.827*50000/(50000+1120),
            'interpretation':'A 1.8V amplifier alone does not qualify an AC-coupled input. A long asymmetric clipped waveform can make a full-rail step; startup initial charge also matters.'},
        'passive_adapter_removal_candidates': removed,
        'passive_adapter_power_saving': {'OPA376_typical_4ch_mA':4*.760,
            'midrail_dividers_4ch_mA':4*3.3/20000*1000,
            '5V_input_4ch_mW_excluding_LDO_Iq':5*(4*.760+4*3.3/20000*1000),
            'sleep_saving_claimed':False, 'assembly_components_removed_per_adapter':len(REMOVED),
            'additional_PCB_feature_removed':'JP1; not a PCBA placement'},
        'single_shunt_candidate': {
            'status':'NORMAL_SEQUENCE_CANDIDATE_NOT_ADOPTED',
            'part':'TMUX1112PWR', 'supply_V_range_required':[4.5,5.5],
            'source_terminal':'GND', 'drain_terminal':'ANA_IN before U11',
            'source_step_allocation_V':3.6, 'series_min_ohm':1100*.98,
            'Ron_at_datasheet_10mA_test_max_ohm_125C':4.9,
            'calculated_current_mA':3.6/(1100*.98+4.9)*1000,
            'calculated_clamped_excursion_V':3.6*4.9/(1100*.98+4.9),
            'logic_VIH_at_5V_min_V':1.49, 'logic_VIL_at_5V_max_V':.87,
            'typical_charge_injection_pC':-1.5,
            'typical_charge_step_mV_if_1nF_node_cap':-1.5,
            'cap_upper_allocation_F':2e-6*1.1*1.15,
            'clamp_discharge_tau_upper_s':(1100*1.02+4.9)*2e-6*1.1*1.15,
            'qualification':'Ron is specified with S at 0V and 10mA drawn from D (Figure 7-1), permitting an IR drop below ground in that test. Applying this to a smaller transient current is an engineering estimate, not a measured full transient guarantee. Charge injection is typical only. U19 logic margin, rail sequencing, overload and RF parasitics remain to be closed.'},
        'required_before_adoption': [
            'Choose and prove the ordinary startup/shutdown connection states, including capacitor precharge and negative switch-terminal voltage.',
            'Set microphone-specific useful gain/headroom. Nonzero PGA SNR cannot be inferred from the 0dB specification.',
            'Check large-signal input limits; microphone AOP is not the recorder maximum SPL.',
            'Qualify impedance/20cm cable, leakage, filter matching and PCB parasitics; then create and verify one CAD candidate.',
            'Price the final topology and JLC assembly, not only the deleted amplifier.'],
    }
    # Independent limiting cases and topology ordering expose sign/unit mistakes.
    assert math.isclose(snr_ceiling(-24,80,1,0),80)
    assert math.isclose(abs(transfer(1e12,0,0,50000,1e-6)),1)
    assert abs(transfer(.001,0,1000,50000,1e-6)) < .001
    assert all(abs(gain(1000,m,'A17')) < abs(gain(1000,m,'A16')) < abs(gain(1000,m,'passive_low_loss')) < abs(gain(1000,m,'active_low_loss')) for m in microphones.values())
    assert out['overload_counterexample']['full_rail_step_min_V'] < -.3
    assert out['overload_counterexample']['full_rail_step_max_V'] > 1.62+.3
    assert out['A18_control_stable_DC']['sink_current_uA_max'] < 20
    assert out['A18_control_stable_DC']['U24_HIGH_margin_V'] > 0
    assert abs(gain(1000,microphones['PUI'],'A18_linear')) > abs(gain(1000,microphones['PUI'],'A16'))
    path = HERE / 'reports/low-loss-input-study.json'
    path.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps({'report':str(path),'comparison':rows,'power':out['passive_adapter_power_saving']},indent=2))


if __name__ == '__main__':
    main()
