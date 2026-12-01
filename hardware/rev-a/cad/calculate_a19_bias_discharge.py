"""Bound the passive microphone-bias decay when the capsule is absent.

This is a component-allocation check, not a guarantee for every active rail
interaction or a measurement of the complete shutdown sequence.
"""
import hashlib
import json
import math

from build_ldo_enable_candidate import OUT, DAUGHTERS
from build_input_review_candidate import read


def main():
    pins = {(row['board'], row['reference'], row['pin']): row['net']
            for row in read(OUT / 'recording-nets.csv')}
    bom = {(row['board'], row['reference']): row
           for row in read(OUT / 'recording-bom.csv')}
    bias = {'A-PUI': 3.0, 'A-CMC': 2.0}
    boards = {}
    # 47uF/1uF +20% tolerance and +15% X7R allocation; 10k/100R +2%.
    # Put both PUI/CMC bias capacitors behind the full R1+R9 to overestimate
    # the slow passive time constant. EM272 has no UA3/C4.
    r_bleed_max = 10200
    r_filter_max = 102
    c47_max = 47e-6 * 1.2 * 1.15
    c1_max = 1e-6 * 1.2 * 1.15
    for board in bias:
        assert pins[board, 'C5', '1'] == pins[board, 'R9', '1'] == 'BIAS_FILTER'
        assert pins[board, 'R9', '2'] == 'GND'
        assert pins[board, 'R1', '2'] == 'BIAS_FILTER'
        assert bom[board, 'R9']['mpn'] == bom[board, 'R5']['mpn'] == '0603WAF1002T5E'
        initial = bias[board]
        c_total = c47_max + c1_max
        tau = (r_bleed_max + r_filter_max) * c_total
        residual_10s = initial * math.exp(-10 / tau)
        assert residual_10s < 3e-6
        no_capsule_filter = initial * 10000 / 10100
        boards[board] = dict(nominal_bias_source_V=initial,
                             no_capsule_filter_V=no_capsule_filter,
                             extra_filter_drop_mV=(initial - no_capsule_filter) * 1000,
                             added_nominal_current_mA=no_capsule_filter / 10000 * 1000,
                             cap_upper_F=c_total, passive_tau_upper_s=tau,
                             residual_after_10s_upper_V=residual_10s)
    em = 'A-EM272'
    assert pins[em, 'UA3', '1'] == pins[em, 'C3', '1'] == '5V_AN'
    assert pins[em, 'UA3', '2'] == pins[em, 'C3', '2'] == 'GND'
    assert pins[em, 'UA3', '3'] == 'AN_LDO_EN'
    assert pins[em, 'UA3', '5'] == pins[em, 'UA3', '6'] == pins[em, 'R1', '1'] == '5V_MIC_SW'
    assert pins[em, 'R1', '2'] == pins[em, 'C5', '1'] == 'BIAS_FILTER'
    assert bom[em, 'UA3']['mpn'] == bom['carrier', 'U9']['mpn'] == 'TPS22918DBVR'
    assert not any(row['board'] == em and row['reference'] == 'R9'
                   for row in read(OUT / 'recording-bom.csv'))
    em_tau = (30 + 102) * c47_max
    em_residual = 5 * math.exp(-.1 / em_tau)
    assert em_residual < 5e-5
    report = dict(revision='A19-LDO-ENABLE-STUDY',
                  status='PASSIVE_BIAS_ONLY',
                  netlist_sha256=hashlib.sha256((OUT / 'recording-nets.csv').read_bytes()).hexdigest(),
                  boards=boards,
                  design_delay_after_EN_LOW_before_AN_PWR_LOW_s=10,
                  assumptions=['EN LOW stops the bias LDO from sourcing current while 5V_AN is held.',
                               'No capacitor exceeds its nominal value times 1.20 tolerance and 1.15 temperature allocation.',
                               'The microphone may be absent, so its draw is zero.',
                               'The R1+R9 series value times both bias capacitors overestimates a passive two-node slow time constant.'],
                  EM272_path=dict(switch='UA3 TPS22918DBVR',
                                  maximum_RON_ohm_at_5V_105C=.079,
                                  maximum_extra_drop_mV_at_mic_max_0p6mA=.0006*.079*1000,
                                  maximum_QOD_ohm_at_VIN_5V=30,
                                  C5_upper_F=c47_max,
                                  tau_upper_s=em_tau,
                                  residual_after_0p1s_at_initial_5V_V=em_residual,
                                  CT='no-connect allowed by datasheet',
                                  conditions='RPD maximum is specified for VIN=5V with ON=0V; not an all-VIN bound.'),
                  excluded=['OPA input clamp, C6 charge transfer, amplifier output and VREF dynamics.',
                            'Full LDO output discharge under all transients and the 5V_AN QOD stage.',
                            'Bias-voltage-dependent microphone sensitivity and actual microphone current.',
                            'Unexpected battery interruption or powered microphone hot-plug.'])
    (OUT / 'reports/bias-discharge-budget.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(boards, indent=2))


if __name__ == '__main__':
    main()
