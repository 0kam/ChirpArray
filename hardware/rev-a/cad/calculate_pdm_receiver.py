"""A16 DC and timing budgets; deliberately not a hardware PASS certificate."""
import json
import math
from pathlib import Path


def calculate():
    pdm_min, pdm_max = 1.76, 1.84
    # Qualification envelope, NOT a measured/derived Spresense supply tolerance.
    io_min, io_max = 1.65, 1.95
    dvdd_min, dvdd_max = 1.65, 1.95
    period_ns = 1e9/3_072_000
    dc = {
        'A15_direct_high_margin_at_nominal_DVDD_V':.7*pdm_min-.7*1.8,
        'A15_direct_low_margin_at_nominal_DVDD_V':.3*1.8-.3*pdm_max,
        'A16_IM73_to_AXC_ideal_high_margin_V':(.7-.65)*pdm_min,
        'A16_IM73_to_AXC_ideal_low_margin_V':(.35-.3)*pdm_min,
        'A16_AXC_to_CXD_high_margin_V':io_min-.1-.7*dvdd_max,
        'A16_AXC_to_CXD_low_margin_V':.3*dvdd_min-.1,
        'CXD_to_LVC_clock_high_margin_V':dvdd_min-.2-.65*pdm_max,
        'CXD_to_LVC_clock_low_margin_V':.35*pdm_min-.2,
        'LVC_to_IM73_clock_high_margin_V':pdm_min-.1-.65*pdm_min,
        'LVC_to_IM73_clock_low_margin_V':.35*pdm_min-.1,
    }
    delay = {'IM73_tDV_max_ns_at_100pF_100kohm':100,
             'LVC_clock_tpd_max_ns_at_30pF_minus40_to85C':9.1,
             'AXC_data_tpd_max_ns_at_15pF':7,
             'CXD_setup_min_ns':5}
    budget = sum(delay.values())
    result = {
        'revision':'A16-INPUT-REVIEW','qualification':'OPEN; calculated conditional budget only',
        'assumptions':{'PDM_rail_V':[pdm_min,pdm_max],
                       'IO_and_DVDD_qualification_envelope_V':[io_min,io_max],
                       'output_load_max_uA_for_VOH_VOL':100,
                       'IM73_electrical_table_test_temperature_C':25,
                       'AXC_idle_bias_leakage_table_temperature_C':[-40,85]},
        'dc_V':dc,'datasheet_delay_terms_ns':delay,'period_ns':period_ns,
        'remaining_budget_ns':[{'shorter_half_cycle_fraction':d,
                               'remaining_for_cable_RC_mux_thresholds_ns':d*period_ns-budget}
                              for d in [.40,.48,.50]],
        'idle_bias':{'resistor_ohm':100000,'tolerance_fraction':.01,
                     'AXC_input_leakage_uA_to85C':4,
                     'AXC_only_idle_voltage_bound_V':4e-6*101000,
                     'additional_leakage_budget_uA_before_VIL':
                         (.35*pdm_min/101000-4e-6)*1e6,
                     'note':'IM73 high-Z leakage is not specified here; idle LOW is not qualified.'},
        'required_before_H2b_closure':[
            'Confirm loaded IO and DVDD are within the stated envelope during capture.',
            'Bound static output loads at <=100 uA; include both mic branches and RD0.',
            'Include cable/PCB capacitance, ground shift, 100 ohm RD0 and 33 ohm clocks.',
            'AXC input slew <=10 ns/V, plus IM73 clock rise/fall <=13 ns at its pins.',
            'The LVC 30 pF and AXC 15 pF test loads are not permission to exceed them.',
            'TMUX propagation 95 ps is typical, not a worst-case timing bound.',
            'Verify both DDR edges and hold time, including undriven DATA intervals.',
            'IM73 >3 MHz clock duty must be 48..52 percent; 40 percent row is not compliant.',
            'The IM73 table default is 25 C; do not turn this budget into an all-temperature claim.'
        ],
        'sources':[
            'https://www.ti.com/lit/ds/symlink/sn74axc4t245.pdf',
            'https://www.ti.com/lit/ds/symlink/sn74lvc2g125.pdf',
            'https://www.ti.com/lit/ds/symlink/tmux1574.pdf',
            'https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf',
            '../manufacturing/design-review-20260924/IM73D122-Rev1.00.pdf'
        ]}
    assert dc['A15_direct_high_margin_at_nominal_DVDD_V']<0
    assert dc['A15_direct_low_margin_at_nominal_DVDD_V']<0
    assert math.isclose(dc['A16_IM73_to_AXC_ideal_high_margin_V'],.088)
    return result


if __name__=='__main__':
    output=Path(__file__).resolve().parent/'input-review-candidate/reports/pdm-receiver-budget.json'
    output.write_text(json.dumps(calculate(),indent=2)+'\n')
    print(output)
