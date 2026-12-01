"""A18 load clarification; preserves the A16 report and does not certify timing."""
import csv
import hashlib
import json
from pathlib import Path
from calculate_pdm_receiver import calculate

BASE=Path(__file__).resolve().parent/'low-loss-candidate'


def main():
    rows=list(csv.DictReader((BASE/'recording-bom.csv').open(encoding='utf-8-sig')))
    parts={r['reference']:r for r in rows if r['board']=='carrier'}
    assert all(parts[f'R{i}']['value']=='100k' and parts[f'R{i}']['dnp']=='False' for i in range(21,25))
    assert parts['U23']['mpn']=='SN74AXC4T245PWR'
    nets=list(csv.DictReader((BASE/'recording-nets.csv').open(encoding='utf-8-sig')))
    for i,ch in enumerate('ABCD'):
        connected={(r['reference'],r['pin']) for r in nets if r['board']=='carrier' and r['net']==f'PDM_RX_{ch}'}
        assert connected=={('U23',str(13-i)),('U11',str((3,6,10,13)[i]))}
    inherited=calculate()
    current_rail_endpoint=1.84/98000+4e-6
    static_pull_scenario=1.84*(1/98000+1/71000)
    report={
        'revision':'A18-LOW-LOSS-STUDY','status':'CONDITIONAL_PROTOTYPE_BUDGET_NOT_HARDWARE_PASS',
        'source_netlist_sha256':hashlib.sha256((BASE/'recording-nets.csv').read_bytes()).hexdigest(),
        'inherited_DC_ideal_margins_V':inherited['dc_V'],
        'inherited_timing_terms_ns':inherited['datasheet_delay_terms_ns'],
        'inherited_half_cycle_budgets_ns':inherited['remaining_budget_ns'],
        'load_cases':{
            'external_pull_min_allocated_ohm':98000,
            'AXC_rail_endpoint_input_current_max_A_to85C':4e-6,
            'mic_HIGH_external_plus_endpoint_current_A':current_rail_endpoint,
            'RD0_max_allocated_ohm':102,
            'RD0_drop_endpoint_case_V':102*current_rail_endpoint,
            'constant_71k_sensitivity_current_A':static_pull_scenario,
            'constant_71k_sensitivity_RD0_drop_V':102*static_pull_scenario,
            'constant_71k_parallel_external_ohm':1/(1/71000+1/100000),
            'other_mic_high_Z_current':'not specified; not assumed zero for qualification',
            'internal_pulldown_model':'dynamic per TI family FAQ; 71k is typical, not a fixed all-state bound',
            'double_counting':'Do not sum the 71k scenario and the input-current specification as independent guaranteed currents.'},
        'decisions':[
            'Keep existing R21-R24 for this prototype; no additional PDM_RX resistors.',
            'IM73 retained and MP34 comparison retained under the user-authorized waveform-validation prototype scope.',
            'Do not certify IM73 100ns delay: its 100pF/100k test load differs from the complete shared-data net.',
            'The 100uA VOH/VOL test condition belongs to AXC output, not IM73 output.',
            'Before PDM power removal or audio DVDD disable, isolate U11; no valid capture is expected while rails ramp.'
        ],
        'prototype_acceptance':[
            'Measure actual IO and DVDD against the 1.65..1.95V budget envelope under recording load.',
            'At all eight attached microphones, verify 3.072MHz clock, duty 48..52%, and rise/fall <=13ns for IM73.',
            'At AXC inputs verify HIGH >=0.65*VCCA, LOW <=0.35*VCCA, and transition <=10ns/V over the datasheet-defined voltage interval.',
            'At CXD verify HIGH >=0.7*DVDD, LOW <=0.3*DVDD, setup >=5ns and hold >=0ns at both DDR edges (Sony p.38).',
            'Repeat with shortest and 20cm cables, both microphones sharing every DATA net, and intended supply/temperature corners.',
            'Record probe loading and actual clock/data arrival times; do not pass on a typical mux propagation delay alone.'
        ],
        'sources':inherited['sources']+[
            'https://e2e.ti.com/support/logic-group/logic/f/logic-forum/1101096/faq-why-is-there-a-voltage-offset-at-the-input-of-the-sn74axcxtxxx-device',
            'https://e2e.ti.com/support/logic-group/logic/f/logic-forum/788628/faq-what-should-be-done-with-unused-i-o-pins-of-the-level-translator-devices']}
    assert current_rail_endpoint<23e-6 and static_pull_scenario<45e-6
    (BASE/'reports/pdm-load-budget.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['load_cases'],indent=2))


if __name__=='__main__':main()
