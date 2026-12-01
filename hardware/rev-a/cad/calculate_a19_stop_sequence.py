"""Conservative staged normal-stop allocation for the A19 prototype.

This combines independently bounded microphone-bias decay, the existing
passive analog tail after active drive stops, and direct 5V_AN QOD loads.
It does not pretend to be a transistor-level model or measured timing.
"""
import hashlib
import json
import math

from build_ldo_enable_candidate import OUT, DAUGHTERS
from build_input_review_candidate import read


def passive_tail(seconds=5, dt=.0002):
    # A18 passive topology, but start every node at the larger 5.5V rail
    # allocation at the end of microphone-bias shutdown.
    caps = [2e-6*1.1*1.15, 47e-6*1.2*1.15,
            1.1e-6*1.1*1.15, 1e-6*1.1*1.15]
    edges = [(0,1,(1000+100+10000)*1.02+4.9),
             (1,2,10000*1.02), (1,3,100000*1.02)]
    v = [5.5]*4
    for _ in range(round(seconds/dt)):
        currents = [0.0]*4
        for a,b,resistance in edges:
            current = (v[a]-v[b])/resistance
            currents[a]-=current
            currents[b]+=current
        currents[1]-=v[1]/(10000*1.02)
        v = [x+dt*i/c for x,i,c in zip(v,currents,caps)]
        assert min(v)>=0 and max(v)<=5.5
    return dict(zip(('CA_CB_source','VREF','3V3_AMP','AMP_IN'),v))


def main():
    pins = {(row['board'],row['reference'],row['pin']):row['net']
            for row in read(OUT/'recording-nets.csv')}
    bom = {(row['board'],row['reference']):row
           for row in read(OUT/'recording-bom.csv')}
    for board in DAUGHTERS:
        assert pins[board,'UA2','1']=='5V_AN'
        assert pins[board,'UA2','3']=='AN_LDO_EN'
        assert pins[board,'R4','1']=='3V3_AMP'
        assert pins[board,'R4','2']==pins[board,'R5','1']=='VREF'
        assert pins[board,'R5','2']=='GND'
    for board in ('A-PUI','A-CMC'):
        assert pins[board,'UA3','3']=='AN_LDO_EN'
        assert pins[board,'R9','1']==pins[board,'C5','1']=='BIAS_FILTER'
        assert pins[board,'R9','2']=='GND'
    em='A-EM272'
    assert pins[em,'UA3','3']=='AN_LDO_EN'
    assert pins[em,'UA3','5']==pins[em,'UA3','6']==pins[em,'R1','1']=='5V_MIC_SW'
    assert pins['carrier','U9','5']=='QOD_AN' and pins['carrier','R25','2']=='5V_AN'
    assert bom['carrier','R25']['value']=='1k'
    bias=json.loads((OUT/'reports/bias-discharge-budget.json').read_text())
    assert bias['netlist_sha256']==hashlib.sha256((OUT/'recording-nets.csv').read_bytes()).hexdigest()
    assert max(row['residual_after_10s_upper_V'] for row in bias['boards'].values())<2e-6
    assert bias['EM272_path']['residual_after_0p1s_at_initial_5V_V']<5e-5
    tail=passive_tail()
    assert max(tail.values())<.007
    # One daughter per channel; its only direct over-rail path into the
    # amplifier input is the added R8. The 300mA LDO's recommended reverse
    # current ceiling is 5% for a short event, while the 10mA limit is the
    # OPA input-clamp ceiling. This comparison is not a duration proof.
    input_injection_A=9.1/980
    assert input_injection_A<.010 and input_injection_A<.05*.300
    # Only capacitors directly tied to 5V_AN remain on that rail after
    # mic-bias switches and LDOs are disabled. Count a worst-case four cards.
    direct={}
    for board in ('carrier',*DAUGHTERS):
        values=[]
        for (part_board,ref),part in bom.items():
            if part_board!=board or not ref.startswith('C'):
                continue
            if pins.get((board,ref,'1'))=='5V_AN' and pins.get((board,ref,'2'))=='GND':
                assert part['value']=='1uF'
                values.append(ref)
        direct[board]=values
    assert len(direct['carrier'])==1
    assert all(len(direct[board])==2 for board in DAUGHTERS)
    cap_upper=(len(direct['carrier'])+4*max(len(direct[board]) for board in DAUGHTERS))*1e-6*1.1*1.15
    tau=(1020+30)*cap_upper
    residual=5*math.exp(-1/tau)
    assert residual<1e-20
    report=dict(revision='A19-LDO-ENABLE-STUDY',status='CONDITIONAL_NORMAL_STOP_ALLOCATION',
                netlist_sha256=hashlib.sha256((OUT/'recording-nets.csv').read_bytes()).hexdigest(),
                phases=[
                    dict(action='Isolate U11 and engage U24 shunt',allocation_s=.001),
                    dict(action='Drive AN_LDO_EN low; keep 5V_AN, 5V_SYS and 1V8_IO alive',allocation_s=10,
                         bias_residual_limit_V=2e-6),
                    dict(action='Keep sources off and allow passive analog tail',allocation_s=5,
                         worst_initial_all_nodes_V=5.5, passive_tail_V=tail),
                    dict(action='Drive AN_PWR low; keep main power alive for QOD',allocation_s=1,
                         directly_connected_capacitors=direct,direct_capacitance_upper_F=cap_upper,
                         QOD_RPD_max_ohm_at_VIN_5V=30,R25_upper_ohm=1020,
                         direct_rail_tau_s=tau,direct_rail_residual_upper_V=residual)],
                scope=[
                    'The first 10s assumes EN LOW has removed active LDO and microphone-bias drive; the remaining source is finite capacitor charge.',
                    'The following 5s uses the A18 passive topology from a deliberately high 5.5V on every node. It does not model powered OPA dynamics or clamp injection.',
                    'R25/QOD calculation covers direct 5V_AN capacitance only after LDO and microphone-bias outputs have settled.',
                    'TPS22918 RPD<=30ohm applies at VIN=5V with ON=0V; the one-second rail estimate is conditional on that source condition.',
                    'OPA input resistor bounds a single ordinary transition under its 9.1V allocation, but it does not establish an all-waveform rail-voltage guarantee.',
                    'The 9.286mA R8 bound is below the OPA 10mA input limit and the TPS7A20 15mA short-duration reverse-current advice (5% of 300mA); pulse length and rail behavior still require measurement.',
                    'Practical firmware must treat any failure to achieve isolated/shunted and EN-low states as an abnormal stop.'
                ],
                input_injection=dict(allocation_voltage_V=9.1,R8_min_ohm=980,
                                     limit_A=input_injection_A,OPA_input_abs_A=.010,
                                     LDO_short_reverse_advice_A=.05*.300),
                hardware_acceptance=['Probe 5V_AN, 3V3_AMP, VREF, BIAS_FILTER, ANA_IN and MIC_PATH_EN_N during cold and warm stop.',
                                     'Before AN_PWR falls, require 3V3_AMP and microphone bias <10mV for the prototype sequence.',
                                     'Repeat with PUI, CMC, EM272, and disconnected microphone; reject abnormal ringing/backfeed.',
                                     'Measure elapsed shutdown power and revise the 10+5+1s allocations only after validation.'])
    (OUT/'reports/stop-sequence-budget.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'passive_tail_max_mV':max(tail.values())*1000,
                      'direct_5V_AN_cap_uF':cap_upper*1e6,
                      '5V_AN_tau_ms':tau*1000,
                      'firmware_allocation_s':16.001},indent=2))


if __name__=='__main__':
    main()
