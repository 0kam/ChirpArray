"""A18 timing allocations and the existing passive discharge network.

No powered amplifier, LDO/QOD, diode or ADC behavioral model is implied.
The RC solve starts AFTER the source stops driving. It cannot by itself set
a guaranteed delay measured from AN_PWR falling.
"""
import csv
import hashlib
import json
import math
from pathlib import Path

HERE=Path(__file__).resolve().parent
OUT=HERE/'low-loss-candidate'


def decay(dt):
    # Nodes: CA+CB source side, VREF, 3V3_AMP, AMP_IN (MIC_PLUS fixed at 0).
    # The path CA -> RA -> R3 -> R7=0 -> R6 -> VREF exists without an op amp.
    caps=[2e-6*1.1*1.15,47e-6*1.2*1.15,1.1e-6*1.1*1.15,1e-6*1.1*1.15]
    edges=[(0,1,(1000+100+10000)*1.02+4.9),(1,2,10000*1.02),(1,3,100000*1.02)]
    v=[3.6,3.6,3.6,5.5]
    samples={};last_energy=sum(c*x*x for c,x in zip(caps,v))/2
    times=[.001,.25,1,3,5]
    for k in range(1,round(5/dt)+1):
        currents=[0.0]*4
        for a,b,resistance in edges:
            current=(v[a]-v[b])/resistance
            currents[a]-=current;currents[b]+=current
        currents[1]-=v[1]/(10000*1.02)
        v=[x+dt*i/c for x,i,c in zip(v,currents,caps)]
        assert min(v)>=0 and max(v)<=5.5
        energy=sum(c*x*x for c,x in zip(caps,v))/2
        assert energy<=last_energy+1e-15
        last_energy=energy
        for time in times:
            if k==round(time/dt):samples[str(time)]=v.copy()
    return samples


def main():
    bom=list(csv.DictReader((OUT/'recording-bom.csv').open(encoding='utf-8-sig')))
    nets=list(csv.DictReader((OUT/'recording-nets.csv').open(encoding='utf-8-sig')))
    carrier={r['reference']:r for r in bom if r['board']=='carrier'}
    # Removing U24 leaves the isolated coupling-capacitor node floating.
    # This is a charge-conservation counterexample, not a measured waveform.
    assert carrier['CA1']['value']==carrier['CB1']['value']=='1uF'
    assert carrier['CF1']['value']=='1nF'
    assert carrier['U24']['mpn']=='TMUX1112PWR'
    coupling=2e-6
    grounded=1e-9
    ratio=coupling/(coupling+grounded)
    isolated_final=.9-1.65*ratio
    assert isolated_final<-.5
    # Independent charge check at the floating node, before and after.
    assert math.isclose(coupling*(.9-1.65)+grounded*.9,
                        (coupling+grounded)*isolated_final,abs_tol=1e-18)
    shunt_comparison={
        'decision':'RETAIN_U24_FOR_NORMAL_START_STOP',
        'initial_source_V':1.65,'initial_isolated_node_V':.9,
        'final_source_V':0,'coupling_F':coupling,'grounded_F':grounded,
        'capacitive_transfer_ratio':ratio,'isolated_node_final_V':isolated_final,
        'TMUX1574_absolute_minimum_V':-.5,
        'shunted_step_current_A':1.65/(1100*.98+4.9),
        'shunted_node_excursion_magnitude_V':1.65*4.9/(1100*.98+4.9),
        'scope':[
            'Unshunted example starts at nominal recording DC levels and isolates U11 before the source falls.',
            'Leakage is neglected; no minimum restoring leakage or external bleed is guaranteed.',
            'Parasitic capacitance is omitted. The negative-limit crossing remains for grounded capacitance below 0.357uF at these initial voltages.',
            'The series 1.1kohm changes settling time, not this final charge-conservation result.',
            'Real internal clamping may change the waveform; it is not a specified normal-operation remedy.',
            'Shunted estimate assumes U24 is already ON with stable power; it is not a full shutdown or rail-ramp qualification.',
            'This rejects simple deletion, not every possible alternative topology.'
        ]}
    assert carrier['R25']['value']=='1k'
    mapping={(r['reference'],r['pin']):r['net'] for r in nets if r['board']=='carrier'}
    assert {key:mapping[key] for key in [('U9','5'),('U9','6'),('R25','1'),('R25','2')]}=={
        ('U9','5'):'QOD_AN',('U9','6'):'5V_AN',('R25','1'):'QOD_AN',('R25','2'):'5V_AN'}
    def upper_cap(part):
        value=part['value']
        if value.endswith('uF'):nominal=float(value[:-2])*1e-6
        else:
            assert value.endswith('nF'),value
            nominal=float(value[:-2])*1e-9
        return nominal*(1.2 if nominal==47e-6 else 1.1)*1.15
    # Deliberately charge every analog capacitor to 5.5 V for an energy
    # allocation. This is not a claim about their normal terminal voltages.
    daughter_caps={board:sum(upper_cap(p) for p in bom if p['board']==board and p['reference'].startswith('C'))
                   for board in ['A-PUI','A-CMC','A-EM272']}
    carrier_caps=sum(upper_cap(p) for ref,p in carrier.items() if ref=='C17' or ref.startswith(('CA','CB','CF')))
    total_cap=4*max(daughter_caps.values())+carrier_caps
    qod={'R25_ohm':1000,'R25_min_allocation_ohm':980,'VOUT_max_assumed_V':5.5,
         'branch_current_upper_A':5.5/980,'R25_power_upper_W':5.5**2/980,
         'four_daughter_total_capacitance_allocation_F':total_cap,
         'total_stored_energy_allocation_J':total_cap*5.5**2/2,
         'internal_RPD_sensitivity_ohm':[24,30,60],
         'internal_RPD_energy_share_J':{str(r):total_cap*5.5**2/2*r/(980+r) for r in [24,30,60]},
         'purpose':'External resistor required by the TPS22918 application guidance for total CL above 200uF; no recording signal attenuation.',
         'scope':['Current bound assumes 0<=VOUT<=5.5V and a passive QOD path to GND.',
                  'Capacitance and energy are allocations including all daughter caps, not an equivalent single capacitor or a turn-off time.',
                  '30ohm RPD maximum is specified at VIN=5.0V; 60ohm is a separate sensitivity case, not a guarantee over 4.5-5.5V.',
                  'Limiting U9 QOD current does not by itself bound all LDO reverse currents or prove the complete shutdown sequence.']}
    assert total_cap>200e-6 and qod['branch_current_upper_A']<.006
    for board in ['A-PUI','A-CMC','A-EM272']:
        parts={r['reference']:r for r in bom if r['board']==board}
        assert parts['R7']['value']=='0'
        assert parts['R6']['value']==parts['R5']['value']==parts['R4']['value']=='10k'
        mapping={r['reference']+'.'+r['pin']:r['net'] for r in nets if r['board']==board}
        expected={'R3.1':'AMP_OUT','R3.2':'AOUT','R7.1':'AMP_OUT','R7.2':'AMP_FB',
                  'R6.1':'AMP_FB','R6.2':'VREF','R5.1':'VREF','R5.2':'GND'}
        assert all(mapping[k]==v for k,v in expected.items())
    first=decay(50e-6);fine=decay(25e-6)
    error=max(abs(a-b) for time,row in fine.items() for a,b in zip(row,first[time]))
    assert error<.0005,error
    assert fine['5'][0]<.005
    out={'revision':'A18-LOW-LOSS-STUDY','status':'SEQUENCE_MODEL_NOT_HARDWARE_QUALIFICATION',
         'source_netlist_sha256':hashlib.sha256((OUT/'recording-nets.csv').read_bytes()).hexdigest(),
         'existing_discharge_path':['CA/CB','RA','R3','R7=0','R6','R5','GND'],
         'extra_AOUT_bleed':'Not adopted: the existing feedback network provides a path.',
         'U9_QOD_budget':qod,
         'U24_deletion_comparison':shunt_comparison,
         'capacitance_allocations_F':{'CA_CB':2e-6*1.1*1.15,'C7':47e-6*1.2*1.15,
                                    'C2_C8':1.1e-6*1.1*1.15,'C6':1e-6*1.1*1.15},
         'resistance_allocation':'nominal +2%; U24 Ron 4.9 ohm',
         'node_order':['CA_CB_source','VREF','3V3_AMP','AMP_IN'],
         'initial_V':[3.6,3.6,3.6,5.5],
         'voltage_after_source_stops_driving_s':fine,
         'maximum_dt_halving_difference_V':error,
         'provisional_firmware_allocations':{'isolation_switch_wait_ms':1,
             'analog_bias_warmup_ms':3000,'discard_after_U11_connect_ms':2000,
             'analog_power_off_to_main_off_ms':5000},
         'switch_datasheet_conditions':{'U11_OFF_max_ns':95,'U11_ON_max_us':35,
             'U11_test_load':'RL=200 ohm, CL=15 pF','U24_transition_max_ns_at_85C':18,
             'U24_test_load':'VS=3V, RL=200 ohm, CL=15 pF',
             'warning':'Board capacitance, rail ramps, GPIO/latch timing and inter-switch ordering are not these test conditions.'},
         'limitations':['RC decay assumes U24 remains ON and 5V_SYS/IO rails remain stable.',
             'LDO disable, amplifier recovery, microphone bias collapse and back-feed are excluded; this is not a guaranteed 5s end-to-end turn-off specification.',
             'ADC 50k typical AC input is not used in the shutdown RC network.',
             'Unexpected battery loss is outside this ordinary firmware sequence.',
             'No actual firmware build, flash, measurement or timing test was performed.'],
         'sources':['https://www.ti.com/lit/ds/symlink/tmux1574.pdf',
                    'https://www.ti.com/lit/ds/symlink/tmux1111.pdf',
                    'https://www.ti.com/lit/ds/symlink/tps22918.pdf',
                    'https://www.ti.com/lit/ds/symlink/tps7a20.pdf']}
    (OUT/'reports/sequence-study.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps({'five_second_V':fine['5'],'numerical_error_V':error},indent=2))


if __name__=='__main__':main()
