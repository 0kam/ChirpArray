"""Check the A19 post-bias input resistor, including its noise cost.

Reuses A18's explicitly limited white-noise model without modifying A18
artifacts. Not a transient simulation or an ADC/recording qualification.
"""
import hashlib
import json
import math

from build_ldo_enable_candidate import HERE, OUT, DAUGHTERS
from build_input_review_candidate import read
from calculate_a18_noise import K, a_weight, noise_psd


def integrate(source, upper, df, resistance=1000, temperature=298.15):
    sums = dict(before=0.0, after=0.0, R8=0.0)
    for i in range(round((upper-20)/df)):
        f = 20+(i+.5)*df; w = 2j*math.pi*f
        zsrc = source+1/(w*1e-6)
        zref = 1/(1/5000+w*47e-6)
        zin = 1/(1/zsrc+1/(100000+zref))
        load = 1/(1/50020+w*1e-9)
        transfer = load/(1100+1/(w*2e-6)+load)*50000/50020
        psd = noise_psd(f, source, temperature)
        before = sum(psd.values())
        resistor = 4*K*temperature*resistance*abs(transfer)**2
        # R8 is after the R2/VREF junction, so only the OPA current-noise
        # impedance and the new resistor's thermal noise change in this model.
        after = before-psd['OPA_current_white']+(2e-15)**2*abs((zin+resistance)*transfer)**2+resistor
        for key, value in [('before', before), ('after', after), ('R8', resistor)]:
            sums[key] += value*a_weight(f)**2*df
    return {k:math.sqrt(v) for k,v in sums.items()}


def signal_ratio(f, source, capacitance, resistance=1000):
    w = 2j*math.pi*f
    zsrc = source+1/(w*1e-6)
    zref = 1/(1/5000+w*47e-6)
    zth = 1/(1/zsrc+1/(100000+zref))
    return (1+w*capacitance*zth)/(1+w*capacitance*(zth+resistance))


def main():
    nets = read(OUT/'recording-nets.csv'); bom = read(OUT/'recording-bom.csv')
    for board in DAUGHTERS:
        mapping = {(r['reference'],r['pin']):r['net'] for r in nets if r['board']==board}
        assert {key:mapping[key] for key in [('C6','2'),('R2','1'),('R8','1'),('R8','2'),('UA1','3')]} == {
            ('C6','2'):'AMP_IN',('R2','1'):'AMP_IN',('R8','1'):'AMP_IN',
            ('R8','2'):'AMP_IN_LIMIT',('UA1','3'):'AMP_IN_LIMIT'}
        assert next(r for r in bom if (r['board'],r['reference'])==(board,'R8'))['value']=='1k'
        if board != 'A-EM272':
            assert {key:mapping[key] for key in [('C5','1'),('R9','1'),('R9','2')]} == {
                ('C5','1'):'BIAS_FILTER',('R9','1'):'BIAS_FILTER',('R9','2'):'GND'}
            assert next(r for r in bom if (r['board'],r['reference'])==(board,'R9'))['value']=='10k'
        else:
            assert not any(r['board']==board and r['reference']=='R9' for r in bom)
    # Allocation for monotonic ordinary rail transitions, not hot plug:
    # initial input 0..3.6V, microphone node 0..5.5V. An ideal C6 can shift
    # its far end by at most the microphone's full 5.5V step. Ignore clamp
    # forward voltage to overestimate current. R2's restoring path is ignored.
    voltage_bound = 3.6+5.5
    current_bound = voltage_bound/(1000*.98)
    assert current_bound < .010
    report = dict(revision='A19-LDO-ENABLE-STUDY', status='ANALYTICAL_COMPARISON_ONLY',
                  netlist_sha256=hashlib.sha256((OUT/'recording-nets.csv').read_bytes()).hexdigest(),
                  input_current_allocation=dict(max_resistor_voltage_V=voltage_bound,
                    resistor_min_ohm=980, upper_A=current_bound, TI_input_limit_A=.010,
                    normal_single_transition_only=True, full_shutdown_proven=False),
                  noise={}, extra_signal_loss_dB=[], sources=[
                    'https://www.ti.com/lit/ds/symlink/opa376.pdf'],
                  limitations=[
                    'The 3.6V and 5.5V rail allocations must be checked against the final power design.',
                    'This current bound does not prove reverse-feed rail voltage, output-pin stress or the full stop sequence.',
                    'No hot-plug, repetitive switching, ringing or capacitor energy-pumping guarantee.',
                    'OPA376 permits beyond-rail inputs with <=10mA in section 7.3.5; no functional recording is claimed during this transient.',
                    'A18 white-noise/ideal-unity-buffer assumptions are inherited, including omitted 1/f, LDO and EMI noise.',
                    '13pF and 6.5pF are typical input capacitances. Their sum-to-ground model is a sensitivity case, not a guaranteed maximum.',
                    'ADC PGA0 typical 20Hz-20kHz noise is only used for the 20kHz comparison, not as a 16kHz measurement.'])
    adc = .9/(2*math.sqrt(2))*10**(-90/20)
    for source in (2200,3900):
        for upper in (8000,20000):
            coarse = integrate(source,upper,2)
            fine = integrate(source,upper,1)
            assert max(abs(fine[k]-coarse[k]) for k in fine)<1e-10
            row = dict(source_ohm_assumed=source, bandwidth_Hz=[20,upper], Vrms_A=fine,
                       electronics_noise_increase_dB=20*math.log10(fine['after']/fine['before']))
            if upper==20000:
                row['electronics_plus_ADC_PGA0_increase_dB'] = 10*math.log10(
                    (fine['after']**2+adc**2)/(fine['before']**2+adc**2))
            report['noise'][f'{source}ohm_{upper}Hz'] = row
        for f in (1000,8000,20000,24000):
            ratio = signal_ratio(f,source,19.5e-12)
            loss = -20*math.log10(abs(ratio))
            assert 0<=loss<.001
            report['extra_signal_loss_dB'].append(dict(f_Hz=f,source_ohm=source,loss_dB=loss))
    report['R8_white_noise_nV_per_sqrt_Hz_at_25C'] = math.sqrt(4*K*298.15*1000)*1e9
    (OUT/'reports/input-resistor-budget.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'input_bound_mA':current_bound*1000,
                      'max_extra_loss_dB':max(r['loss_dB'] for r in report['extra_signal_loss_dB']),
                      '20k_noise':report['noise']['2200ohm_20000Hz']},indent=2))


if __name__=='__main__': main()
