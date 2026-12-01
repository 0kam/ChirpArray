"""A18 analog noise budget and gain/headroom sensitivity, not qualification.

Only the ADC PGA=0 A-weighted noise is specified. Nonzero-gain rows compare
two explicit ADC-noise assumptions, not a prediction of the actual PGA.
Microphone spectral noise, LDO ripple/PSRR, EMI and MLCC acoustics are not known.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
from calculate_low_loss_input import gain, db

HERE=Path(__file__).resolve().parent
BASE=HERE/'low-loss-candidate'
K=1.380649e-23


def a_weight(f):
    def response(x):
        return 12194**2*x**4/((x*x+20.6**2)*math.sqrt((x*x+107.7**2)*(x*x+737.9**2))*(x*x+12194**2))
    return response(f)/response(1000)


def noise_psd(f,source,temperature):
    s=2j*math.pi*f
    # Microphone self noise (including its specified load) is entered once,
    # separately. Do not add a second Johnson source for the microphone Rs.
    zsrc=source+1/(s*1e-6)
    zref=1/(1/5000+s*47e-6)
    r2_to_input=zsrc/(zsrc+100000+zref)
    ref_to_input=r2_to_input
    zin=1/(1/zsrc+1/(100000+zref))
    load=1/(1/50020+s*1e-9)
    series_to_adc=load/(1100+1/(s*2e-6)+load)*50000/50020
    # Switch represented as a 20 ohm series noise source in the loss model.
    upstream=1/(1/(1100+1/(s*2e-6))+s*1e-9)
    switch_to_adc=50000/(20+upstream+50000)
    return {
        'OPA_voltage_white':(7.5e-9)**2*abs(series_to_adc)**2,
        'OPA_current_white':(2e-15)**2*abs(zin*series_to_adc)**2,
        'R2_100k':4*K*temperature*100000*abs(r2_to_input*series_to_adc)**2,
        'R4_R5_parallel':4*K*temperature/5000*abs(zref*ref_to_input*series_to_adc)**2,
        'R3_100_RA_1k':4*K*temperature*1100*abs(series_to_adc)**2,
        'U11_20ohm_model':4*K*temperature*20*abs(switch_to_adc)**2,
    }


def integrate(source,upper,temperature,df):
    totals={};n=round((upper-20)/df)
    for i in range(n):
        f=20+(i+.5)*df
        for name,psd in noise_psd(f,source,temperature).items():
            totals[name]=totals.get(name,0)+psd*a_weight(f)**2*df
    return {name:math.sqrt(v) for name,v in totals.items()}


def main():
    rows=list(csv.DictReader((BASE/'recording-bom.csv').open(encoding='utf-8-sig')))
    for board in ('A-PUI','A-CMC','A-EM272'):
        parts={r['reference']:r for r in rows if r['board']==board}
        assert {r:parts[r]['value'] for r in ('R2','R3','R4','R5','R6','R7','C6','C7')}=={
            'R2':'100k','R3':'100','R4':'10k','R5':'10k','R6':'10k','R7':'0','C6':'1uF','C7':'47uF'}
    carrier={r['reference']:r for r in rows if r['board']=='carrier'}
    assert all(carrier[f'DA{i}']['dnp']=='True' and carrier[f'RA{i}']['value']=='1k' for i in range(1,5))
    mics=json.loads((HERE/'reports/low-loss-input-study.json').read_text())['assumptions']['microphones']
    adc_noise=.9/(2*math.sqrt(2))*10**(-90/20)
    result={'status':'ANALYTICAL_BUDGET_NOT_MEASURED','boards_unchanged':True,
        'source_BOM_sha256':hashlib.sha256((BASE/'recording-bom.csv').read_bytes()).hexdigest(),
        'ADC_PGA0_input_noise_Vrms_A_20_to_20k':adc_noise,'microphones':{},
        'assumptions':[
            'A-weighting normalized at 1kHz; midpoint integration, independently repeated at half step.',
            'OPA376 1kHz typical densities are held white over the band; 1/f excess is omitted.',
            'Unity feedback R7=0 means no R6 feedback voltage-noise gain. R4/R5 and R2 coupling are included.',
            'Microphone A-weighted noise is multiplied by the 1kHz gain; its unknown noise spectrum is not reconstructed.',
            'ADC 90dBA and 50k are typical, PGA0 at 48kHz with 20Hz-20kHz bandwidth.',
            '20Hz-8kHz electronics integrals are given separately; no total 16kHz system SNR is inferred.',
            'Nonzero PGA rows are sensitivity scenarios, not guaranteed bounds or achieved SNR.',
            'LDO/bias rail noise, ADC preamplifier split, EMI, leakage shot noise, dielectric noise and microphonics are omitted.'
        ],
        'sources':['https://www.ti.com/lit/ds/symlink/opa376.pdf',
                   'https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf',
                   'https://ws-bos.comsol.com/blogs/computing-transient-sound-pressure-levels-in-comsol/']}
    # ADC DC resistance is not specified. Sweep assumptions, never substitute
    # the 50kohm AC figure as a guaranteed DC parameter.
    dc_rows=[]
    for label,cap_ir in [('initial_test',100e6),('endurance_test',25e6),('moisture_test',12.5e6)]:
        source_path=cap_ir/2+1100
        for adc_r in (50000,500000,1000000):
            switch_injection=(50+.3)*1e-9
            delta=(.75/source_path+switch_injection)/(1/source_path+1/adc_r)
            assert math.isclose(delta/adc_r,(.75-delta)/source_path+switch_injection,abs_tol=1e-18)
            dc_rows.append({'capacitor_test':label,'each_cap_IR_ohm':cap_ir,
                            'assumed_ADC_DC_ohm':adc_r,'positive_DC_shift_V':delta})
    result['DC_sensitivity']={
        'rows':dc_rows,'initial_source_V':1.65,'ADC_bias_V':.9,
        'status':'PARTIAL_SENSITIVITY_NOT_DC_QUALIFICATION',
        'source':'https://datasheet.ciiva.com/25788/cl10b105kp8nnnc-25788304.pdf',
        'limitations':[
            'Manufacturer-authored two-page CL10B105KP8NNNC sheet hosted by a third party; revision not shown.',
            'Initial/endurance/moisture IR test criteria are not interchangeable operating-temperature limits.',
            'Resistance model extrapolates rated-voltage insulation tests to the low working voltage.',
            '50nA U11 and 0.3nA U24 use their specified test conditions, not guaranteed actual-bias leakage.',
            'CF, PCB leakage, ADC intrinsic offset and temperature/contamination effects are omitted.',
            'ADC DC resistance is an independent sensitivity variable, not its 50kohm typical AC impedance.'
        ]}
    for name,mic in mics.items():
        source=mic['source_ohm_assumed'];h=abs(gain(1000,mic,'A18_linear'))
        n=integrate(source,20000,298.15,2)
        fine=integrate(source,20000,298.15,1)
        assert max(abs(n[k]-fine[k]) for k in n)<1e-10
        electronics=math.sqrt(sum(v*v for v in fine.values()))
        sensitivity=10**(mic['sensitivity_dBV_Pa']/20)
        signal=sensitivity*h;mic_noise=signal/10**(mic['snr_dBA']/20)
        gain_rows=[]
        for g in (0,6,9,12,15):
            v=.9/(2*math.sqrt(2))*10**(-g/20)
            gain_rows.append({'PGA_dB':g,'ADC_nominal_fullscale_input_Vrms':v,
                'nominal_sine_fullscale_SPL':94+db(v/signal),
                'optimistic_fixed_ADC_output_noise_SNR_dBA':db(signal/math.sqrt(mic_noise**2+electronics**2+(adc_noise/10**(g/20))**2)),
                'fixed_ADC_input_noise_SNR_dBA':db(signal/math.sqrt(mic_noise**2+electronics**2+adc_noise**2))})
        result['microphones'][name]={
            'gain_1k_dB':db(h),'electronics_noise_at_ADC_Vrms_A_20_to_20k':fine,
            'electronics_total_at_ADC_Vrms_A_20_to_20k':electronics,
            'electronics_noise_at_ADC_Vrms_A_20_to_8k':integrate(source,8000,298.15,1),
            'electronics_noise_at_ADC_Vrms_A_20_to_20k_85C':integrate(source,20000,358.15,1),
            'microphone_noise_at_ADC_Vrms_A_1k_gain_approximation':mic_noise,
            'gain_sensitivity':gain_rows}
    assert abs(db(a_weight(1000)))<1e-12
    assert abs(db(a_weight(100))-(-19.14))<.1
    assert abs(db(a_weight(10000))-(-2.49))<.1
    assert all(r['gain_sensitivity'][0]['optimistic_fixed_ADC_output_noise_SNR_dBA']==r['gain_sensitivity'][0]['fixed_ADC_input_noise_SNR_dBA'] for r in result['microphones'].values())
    (BASE/'reports/noise-study.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({name:{'electronics_uVrms_A':r['electronics_total_at_ADC_Vrms_A_20_to_20k']*1e6,
                          'SNR_PGA0_dBA':r['gain_sensitivity'][0]['fixed_ADC_input_noise_SNR_dBA']}
                      for name,r in result['microphones'].items()},indent=2))


if __name__=='__main__':main()
