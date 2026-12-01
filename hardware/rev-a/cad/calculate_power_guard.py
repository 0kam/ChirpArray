"""A17 conditional electrical comparison. Not a qualified transient model.

The static bias calculation deliberately includes the ADC's internal VCM,
not a fictitious 50 kohm resistor to ground. That impedance is typical only.
"""
import itertools
import json
import math
from pathlib import Path
from calculate_reserve_bank import case

OUT=Path(__file__).resolve().parent/'power-guard-candidate/reports'

def parallel(*res):return 1/sum(1/r for r in res)

def analog(io=1.8,avdd=1.8,rin=50000,ra=15000,ri=4700,ru=1000,rl=1000,rpd=47000,rb=1e6):
    vref=io*rl/(ru+rl); rref=parallel(ru,rl)
    # CA blocks DC. ADC input bias is represented by its typical VCM/Rin.
    g_adc=0 if math.isinf(rin) else 1/rin
    dc=(vref/(ri+rref)+avdd/2*g_adc)/(1/(ri+rref)+1/rpd+1/rb+g_adc)
    # CB holds the reference during a fast step; CA initially acts as a short.
    load=parallel(ri,rpd,rb,rin)
    gain=load/(ra+load)
    return {'dc_V':dc,'adc_internal_vcm_V':avdd/2,'dc_offset_V':dc-avdd/2,
            'fast_step_gain':gain,'minus_3_6V_step_V':dc-3.6*gain,'plus_3_6V_step_V':dc+3.6*gain}

def main():
    nom=analog();corners=[]
    # Two percent allocation includes initial tolerance plus temperature drift.
    for io,avdd,rin in itertools.product([1.65,1.95],[1.62,1.98],[50000,math.inf]):
        for a,i,u,l,d,b in itertools.product([.98,1.02],repeat=6):
            corners.append(analog(io,avdd,rin,15000*a,4700*i,1000*u,1000*l,47000*d,1e6*b))
    prior=parallel(50000,1e6)/(33000+parallel(50000,1e6))
    highpass=1/(2*math.pi*(15000+parallel(4700,47000,1e6,50000))*1e-6)
    count=20;ir=100e6/22;leak=12/(ir/count+330)*1e6
    result={'revision':'A17-POWER-GUARD','status':'CONDITIONAL_MODEL_ONLY',
      'hold':{'A16':case(10,1),'A17':case(20,1),'isolation_budget_us':80,
              'budget_allocations_us':{'sense_and_board':10,'TPS3808E_max_at_5pct_overdrive':50,'logic_translator_ADG_and_load':1,'unvalidated_margin':19}},
      'charge':{'nominal_uF':440,'allocated_upper_uF':440*1.1*1.15,'99pct_s':-330*1.016*440e-6*1.1*1.15*math.log(.01),'required_wait_s':2},
      'sleep':{'IR_linear_extrapolation_12V_uA':leak,'prior_10_caps_uA':12/(ir/10+330)*1e6,'mixed_baseline_plus_IR_sensitivity_uA':22.21+leak,'is_typical_or_guaranteed':False},
      'analog':{'nominal':nom,'min_fast_step_V':min(c['minus_3_6V_step_V'] for c in corners),'max_fast_step_V':max(c['plus_3_6V_step_V'] for c in corners),'max_abs_dc_offset_V':max(abs(c['dc_offset_V']) for c in corners),'A16_typical_gain':prior,'gain_change_dB':20*math.log10(nom['fast_step_gain']/prior),'nominal_highpass_Hz':highpass,'reference_dividers_current_mA':4*1.8/2000*1e3},
      'leakage_allocations':{'ADG_uA':38,'U11_per_path_uA':2,'two_path_ADC_uA':4,'ANA_IN_bound_with_rail_floating_V':40e-6*(4700+1000)*1.02,'ADC_idle_bound_V':4e-6*47000*1.02,'guaranteed_for_actual_conditions':False},
      'critical_limits':['ADC input impedance and VCM are typical only; an open-input corner is a comparison, not a guaranteed device model.',
       'External DC bias and 47k ADC pulldowns shift MICx away from internal VCM. High PGA gain may saturate. Do not auto-compensate insertion loss by raising PGA.',
       'ADG isolation leakage table is measured at specified terminal/rail voltages; 38 uA is an allocation for the collapse trajectory, not a matching specification.',
       'TMUX powered-off source leakage is specified with drain held at zero; the two-path 4 uA model does not establish drain leakage at arbitrary voltage.',
       'Switch charge injection is typical only. No worst-case spike bound or SPICE/bench validation.',
       '159 us energy estimate does not prove the converters or audio DVDD remain within regulation.',
       'Bias-capacitance, rail sequencing, clamp diode leakage and PCB contamination are excluded from the linear small-signal model.']}
    assert math.isclose(case(20,1)['hold_us'],2*case(10,1)['hold_us'])
    assert result['charge']['99pct_s']<2
    assert analog(rin=math.inf)['dc_V']<1.8/2
    (OUT/'power-guard-budget.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ['charge','sleep','analog','leakage_allocations']},indent=2))
if __name__=='__main__':main()
