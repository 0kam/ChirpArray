"""Compare a resistor-charged input reserve using manufacturer typical C(V).

This is an analytical design comparison, not SPICE or a qualified minimum.
The bank is in A-routing-11 CAD. Run with Python 3; not hardware qualification.
"""
import bisect
import json
import math
from pathlib import Path
from calculate_power_fail import thresholds

HERE = Path(__file__).resolve().parent
CURVE = json.loads((HERE/'reports/reserve-capacitor-dc-bias.json').read_text())
POINTS = CURVE['voltage_delta_percent']
XS = [p[0] for p in POINTS]


def capacitance(v, count, factor):
    assert XS[0] <= v <= XS[-1]
    i = min(max(1, bisect.bisect_left(XS, v)), len(XS)-1)
    (a, c), (b, d) = POINTS[i-1:i+1]
    delta = c+(d-c)*(v-a)/(b-a)
    return count*22e-6*(1+delta/100)*factor


def bus_voltage(cap_v, power, diode_v, resistance):
    available = cap_v-diode_v
    disc = available*available-4*resistance*power
    if available <= 0 or disc < 0:
        return 0
    return (available+math.sqrt(disc))/2


def duration(start, end, power, diode_v, resistance, cfunc, steps=2000):
    if start <= end:
        return 0
    dv = (start-end)/steps
    # I=P/Vbus; dt=C(Vcap)*dVcap/I. Includes diode and path loss.
    return sum(cfunc(end+(i+.5)*dv)*bus_voltage(end+(i+.5)*dv, power, diode_v, resistance)
               for i in range(steps))*dv/power


def case(count, load, diode_v=1, factor=.9*.85*.9*.8, resistance=.3):
    power = 5.4*load/.8+.1
    trip = thresholds(1_909_000, (1_000_000*25e-6 + 909_000*50e-6)/1_909_000)['falling_5pct_overdrive']['min_V']
    end = 6+diode_v+power/6*resistance
    # 9 V minimum battery input; allocate 0.5 V to protection, charging and leakage.
    start = min(8.5, trip+diode_v+power/trip*resistance)
    return {'count': count, 'load_5V_A': load, 'power_W': power,
            'diode_drop_allocation_V': diode_v, 'path_resistance_allocation_ohm': resistance,
            'capacitance_factor': factor, 'allocated_minimum_precharged_cap_V':8.5,'start_cap_V': start, 'end_cap_V': end,
            'start_bus_V': bus_voltage(start,power,diode_v,resistance),
            'effective_C_at_start_uF': capacitance(start,count,factor)*1e6,
            'hold_us': duration(start,end,power,diode_v,resistance,
                               lambda v:capacitance(v,count,factor))*1e6}


def main():
    factors = {'typical_25C_curve':1, 'allocated_tolerance_temperature_age_and_20pct_margin':.9*.85*.9*.8}
    cases = {k:[case(n,load,vd,factor) for n in (4,6,8,10) for load in (.25,.5,1) for vd in (.5,1)]
             for k,factor in factors.items()}
    selected = case(10,1)
    # Charge bound ignores DC-bias reduction, hence uses maximum allocated C.
    r_error = .01 + 100e-6*60
    rmax = 330*(1+r_error)
    cmax = 10*22e-6*1.1*1.15
    charge = {'R_nominal_ohm':330,'R_initial_tolerance_fraction':.01,'R_total_error_fraction_including_TCR':r_error,'allocated_max_C_uF':cmax*1e6,
              'initial_current_at_16V_A':16/(330*(1-r_error)),'initial_power_at_16V_W':16**2/(330*(1-r_error)),
              'time_to_99pct_s':-rmax*cmax*math.log(.01),'settling_requirement_before_mic_enable_s':1,
              'maximum_charge_energy_at_16V_J':.5*cmax*16**2,
              'resistor_P70_W':3,'resistor_linear_derated_at_85C_W':3*(155-85)/(155-70)}
    # Independent constant-capacitance / zero-series-loss energy identity.
    assert math.isclose(duration(8,6,5,0,0,lambda v:100e-6),100e-6*(64-36)/10,rel_tol=1e-12)
    assert case(10,1)['hold_us'] > case(8,1)['hold_us'] > case(6,1)['hold_us']
    assert case(10,.5)['hold_us'] > selected['hold_us']
    assert selected['hold_us'] > 75
    assert charge['time_to_99pct_s'] < 1 and charge['initial_power_at_16V_W'] < charge['resistor_linear_derated_at_85C_W']
    assert bus_voltage(1,10,1,.1)==0
    ir_min = min(10000,100/22)*1e6
    leakage = {'source':'https://media.digikey.com/pdf/Data%20Sheets/Samsung%20PDFs/CL32B226KAJNNNE_Spec.pdf',
               'reference_sheet_effective_date':'2013-03-01',
               'test':'Rated voltage applied for 60 to 120 seconds; initial IR',
               'minimum_IR_per_capacitor_ohm':ir_min,
               'bank_current_at_25V_test_uA':10*25/ir_min*1e6,
               'linear_IR_sensitivity_at_12V_uA':12/(ir_min/10+330)*1e6,
               'note':'12 V extrapolation is a constant-resistance sensitivity, not a measured typical or temperature guarantee. Does not include existing capacitor/board leakage.'}
    assert math.isclose(leakage['bank_current_at_25V_test_uA'],55)
    result={'status':'IN_A_ROUTING_11_CAD_TRANSIENT_AND_LEAKAGE_UNQUALIFIED',
            'topology':'VIN_PROTECTED -> 330 ohm -> RESERVE; capacitor bank to GND; diode anode RESERVE, cathode VIN_PROTECTED',
            'CAD_parts':{'capacitor':'CL32B226KAJNNNE','count':10,'nominal_total_uF':220,
                                        'charge_resistor':'3522330RFT, 330 ohm, 3 W at 70 C, 1 percent, 100 ppm/K',
                                        'diode':'STPS3L40UF; cold forward-drop and transient measurements pending'},
            'C_curve_source':CURVE['source'],'C_curve_conditions':{k:CURVE[k] for k in ('temperature_C','frequency_Hz','AC_test_V')},
            'cases':cases,'selected_allocated_case':selected,'charging':charge,'initial_IR_sensitivity':leakage,
            'leakage_sensitivity_added_battery_uA':[1,5,25,50],
            'limitations':['Manufacturer C(V) is typical, not a guaranteed minimum.',
                          'Combined derating factors and 1 V diode drop are design allocations, not manufacturer corners.',
                          'Capacitance frequency/temperature/bias interaction and aging require measurement.',
                          'Existing input capacitors are excluded from credited hold time.',
                          'Does not model converter transient regulation or audio DVDD shutdown.',
                          'No short-circuit, recharge, diode-surge or TVS qualification. Charge resistor initial power is below the derated continuous comparison limit; PCB thermal behavior untested.',
                          'Actual leakage must be added to the baseline; do not claim 25 uA target passed.',
                          'Requires >=8.5 V precharge at 9 V battery input, one second settling, and latched isolation after a supply fault.']}
    (HERE/'reports/reserve-bank-estimates.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'selected':selected,'charge':charge},indent=2))


if __name__=='__main__':main()
