"""Steady-state logic margins for A19's buffered LDO control.

The EN load includes an explicit 1uA-per-LDO allocation, not an invented
manufacturer guarantee across every voltage. Startup rail ramps are separate.
"""
import hashlib
import json

from build_ldo_enable_candidate import OUT, DAUGHTERS
from build_input_review_candidate import read


def main():
    rows=read(OUT/'recording-nets.csv')
    pins={(r['board'],r['reference'],r['pin']):r['net'] for r in rows}
    expected={('J1','73'):'AN_LDO_EN_REQ',('R27','1'):'AN_LDO_EN_REQ',('R27','2'):'GND',
              ('U25','1'):'1V8_IO',('U25','2'):'AN_LDO_EN_REQ',('U25','3'):'GND',
              ('U25','4'):'AN_LDO_EN_DRV',('U25','5'):'1V8_IO',
              ('R26','1'):'AN_LDO_EN_DRV',('R26','2'):'AN_LDO_EN',
              ('C32','1'):'1V8_IO',('C32','2'):'GND'}
    for (ref,pin),net in expected.items():assert pins['carrier',ref,pin]==net
    for board in DAUGHTERS:
        assert pins[board,'JA0','3']==pins[board,'UA2','3']=='AN_LDO_EN'
        assert pins[board,'UA2','1']=='5V_AN'
        assert pins[board,'UA3','3']=='AN_LDO_EN'
    vmin,vmax=1.65,1.95
    gpio_high_margin=(vmin-.4)-.65*vmin
    gpio_low_margin=.35*vmin-.4
    allocated_load=8*1e-6
    series=1000*1.02
    enable_high=vmin-.1-allocated_load*series
    enable_low=.1+allocated_load*series
    assert allocated_load<20e-6 and enable_high>1.1 and enable_low<.3
    assert gpio_high_margin>0 and gpio_low_margin>0
    direct_low=.4*102000/(102000+980)
    assert direct_low>.3
    result=dict(revision='A19-LDO-ENABLE-STUDY', status='STEADY_STATE_LOGIC_CHECK',
                netlist_sha256=hashlib.sha256((OUT/'recording-nets.csv').read_bytes()).hexdigest(),
                shared_IO_rail_required_V=[vmin,vmax],
                GPIO_to_U25=dict(high_margin_V=gpio_high_margin,low_margin_V=gpio_low_margin,
                  max_input_load_A=vmax/98000+.5e-6),
                U25_to_EN=dict(allocated_total_load_A=allocated_load,
                  output_test_current_A=20e-6, enable_high_min_V=enable_high,
                  enable_low_max_V=enable_low, high_margin_V=enable_high-1.1, low_margin_V=.3-enable_low),
                rejected_direct_GPIO=dict(low_V_at_CXD5602_limit=direct_low,
                  LDO_low_max_V=.3, reason='GPIO VOL=0.4V at its specified drive condition does not meet EN LOW<=0.3V.'),
                firmware_requirements=[
                  'Configure D8 as push-pull GPIO LOW before asserting AN_PWR; do not use SPI2 or UART0 RTS.',
                  'Keep U11 isolated/U24 shunted and stable IO/5V_SYS supplies during ordinary stop.',
                  'Drive D8 LOW while 5V_AN is still supplied; discharge outputs before AN_PWR LOW.',
                  'Do not float D8 to stop the LDO; its unknown input leakage is not used to prove LOW.',
                  'Verify GPIO transitions at U25 A meet the 200ns/V input transition limit.',
                  'Sleep only after the complete discharge sequence; final delay remains pending.'
                ],
                scope=[
                  'GPIO/logic share the same IO rail, so input thresholds track that rail.',
                  'CXD5602 technical manual gives VOH>=VDD18-0.4 and VOL<=0.4 at 2/4mA.',
                  'AUP126 limits apply from -40 to +85C; CXD5602 qualification is -25 to +85C.',
                  'TPS7A20 EN leakage max250nA is specified with EN/VIN=6V; TPS7A02 max10nA has its own test condition.',
                  'The 8uA budget is an explicit allocation. It does not establish all-voltage smart-pulldown transient loading.',
                  'Normal startup holds AN_PWR off until GPIO LOW and supplies have settled. No arbitrary rail-ramp/fault guarantee.',
                  'Buffer and input resistor do not complete the amplifier/bias/LDO discharge proof.'
                ],sources=[
                  'https://www.sony-semicon.com/files/62/pdf/p-28_CXD5602GG_technical_manual.pdf',
                  'https://www.ti.com/lit/ds/symlink/sn74aup1g126.pdf',
                  'https://www.ti.com/lit/ds/symlink/tps7a20.pdf',
                  'https://www.ti.com/lit/ds/symlink/tps7a02.pdf'])
    (OUT/'reports/enable-budget.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({key:result[key] for key in ('GPIO_to_U25','U25_to_EN','rejected_direct_GPIO')},indent=2))


if __name__=='__main__':main()
