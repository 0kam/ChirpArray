"""Check the saved pin table and stable-state microphone fault/re-arm sequence.

The timing/power ramp behavior must be measured; this is not SPICE.
"""
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def simulate(events, initial_q):
    q, last_req = initial_q, 1
    out = []
    for pg, req in events:
        # U21 buffers PG to CLR; U22 turns request falling into a clock rising.
        if not pg:
            q = 0
        elif last_req == 1 and req == 0:
            q = 1  # D and PRE_N are held at 1V8_IO.
        isolated = bool(req or not q)
        out.append((pg, req, q, isolated))
        last_req = req
    return out


def main():
    with (HERE/'recording-nets.csv').open(encoding='utf-8-sig',newline='') as f:
        pins={(r['board'],r['reference'],r['pin']):r['net'] for r in csv.DictReader(f)}
    expected={
        ('U20','1'):'MIC_ARM_CLK',('U20','2'):'1V8_IO',('U20','4'):'GND',
        ('U20','5'):'MIC_POWER_ARMED',('U20','6'):'MIC_INPUT_OK',
        ('U20','7'):'1V8_IO',('U20','8'):'1V8_IO',
        ('U21','2'):'INPUT_OK',('U21','3'):'GND',('U21','4'):'MIC_INPUT_OK',('U21','5'):'1V8_IO',
        ('U22','2'):'MIC_PATH_EN_N',('U22','3'):'GND',('U22','4'):'MIC_ARM_CLK',('U22','5'):'1V8_IO',
        ('U19','1'):'1V8_IO',('U19','3'):'MIC_PATH_EN_N',('U19','4'):'MIC_SWITCH_EN_N',
        ('U19','6'):'MIC_POWER_ARMED',('U11','15'):'MIC_SWITCH_EN_N',
    }
    for (ref,pin),net in expected.items():assert pins['carrier',ref,pin]==net,(ref,pin,net)
    events=[(1,1),(1,0),(0,0),(1,0),(1,1),(1,0),(1,1)]
    for initial in (0,1):
        trace=simulate(events,initial)
        assert [s[3] for s in trace]==[True,False,True,True,True,False,True]
    # No re-arm if the request falls while the fault is still asserted.
    assert all(s[3] for s in simulate([(0,1),(0,0),(1,0)],1))
    # Returning supply alone must not release isolation, even over repeated events.
    assert all(s[3] for s in simulate([(0,0)]+[(1,0)]*10,1))
    report={'status':'STATIC_PIN_AND_LOGIC_CHECK_PASSED','columns':['INPUT_OK','MCU_request_N','armed_Q','isolated'],
            'trace':trace,'startup_Q_0_and_1_checked':True,
            'scope':'Stable logic states only. Clock/clear timing, glitches, power ramp, partial power and hold-up untested.'}
    (HERE/'reports/mic-recovery-check.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
