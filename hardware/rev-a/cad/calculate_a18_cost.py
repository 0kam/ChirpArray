"""Reproducible BOM deltas and a partial fee estimate, never a cart quote."""
import csv
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent
BASE=HERE/'low-loss-candidate'


def read_bom(directory):
    path=directory/'BOM-candidate/carrier-BOM.csv'
    rows=list(csv.DictReader(path.open(encoding='utf-8-sig')))
    return path,{ref:row for row in rows for ref in row['Designator'].split(',')}


def main():
    old_path,old=read_bom(HERE/'input-review-candidate')
    new_path,new=read_bom(BASE)
    refs=sorted(set(old)|set(new))
    changes=[{'reference':ref,'old_MPN':old.get(ref,{}).get('Manufacturer Part Number',''),
              'new_MPN':new.get(ref,{}).get('Manufacturer Part Number',''),
              'old_JLC':old.get(ref,{}).get('LCSC Part #',''),
              'new_JLC':new.get(ref,{}).get('LCSC Part #','')}
             for ref in refs if old.get(ref,{}).get('Manufacturer Part Number')!=new.get(ref,{}).get('Manufacturer Part Number')]
    # Changed-only footprint families have a known number of solder joints.
    joints={'R_0603_1608Metric':2,'C_0603_1608Metric':2,'SOT-23':3,'TSSOP-16_4.4x5mm_P0.65mm':16}
    joint_delta=sum((joints[new[c['reference']]['Footprint']] if c['reference'] in new else 0)
                   -(joints[old[c['reference']]['Footprint']] if c['reference'] in old else 0) for c in changes)
    assert (len(old),len(new),joint_delta)==(136,139,16)
    result={'status':'PARTIAL_COST_IMPACT_NOT_ORDER_QUOTE','checked_date':'2026-09-24',
            'BOM_sha256':{str(p.relative_to(HERE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [old_path,new_path]},
            'placements_before':len(old),'placements_after':len(new),'solder_joint_delta_per_carrier':joint_delta,
            'changes':changes,
            'five_carrier_example':{'quantity':5,'U24_displayed_unit_USD':2.1490,
                'U24_five_units_USD':5*2.149,'U24_one_Extended_feeder_USD':3.07,
                'incremental_SMT_fee_USD':5*joint_delta*.0016,
                'subtotal_U24_feeder_and_incremental_SMT_USD':5*2.149+3.07+5*joint_delta*.0016},
            'excluded':['other component price changes','loss allowance and purchase minima','removed feeder fee credits',
                        'PCB fabrication or DFM price changes','tax, shipping, exchange-rate spread, coupons','MP34 extra board job'],
            'sources':['https://jlcpcb.com/help/article/pcb-assembly-price',
                       'https://jlcpcb.com/partdetail/TexasInstruments-TMUX1112PWR/C2877031']}
    (BASE/'reports/cost-impact.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ['placements_before','placements_after','solder_joint_delta_per_carrier','five_carrier_example']},indent=2))


if __name__=='__main__':main()
