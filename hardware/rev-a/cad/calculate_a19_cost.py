"""Count the actual A19 assembly delta; no supplier quote is inferred."""
import hashlib
import json

from build_ldo_enable_candidate import OUT, SRC, DAUGHTERS
from build_input_review_candidate import read


def parts(folder, name):
    return {ref:row for row in read(folder/'BOM-candidate'/(name+'-BOM.csv'))
            for ref in row['Designator'].split(',')}


def main():
    report=dict(revision='A19-LDO-ENABLE-STUDY', quote_updated=False, boards={})
    for board in ('carrier','PWR12','PDM-mic',*DAUGHTERS):
        before=parts(SRC,board); after=parts(OUT,board)
        added=sorted(set(after)-set(before)); removed=sorted(set(before)-set(after))
        assert not removed
        for ref in before:
            assert (before[ref]['Manufacturer Part Number'],before[ref]['LCSC Part #']) == (
                after[ref]['Manufacturer Part Number'],after[ref]['LCSC Part #'])
        expected=['C32','R26','R27','U25'] if board=='carrier' else ['C3','R8','UA3'] if board=='A-EM272' else ['R8','R9'] if board in DAUGHTERS else []
        assert added==expected,(board,added)
        old_ids={r['LCSC Part #'] for r in before.values()}
        new_ids={r['LCSC Part #'] for r in after.values()}-old_ids
        expected_new_ids = ({'C21190', parts(SRC,'carrier')['U9']['LCSC Part #']}
                            if board=='A-EM272' else {'C21190'} if board in DAUGHTERS else set())
        assert new_ids == expected_new_ids, (board,new_ids,expected_new_ids)
        report['boards'][board]=dict(placements_before=len(before),placements_after=len(after),
            added={ref:{k:after[ref][k] for k in ('Manufacturer Part Number','LCSC Part #')} for ref in added},
            new_per_board_LCSC_ids=sorted(new_ids), added_SMT_joints=11 if board=='carrier' else 10 if board=='A-EM272' else 4 if board in DAUGHTERS else 0,
            BOM_sha256=hashlib.sha256((OUT/'BOM-candidate'/(board+'-BOM.csv')).read_bytes()).hexdigest())
    report['scope']=[
        'The main board reuses four existing BOM SKUs, including U8/U25=AUP126. No new main-board part type.',
        'Each analog daughter adds C21190 (R8); PUI/CMC also reuse their own 10k C25804 (R9). EM272 reuses main-board TPS22918 and existing 1uF capacitor SKU. Basic classification is from existing project data; live stock is not refreshed here.',
        'Extra component units still cost money. Loss allowances, MOQ, assembly fees, shipping/tax and FX require a new quote.',
        'MP34 remains an unchanged separate comparison job and is not absorbed into these six board deltas.',
        'Local CPLs include new raw rotations and do not constitute JLC placement approval.'
    ]
    (OUT/'reports/cost-delta.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({n:{k:r[k] for k in ('placements_before','placements_after','added_SMT_joints')}
                      for n,r in report['boards'].items()},indent=2))


if __name__=='__main__':main()
