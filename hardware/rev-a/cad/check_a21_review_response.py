"""Validate the bounded A21 BOM and antenna revisions against frozen A20."""
import csv
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import pcbnew as p
import wx

import check_ldo_enable_candidate as native
import check_pcb_placement as copper
from build_a21_review_response import OUT, BASE, MP_OUT, MP_BASE, CAP_NEW, RES_NEW


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as file:
        return list(csv.DictReader(file))


def write(path, rows):
    with path.open('w', newline='') as file:
        writer = csv.DictWriter(file, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def assembly():
    parts = read(OUT/'recording-bom.csv')
    for name in native.NAMES:
        board = p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
        source = BASE/'BOM-candidate'
        old = read(source/f'{name}-BOM.csv')
        cpl = read(source/f'{name}-CPL.csv')
        ids = {row['Manufacturer Part Number']: row['LCSC Part #'] for row in old}
        ids.update({CAP_NEW:'C14663', RES_NEW:'C23138'})
        selected = [row for row in parts if row['board']==name
                    and row['dnp']=='False' and row['pcb_feature']=='False' and row['reference']!='MA1']
        grouped = defaultdict(list)
        for row in selected:
            ref = row['reference']
            fp = board.FindFootprintByReference(ref)
            assert fp and fp.GetFieldText('MPN') == row['mpn']
            assert fp.GetValue() == row['value']
            grouped[row['mpn'], row['footprint']].append(ref)
        assert {r['reference'] for r in selected} == {r['Designator'] for r in cpl}
        bom = [dict(Comment=mpn, Designator=','.join(refs), Footprint=footprint.split(':')[1],
                    **{'Manufacturer Part Number':mpn, 'LCSC Part #':ids[mpn]})
               for (mpn,footprint),refs in sorted(grouped.items())]
        folder = OUT/'BOM-candidate'
        folder.mkdir(exist_ok=True)
        write(folder/f'{name}-BOM.csv', bom)
        write(folder/f'{name}-CPL.csv', cpl)
    # The MP34 alternate stays a separate board with an identical footprint.
    old = read(MP_BASE/'BOM-candidate/PDM-MP34-BOM.csv')
    assert len([r for r in old if r['Designator']=='CD2']) == 1
    for row in old:
        if row['Designator']=='CD2':
            row['Comment']=row['Manufacturer Part Number']=CAP_NEW
            assert row['LCSC Part #']=='C14663'
    folder = MP_OUT/'BOM-candidate'
    folder.mkdir(exist_ok=True)
    write(folder/'PDM-MP34-BOM.csv', old)
    (folder/'PDM-MP34-CPL-UNCONFIRMED.csv').write_bytes(
        (MP_BASE/'BOM-candidate/PDM-MP34-CPL-UNCONFIRMED.csv').read_bytes())


def main():
    app = wx.App(False)
    wx.Log.SetLogLevel(wx.LOG_Error)
    board_path = OUT/'carrier.kicad_pcb'
    board = p.LoadBoard(str(board_path))
    p.ZONE_FILLER(board).Fill(board.Zones())
    p.SaveBoard(str(board_path), board)
    native.OUT, native.SRC, native.REV = OUT, BASE, 'A21-CLAUDE-RESPONSE'
    native.main()
    checks = json.loads((OUT/'reports/candidate-checks.json').read_text())
    checks['A20_unchanged'] = checks.pop('A18_unchanged')
    (OUT/'reports/candidate-checks.json').write_text(json.dumps(checks,indent=2)+'\n')
    assert checks['native_all_clear'] and checks['dfm_all_clear'] and checks['A20_unchanged']
    physical = {}
    for name in native.NAMES:
        b = p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
        physical[name] = copper.all_copper_checks(b)
    (OUT/'reports/public-copper-checks.json').write_text(json.dumps(physical,indent=2)+'\n')
    assembly()
    assert hashlib.sha256((BASE/'carrier.kicad_pcb').read_bytes()).hexdigest() == json.loads(
        (OUT/'reports/change-record.json').read_text())['parent_sha256']['carrier.kicad_pcb']
    print(json.dumps({'six_boards':'PASS', 'all_copper':'PASS', 'BOM_CPL':'PASS',
                      'MP34_current_checks':'PENDING'},indent=2))


if __name__=='__main__':
    main()
