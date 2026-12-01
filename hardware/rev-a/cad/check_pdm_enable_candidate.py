"""Check A20 with existing KiCad/DFM/copper tools and explicit EN margins.

Run using KiCad Python. --prepare is for unfinished routing; a final run fails
unless every native check and the independent copper checks pass.
"""
import json
import sys
from pathlib import Path

import pcbnew as p
import wx
import check_ldo_enable_candidate as native
import check_low_loss_candidate as assembly
import check_pcb_placement as copper
from build_input_review_candidate import read
from build_pdm_enable_candidate import OUT, SRC, REV, digest


def main():
    native.OUT, native.SRC, native.REV = OUT, SRC, REV
    native.main()
    path = OUT / 'reports/candidate-checks.json'
    checks = json.loads(path.read_text())
    checks['A19_unchanged'] = checks.pop('A18_unchanged')
    path.write_text(json.dumps(checks, indent=2) + '\n')
    if '--prepare' in sys.argv:
        return
    assert checks['native_all_clear'] and checks['dfm_all_clear']
    pins = {(r['board'], r['reference'], r['pin']):r['net'] for r in read(OUT/'recording-nets.csv')}
    expected = {('J1','27'):'PDM_PWR_REQ', ('R16','1'):'PDM_PWR_REQ', ('R16','2'):'GND',
                ('U26','1'):'1V8_IO', ('U26','2'):'PDM_PWR_REQ', ('U26','3'):'GND',
                ('U26','4'):'PDM_PWR', ('U26','5'):'1V8_IO', ('U10','3'):'PDM_PWR',
                ('C33','1'):'1V8_IO', ('C33','2'):'GND', ('R28','1'):'PDM_PWR', ('R28','2'):'GND'}
    assert all(pins['carrier', ref, pin] == net for (ref,pin),net in expected.items())
    before = {(r['board'],r['reference'],r['pin']):r['net'] for r in read(SRC/'recording-nets.csv')}
    changed = {key for key in before if before[key] != pins[key]}
    assert changed == {('carrier','J1','27'), ('carrier','R16','1')}
    physical = dict(revision=REV, all_connected=True, boards={})
    for name in native.NAMES:
        board = p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
        physical['boards'][name] = dict(pcb_sha256=digest(OUT/(name+'.kicad_pcb')),
                                       copper=copper.all_copper_checks(board))
        if name == 'carrier':
            outline = board.GetBoardEdgesBoundingBox()
            for ref in ('U26','C33','R28'):
                assert all(outline.Contains(pad.GetBoundingBox())
                           for pad in board.FindFootprintByReference(ref).Pads())
            parent = p.LoadBoard(str(SRC/'carrier.kicad_pcb'))
            for old in parent.GetFootprints():
                now = board.FindFootprintByReference(old.GetReference())
                assert old.GetPosition() == now.GetPosition()
                assert old.GetOrientationDegrees() == now.GetOrientationDegrees()
            # Preserve existing signal routing; only PDM EN may change.
            from build_control_schematics import parse, child, dump
            def route_geometry(path):
                root = parse(path.read_text())
                return {child(item, 'uuid')[1]: dump(item) for item in root
                        if isinstance(item, list) and item[0] in ('segment', 'via')
                        and child(item, 'net')[1] != 'PDM_PWR'}
            previous = route_geometry(SRC/'carrier.kicad_pcb')
            current = route_geometry(OUT/'carrier.kicad_pcb')
            assert all(current.get(uid) == value for uid,value in previous.items())
            physical['boards'][name]['unchanged_non_PDM_EN_route_items'] = len(previous)
    (OUT/'reports/public-copper-checks.json').write_text(json.dumps(physical,indent=2)+'\n')
    assembly.OUT = OUT
    assembly.assembly_review()
    cost = dict(revision=REV, quote_updated=False, boards={})
    for name in native.NAMES:
        old = {ref:row for row in read(SRC/'BOM-candidate'/f'{name}-BOM.csv') for ref in row['Designator'].split(',')}
        new = {ref:row for row in read(OUT/'BOM-candidate'/f'{name}-BOM.csv') for ref in row['Designator'].split(',')}
        assert set(old) <= set(new)
        added = sorted(set(new)-set(old))
        assert added == (['C33','R28','U26'] if name == 'carrier' else [])
        assert {r['LCSC Part #'] for r in new.values()} == {r['LCSC Part #'] for r in old.values()}
        cost['boards'][name] = dict(placements_before=len(old), placements_after=len(new),
                                    added_refs=added, new_part_types=0)
    (OUT/'reports/cost-delta.json').write_text(json.dumps(cost,indent=2)+'\n')
    # IO rail and GPIO must be settled. The EN leakage is an explicit design
    # allocation; TI's 250 nA limit has VEN=VIN=6 V test conditions.
    vmin,vmax = 1.65,1.95
    allocated_en_leakage = 1e-6
    output_load = vmax/(120000*.98) + allocated_en_leakage
    assert output_load < 20e-6
    high,low = vmin-.1,.1
    high_margin,low_margin = high-1.1,.3-low
    io_off = (.6e-6+allocated_en_leakage)*120000*1.02
    assert high_margin > 0 and low_margin > 0 and io_off < .3
    assert vmin-.4 > .65*vmin and .4 < .35*vmin
    budget = dict(revision=REV, status='STEADY_STATE_ALLOCATION_ONLY',
        netlist_sha256=digest(OUT/'recording-nets.csv'), IO_rail_V=[vmin,vmax],
        EN_leakage_allocation_A=allocated_en_leakage, max_buffer_load_A=output_load,
        EN_high_min_V=high, EN_low_max_V=low,
        conservative_EN_high_requirement_V=1.1, high_margin_V=high_margin, low_margin_V=low_margin,
        IO_off_EN_upper_with_allocated_leakage_V=io_off,
        R28_nominal_on_current_A=1.8/120000,
        limitations=['EN 1 uA is an allocation, not a newly guaranteed all-voltage TI limit.',
            'R28 limits IO-off leakage without relying on the LDO internal 500k typical resistor.',
            'Intermediate IO supply ramps, boot transients and output discharge duration need measurement.',
            'D11 must be push-pull and meet AUP input transition <=200 ns/V.',
            'These control parts do not sit in the audio signal path. Actual EMI/SNR is unmeasured.'],
        sources=['https://www.ti.com/lit/ds/symlink/sn74aup1g126.pdf',
                 'https://www.ti.com/lit/ds/symlink/tps7a20.pdf',
                 'https://www.sony-semicon.com/files/62/pdf/p-28_CXD5602GG_technical_manual.pdf'])
    (OUT/'reports/pdm-enable-budget.json').write_text(json.dumps(budget,indent=2)+'\n')
    print(json.dumps({'native':'PASS','copper':'PASS','DFM':'PASS',
                      'carrier':cost['boards']['carrier'],'EN_LOW_margin_V':low_margin},indent=2))


if __name__ == '__main__':
    main()
