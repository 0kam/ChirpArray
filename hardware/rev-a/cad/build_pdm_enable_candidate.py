"""Create A20 from the frozen A19 design; buffer the PDM LDO enable.

Reuses the existing AUP126, capacitor, symbol and footprint helpers. Neither
the analog path nor the clock/data paths are changed. Run with Python 3.
"""
import copy
import hashlib
import json
import shutil

import build_ldo_enable_candidate as b

SRC = b.OUT
OUT = b.HERE / 'pdm-enable-candidate'
REV = 'A20-PDM-ENABLE'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    assert not OUT.exists(), 'Refusing to overwrite A20.'
    baseline = {str(p.relative_to(SRC)): digest(p) for p in SRC.rglob('*') if p.is_file()}
    shutil.copytree(SRC, OUT, ignore=shutil.ignore_patterns(
        'reports', 'BOM-candidate', 'README.md', '*.dsn', '*.ses', '*.lck', '*.kicad_prl'))
    (OUT / 'reports').mkdir()
    b.OUT = OUT
    b.REV = REV
    s = b.s
    s.init_symbols()
    page = 'carrier_mic_mode'
    bom = b.read(OUT / 'recording-bom.csv')
    nets = b.read(OUT / 'recording-nets.csv')
    source = s.parse((SRC / 'carrier_mic_mode.kicad_sch').read_text())
    symbol = copy.deepcopy(next(n for n in s.children(s.child(source, 'lib_symbols'), 'symbol')
                                if n[1] == 'ChirpArray:AUP126'))
    s.SYMS['AUP126'] = symbol
    previous = next(r for r in bom if r['board'] == 'carrier' and r['reference'] == 'U25')
    s.add_part('carrier', 'U26', 'AUP126', previous['value'], previous['mpn'],
               previous['footprint'], 70, 245, source=previous['source'])
    s.PARTS['carrier', 'U26'].update(sheet=page, dnp=False, pcb_feature=False)
    s.connect('carrier', 'U26', {1:'1V8_IO', 2:'PDM_PWR_REQ', 3:'GND', 4:'PDM_PWR', 5:'1V8_IO'})
    s.passive('carrier', 'C33', '100nF', '1V8_IO', 'GND', 155, 245)
    s.PARTS['carrier', 'C33'].update(sheet=page, dnp=False, pcb_feature=False)
    pull = next(r for r in bom if r['board'] == 'carrier' and r['reference'] == 'R20')
    s.passive('carrier', 'R28', '120k', 'PDM_PWR', 'GND', 205, 245,
              mpn=pull['mpn'], source=pull['source'])
    s.PARTS['carrier', 'R28'].update(sheet=page, dnp=False, pcb_feature=False)
    for sheet, ref, pin in [('carrier_spresense', 'J1', '27'), (page, 'R16', '1')]:
        path = OUT / (sheet + '.kicad_sch')
        tree = s.parse(path.read_text())
        b.change_label(tree, 'carrier', ref, pin, 'PDM_PWR', 'PDM_PWR_REQ')
        if sheet == page:
            assert any(n[1] == 'ChirpArray:AUP126' for n in s.children(s.child(tree, 'lib_symbols'), 'symbol'))
            for newref in ('U26', 'C33', 'R28'):
                tree.append(s.parse(s.symbol_instance('carrier', newref,
                    s.uid('carrier/root') + '/' + s.uid(page + '/sheet'))))
            tree.extend(s.parse('(root ' + s.label_wires('carrier', page, True) + ')')[1:])
        b.save(path, tree)
    for row in nets:
        if (row['board'], row['reference'], row['pin']) in (
                ('carrier', 'J1', '27'), ('carrier', 'R16', '1')):
            assert row['net'] == 'PDM_PWR'
            row['net'] = 'PDM_PWR_REQ'
    for (board, ref), part in s.PARTS.items():
        bom.append({key:part[key] for key in bom[0]})
        nets.extend(dict(board=board, reference=ref, pin=pin, net=net, virtual=False)
                    for pin, net in s.NETS[board, ref].items())
    b.write(OUT / 'recording-bom.csv', bom)
    b.write(OUT / 'recording-nets.csv', nets)
    tree = s.parse((OUT / 'carrier.kicad_pcb').read_text())
    for ref, number in [('J1', '27'), ('R16', '1')]:
        fp = b.instance(tree, 'footprint', ref)
        pad = next(p for p in s.children(fp, 'pad') if p[1] == number)
        assert s.child(pad, 'net')[1] == 'PDM_PWR'
        s.child(pad, 'net')[1] = 'PDM_PWR_REQ'
    removed = []
    for item in list(s.children(tree, 'segment') + s.children(tree, 'via')):
        if s.child(item, 'net')[1] == 'PDM_PWR':
            removed.append(s.child(item, 'uuid')[1])
            tree.remove(item)
    for zone in s.children(tree, 'zone'):
        for poly in list(s.children(zone, 'filled_polygon')):
            zone.remove(poly)
    b.POSITIONS.update({('carrier', 'U26'):(88, 22), ('carrier', 'C33'):(88, 18),
                        ('carrier', 'R28'):(93, 23)})
    for ref in ('U26', 'C33', 'R28'):
        b.append_footprint(tree, 'carrier', ref)
    for text in s.children(tree, 'gr_text'):
        if text[1] == 'carrier / A18 STUDY':
            text[1] = 'carrier / A20 STUDY'
    b.save(OUT / 'carrier.kicad_pcb', tree)
    for path in OUT.glob('carrier*.kicad_sch'):
        tree = s.parse(path.read_text())
        for block in s.children(tree, 'title_block'):
            s.child(block, 'rev')[1] = REV
        b.save(path, tree)
    (OUT / 'placement.csv').unlink(missing_ok=True)
    record = dict(revision=REV, parent='A19-LDO-ENABLE-STUDY', baseline_sha256=baseline,
                  removed_PDM_PWR_tracks=removed, added_parts=['U26', 'C33', 'R28'],
                  routed=False, manufacturing_ready=False, hardware_tested=False)
    (OUT / 'reports/change-record.json').write_text(json.dumps(record, indent=2) + '\n')
    assert all(digest(SRC / path) == value for path, value in baseline.items())
    print(json.dumps({'revision':REV, 'added_parts':3, 'A19_unchanged':True}))


if __name__ == '__main__':
    main()
