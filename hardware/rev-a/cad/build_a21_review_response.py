"""Make a separate A21 review candidate; leave frozen A20 untouched."""
import csv
import hashlib
import json
import shutil
from pathlib import Path

import build_control_schematics as s

HERE = Path(__file__).resolve().parent
REV = HERE.parent
BASE = HERE / 'pdm-enable-candidate'
OUT = HERE / 'claude-response-candidate'
MP_BASE = HERE / 'pdm-comparison-candidate'
MP_OUT = HERE / 'claude-response-mp34'
FREEZE = REV / 'manufacturing/pdm-enable-candidate/review-freeze.sha256'
CAP_OLD = 'CL10B104KB8NNNC'
CAP_NEW = 'CC0603KRX7R9BB104'
CAP_URL = 'https://jlcpcb.com/partdetail/YAGEO-CC0603KRX7R9BB104/C14663'
RES_OLD = '0603WAF1000T5E'
RES_NEW = '0603WAF3300T5E'
RES_URL = 'https://jlcpcb.com/partdetail/23865-0603WAF3300T5E/C23138'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replace_properties(path, capacitor=True, resistor=False):
    tree = s.parse(path.read_text())
    changed = []
    # Only component instances have MPN fields; the generic library symbols stay intact.
    for item in tree:
        if not isinstance(item, list) or item[0] not in ('symbol', 'footprint'):
            continue
        props = {x[1]: x for x in s.children(item, 'property')}
        if 'Reference' not in props or 'MPN' not in props:
            continue
        ref = props['Reference'][2]
        old = props['MPN'][2]
        if capacitor and old == CAP_OLD:
            props['MPN'][2] = CAP_NEW
            if 'Datasheet' in props:
                props['Datasheet'][2] = CAP_URL
            changed.append(ref)
        if resistor and ref == 'R1' and old == RES_OLD:
            props['MPN'][2] = RES_NEW
            props['Value'][2] = '330'
            if 'Datasheet' in props:
                props['Datasheet'][2] = RES_URL
            changed.append(ref)
    if changed:
        path.write_text(s.dump(tree) + '\n')
    return changed


def replace_bom(path, capacitor=True, resistor=False):
    with path.open(newline='', encoding='utf-8-sig') as file:
        reader = csv.DictReader(file)
        fields = reader.fieldnames
        rows = list(reader)
    changed = []
    for row in rows:
        if capacitor and row['mpn'] == CAP_OLD:
            row.update(mpn=CAP_NEW, source=CAP_URL)
            changed.append((row['board'], row['reference']))
        if resistor and row['board'] == 'A-EM272' and row['reference'] == 'R1':
            assert row['mpn'] == RES_OLD and row['value'] == '100'
            row.update(mpn=RES_NEW, value='330', source=RES_URL)
            changed.append((row['board'], row['reference']))
    with path.open('w', newline='') as file:
        writer = csv.DictWriter(file, fields)
        writer.writeheader()
        writer.writerows(rows)
    return changed


def main():
    root = HERE.parents[2]
    for line in FREEZE.read_text().splitlines():
        expected, relative = line.split('  ', 1)
        assert digest(root / relative) == expected, relative
    assert not OUT.exists() and not MP_OUT.exists()
    ignore = shutil.ignore_patterns('reports', 'BOM-candidate', '*.dsn', '*.ses', '*.lck', '*.kicad_prl')
    shutil.copytree(BASE, OUT, ignore=ignore)
    shutil.copytree(MP_BASE, MP_OUT, ignore=ignore)
    (OUT / 'reports').mkdir()
    (MP_OUT / 'reports').mkdir()
    record = {'revision': 'A21-CLAUDE-RESPONSE', 'parent': 'A20-PDM-ENABLE-STUDY',
              'parent_sha256': {str(p.relative_to(BASE)): digest(p) for p in BASE.rglob('*') if p.is_file()},
              'changes': [], 'order_ready': False}
    record['baseline_sha256'] = record['parent_sha256']
    cap_refs = []
    for name in ('carrier', 'PWR12', 'A-PUI', 'A-CMC', 'A-EM272'):
        for suffix in ('.kicad_sch', '.kicad_pcb'):
            path = OUT / (name + suffix)
            refs = replace_properties(path, resistor=name == 'A-EM272')
            if suffix == '.kicad_pcb':
                cap_refs.extend((name, r) for r in refs)
    # Hierarchical carrier sheets contain the actual component instances.
    for path in OUT.glob('carrier_*.kicad_sch'):
        replace_properties(path)
    for suffix in ('.kicad_sch', '.kicad_pcb'):
        replace_properties(MP_OUT / ('PDM-MP34' + suffix))
    bom_changes = replace_bom(OUT / 'recording-bom.csv', resistor=True)
    mp_changes = replace_bom(MP_OUT / 'recording-bom.csv')
    assert ('A-EM272', 'R1') in bom_changes
    assert mp_changes == [('PDM-MP34', 'CD2')]
    assert set(cap_refs) == set(bom_changes)
    # A20 has no 100 nF substitution on the IM73 board.
    carrier = OUT / 'carrier.kicad_pcb'
    board = s.parse(carrier.read_text())
    keepout = next(z for z in s.children(board, 'zone')
                   if s.child(z, 'name')[1].startswith('E73 antenna and'))
    points = s.children(s.child(s.child(keepout, 'polygon'), 'pts'), 'xy')
    assert sum(p[2] == '-10.8' for p in points) == 2
    for point in points:
        if point[2] == '-10.8':
            point[2] = s.Atom('-14.1')
    for zone in s.children(board, 'zone'):
        for fill in list(s.children(zone, 'filled_polygon')):
            zone.remove(fill)
    carrier.write_text(s.dump(board) + '\n')
    record['changes'] = [
        'F1: A-EM272 R1 100 to 330 ohm, JLC Basic C23138',
        'F10: antenna all-layer copper exclusion extended to board edge y=-14.1 mm',
        'F14: MP34 CD2 MPN corrected to actual JLC C14663 part',
        'F15: Samsung 100 nF replaced by Yageo C14663 Basic where used',
    ]
    (OUT/'reports/change-record.json').write_text(json.dumps(record, indent=2)+'\n')
    assert all(digest(BASE / rel) == value for rel, value in record['parent_sha256'].items())
    print(json.dumps({'revision': record['revision'], 'cap_replacements': len(cap_refs),
                      'MP34_replacements': len(mp_changes), 'A20_unchanged': True}, indent=2))


if __name__ == '__main__':
    main()
