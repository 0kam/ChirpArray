"""Prepare an upload bundle without modifying the frozen A21 review package."""
import json
import math
import shutil
from pathlib import Path

import export_quote_package as export

REV = Path(__file__).resolve().parent.parent
SOURCE = REV / 'manufacturing/claude-response-candidate'
OUT = REV / 'manufacturing/a21-order'
QUANTITIES = {'carrier': 5, 'PWR12': 5, 'PDM-mic': 50,
              'A-PUI': 5, 'A-CMC': 5, 'A-EM272': 5, 'PDM-MP34': 10}


def main():
    assert not OUT.exists(), 'Do not overwrite an online-reviewed order bundle.'
    root = REV.parents[1]
    for line in (SOURCE / 'review-freeze.sha256').read_text().splitlines():
        digest, rel = line.split('  ', 1)
        assert export.digest(root / rel) == digest, rel
    manifest = json.loads((SOURCE / 'review-manifest.json').read_text())
    corrections = json.loads((REV / 'manufacturing/public-order-candidate/jlc-placement-corrections.json').read_text())['parts']
    # Observed in the A21 JLC preview on 2026-09-25; factory placement approval remains required.
    corrections.update({'SN74AXC4T245PWR': {'rotation_ccw': 270},
                        'MP34DT06JTR': {'rotation_ccw': 90}})
    result = dict(revision='A21-CLAUDE-RESPONSE', order_ready=False, order_placed=False,
                  intended_country='Japan', intended_postal_code='3058506', quote_currency='JPY',
                  boards={}, source_freeze_sha256=export.digest(SOURCE / 'review-freeze.sha256'))
    delta = []
    for name, quantity in QUANTITIES.items():
        source = SOURCE / name
        dest = OUT / name
        dest.mkdir(parents=True)
        for file in ('BOM.csv', f'{name}_A21_REVIEW_Gerber.zip', 'schematic.pdf', 'top.svg'):
            shutil.copy2(source / file, dest / file)
        board = manifest['boards'][name]
        pcb = REV / board['source_directory'] / (name + '.kicad_pcb')
        raw_path = dest / 'positions-kicad.csv'
        export.run('pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'front',
                   '--use-drill-file-origin', '--exclude-dnp', '-o', raw_path, pcb)
        raw = {r['Ref']: r for r in export.read(raw_path)}
        previous = {r['Designator']: r for r in export.read(source / 'CPL-REVIEW.csv')}
        bom = export.read(dest / 'BOM.csv')
        parts = {ref: r['Manufacturer Part Number'] for r in bom for ref in r['Designator'].split(',')}
        assert set(parts) == set(previous) and set(parts) <= set(raw)
        rows = []
        for ref, mpn in sorted(parts.items()):
            position = raw[ref]
            assert position['Side'] == 'top'
            correction = corrections.get(mpn, {})
            angle = float(position['Rot'])
            a = math.radians(angle)
            dx, dy = correction.get('local_x_mm', 0), correction.get('local_y_mm', 0)
            row = {'Designator': ref,
                   'Mid X': f"{float(position['PosX']) + dx*math.cos(a) + dy*math.sin(a):.6f}",
                   'Mid Y': f"{float(position['PosY']) + dx*math.sin(a) - dy*math.cos(a):.6f}",
                   'Layer': 'Top', 'Rotation': f"{(angle + correction.get('rotation_ccw', 0)) % 360:.6f}"}
            rows.append(row)
            if any(abs(float(row[k]) - float(previous[ref][k])) > 1e-5 for k in ('Mid X', 'Mid Y', 'Rotation')):
                delta.append(dict(board=name, reference=ref, mpn=mpn, before=previous[ref], after=row,
                                  basis='Prior JLC model correction; current preview still required'))
        export.write(dest / 'CPL.csv', list(rows[0]), rows)
        result['boards'][name] = dict(quantity=quantity, size_mm=board['size_mm'], layers=board['layers'],
            placements_per_board=len(parts), bom_rows=len(bom), pcba='Standard' if name=='PDM-MP34' else 'Economic',
            side='Top', thickness_mm=1.6, finish='ENIG', color='Green',
            min_via_drill_mm=.25 if name in ('carrier','PWR12') else .30,
            online_project_url=None, stock_matched=False, placement_checked=False,
            sha256={p.name:export.digest(p) for p in dest.iterdir() if p.is_file()})
    (OUT / 'order-status.json').write_text(json.dumps(result, indent=2)+'\n')
    (OUT / 'placement-prefill-delta.json').write_text(json.dumps(delta, indent=2)+'\n')
    print(json.dumps({'boards':len(result['boards']), 'CPL_prefill_changes':delta}, indent=2))


if __name__ == '__main__':
    main()
