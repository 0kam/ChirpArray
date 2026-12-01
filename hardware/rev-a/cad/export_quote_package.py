"""Export native KiCad files for quotation, never authorize fabrication.

Run after check_control_cad.py and check_pcb_placement.py. Every board is
DRC-checked again before export. Uses only the standard library and KiCad CLI.
"""
import csv
import hashlib
import json
import subprocess
import tempfile
import zipfile
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / 'manufacturing' / 'quote'
CLI = Path('/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli')
BOARDS = {'carrier': (90, 80, 4), 'PWR12': (50, 38, 4), 'PDM-mic': (18, 18, 2),
          'A-PUI': (32, 24, 2), 'A-CMC': (32, 24, 2), 'A-EM272': (32, 24, 2)}
# Estimating assumptions only; these are not approved order quantities.
QUOTE_QUANTITIES = {board: 40 if board == 'PDM-mic' else 5 for board in BOARDS}
# Supplier registrations are candidate IDs, not stock or assembly approvals.
PART_IDS = {'MDBT42Q-512KV2': 'C2828282', 'DF40HC(3.0)-100DS-0.4V(51)': 'C424649', 'BM04B-GHS-TBT(LF)(SN)': 'C161692', 'BM06B-GHS-TBT(LF)(SN)': 'C189892', 'LT8606EMSE#PBF': 'C580294', 'TPS62932DRLR': 'C3032935', 'TPS62840DLCR': 'C2071859', 'LM66100DCKR': 'C2869734', 'RV-3028-C7-32.768KHZ-1PPM-TA-QA': 'C3304278', 'CL32B226KAJNNNE': 'C309062', '3522330RFT': 'C4041241', 'STPS3L40UF': 'C167446', 'TPS3808EG01DBVRQ1': 'C33829012', 'SN74AUP1G74DCUR': 'C140267', 'SN74AUP1G97DCKR': 'C2682139', 'SN74AUP1G17DBVR': 'C183012', 'SN74AUP1G14DBVR': 'C2682131', 'IM73D122V01XTMA1': 'C5563886', 'AC0603FR-0733KL': 'C138282', 'CC0603CRNPO9BN9R1': 'C513588', 'CC1210MKX7R6BB476': 'C5185456', 'SMBJ16A': 'C151254', 'RT0603BRD071ML': 'C326730', 'RT0603BRE07909KL': 'C3014193', 'FXL0530-100-M':'C177248', 'VLS3015CX-6R8M-1':'C3222329'}


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def write(path, fields, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def run(*args):
    subprocess.run([str(CLI), *map(str, args)], check=True, capture_output=True)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_assembly(board, pcb):
    folder = OUT.parent / 'assembly'
    folder.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='chirparray-assembly-') as temp:
        source = pcb
        if board == 'PWR12':
            # Move only a drawing label away from the TVS symbol, in a temporary copy.
            original = pcb.read_text()
            start = original.rfind('\n\t(footprint ', 0, original.index('(property "Reference" "D101"'))
            end = original.index('\n\t(footprint ', start + 1)
            footprint = original[start:end]
            old = '(fp_text user "${REFERENCE}"\n\t\t\t(at 0 0 0)'
            assert footprint.count(old) == 1
            source = Path(temp) / pcb.name
            source.write_text(original[:start] + footprint.replace(old, old.replace('0 0 0', '1.8 3.1 0')) + original[end:])
        for fmt in ('svg', 'pdf'):
            options = (['--fit-page-to-board', '--exclude-drawing-sheet'] if fmt == 'svg'
                       else ['--scale', '0', '--exclude-value', '--no-property-popups'])
            run('pcb', 'export', fmt, '--layers', 'Edge.Cuts,F.Fab', '--mode-single',
                '--black-and-white', *options, '-o', folder / (board + '-top.' + fmt), source)


def update_procurement(bom):
    path = OUT.parent / 'procurement-review.csv'
    previous = {r['mpn']: r for r in read(path)} if path.exists() else {}
    grouped = defaultdict(list)
    for part in bom:
        if part['dnp'] == 'False' and part['pcb_feature'] == 'False':
            grouped[part['mpn']].append(part)
    rows = []
    for mpn, parts in sorted(grouped.items()):
        row = dict(previous.get(mpn, {}))
        row.update(mpn=mpn,
                   references=';'.join(p['board'] + ':' + p['reference'] for p in parts),
                   quantity_without_attrition=sum(QUOTE_QUANTITIES[p['board']] for p in parts),
                   source=parts[0]['source'])
        row.setdefault('candidate_supplier_code', '')
        row.setdefault('registration_url', '')
        row.setdefault('status', 'STOCK_PRICE_AND_ASSEMBLY_PENDING')
        rows.append(row)
    write(path, ['mpn', 'references', 'quantity_without_attrition', 'candidate_supplier_code',
                 'registration_url', 'status', 'source'], rows)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    bom = read(HERE / 'recording-bom.csv')
    positions = {(r['board'], r['reference']): r for r in read(HERE / 'placement.csv')}
    checks = json.loads((HERE / 'reports/routing-checks.json').read_text())
    assert checks['total_unconnected_items'] == 0
    manifest = {'status': 'QUOTE_ONLY_NOT_RELEASED', 'order_placed': False,
                'design_revision': 'A-routing-11-RTC-QA',
                'kicad_version': subprocess.check_output([str(CLI), 'version'], text=True).strip(),
                'origin': 'lower-left board corner; mm; +X right, +Y up; top-view CCW rotation',
                'limitations': ['Supplier stock and pricing not confirmed', 'JLC rotation preview pending',
                                'Panel/rails/stencil/profile acceptance pending',
                                'Analog power-off/temperature qualification pending',
                                'Input guard, recovery latch and reserve bank routed; transient, leakage and clamp qualification pending',
                                'Hardware and recording synchronization not tested'], 'boards': {}}
    for board, (width, height, layers) in BOARDS.items():
        folder = OUT / board
        gerbers = folder / 'gerber'
        gerbers.mkdir(parents=True, exist_ok=True)
        pcb = HERE / (board + '.kicad_pcb')
        report = folder / 'drc.json'
        run('pcb', 'drc', '--schematic-parity', '--severity-all', '--format', 'json', '-o', report, pcb)
        d = json.loads(report.read_text())
        assert not any(d[k] for k in ('violations', 'unconnected_items', 'schematic_parity')), board
        layer_list = 'F.Cu,' + ('In1.Cu,In2.Cu,' if layers == 4 else '')
        layer_list += 'B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts'
        run('pcb', 'export', 'gerbers', '--layers', layer_list, '--use-drill-file-origin',
            '--subtract-soldermask', '-o', gerbers, pcb)
        run('pcb', 'export', 'drill', '--drill-origin', 'plot', '--excellon-separate-th',
            '--generate-report', '--report-path', folder / 'drill-report.txt', '-o', gerbers, pcb)
        # Paste is supplied separately and must not be mistaken for PCB copper.
        run('pcb', 'export', 'gerbers', '--layers', 'F.Paste', '--use-drill-file-origin',
            '-o', folder / 'stencil', pcb)
        native = folder / 'positions-kicad.csv'
        run('pcb', 'export', 'pos', '--format', 'csv', '--units', 'mm', '--side', 'front',
            '--use-drill-file-origin', '--smd-only', '--exclude-dnp', '-o', native, pcb)
        rows = read(native)
        selected = {r['Ref'] for r in rows}
        assert len(selected) == len(rows)
        parts = {r['reference']: r for r in bom if r['board'] == board}
        cpl = []
        for r in rows:
            part = parts[r['Ref']]
            assert part['dnp'] == 'False' and part['pcb_feature'] == 'False'
            p = positions[board, r['Ref']]
            assert abs(float(r['PosX']) - float(p['x_mm'])) < 0.00001
            assert abs(float(r['PosY']) - (height-float(p['y_mm']))) < 0.00001
            assert abs((float(r['Rot']) - float(p['rotation_deg']) + 180) % 360 - 180) < 0.00001
            assert r['Side'] == 'top'
            cpl.append({'Designator': r['Ref'], 'Mid X': r['PosX'], 'Mid Y': r['PosY'],
                        'Layer': 'Top', 'Rotation': r['Rot']})
        write(folder / 'CPL.csv', ['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'], cpl)
        groups = defaultdict(list)
        for ref in selected:
            r = parts[ref]
            groups[r['mpn'], r['value'], r['footprint']].append(ref)
        # JLC's importer matches Comment, ignoring the separate MPN column.
        rows = [{'Comment': mpn, 'Designator': ','.join(sorted(refs)), 'Footprint': fp.split(':')[1],
                 'Manufacturer Part Number': mpn, 'LCSC Part #': PART_IDS.get(mpn, '')}
                for (mpn, value, fp), refs in sorted(groups.items())]
        write(folder / 'BOM.csv', ['Comment', 'Designator', 'Footprint', 'Manufacturer Part Number', 'LCSC Part #'], rows)
        omitted = []
        for ref, r in parts.items():
            if ref not in selected:
                reason = ('DNP' if r['dnp']=='True' else 'PCB_FEATURE' if r['pcb_feature']=='True'
                          else 'OFF_BOARD_CAPSULE_MANUAL' if ref=='MA1' else 'THROUGH_HOLE_MANUAL')
                omitted.append({'Designator': ref, 'Value': r['value'], 'MPN': r['mpn'], 'Reason': reason})
        write(folder / 'manual-and-omitted.csv', ['Designator', 'Value', 'MPN', 'Reason'], omitted)
        zip_path = OUT / (board + '_QUOTE_ONLY.zip')
        with zipfile.ZipFile(zip_path, 'w', zipfile.ZIP_DEFLATED) as z:
            for f in sorted(gerbers.iterdir()):
                if f.is_file():z.write(f, f.name)
        manifest['boards'][board] = {'size_mm': [width, height], 'layers': layers,
                                     'pcb_sha256': digest(pcb), 'zip_sha256': digest(zip_path),
                                     'SMT_placements': len(selected), 'SMT_unique_parts': len(groups),
                                     'omitted_refs': sorted(set(parts)-selected), 'DRC': 'all zero',
                                     'bom_sha256': digest(folder/'BOM.csv'), 'cpl_sha256': digest(folder/'CPL.csv')}
        export_assembly(board, pcb)
        print(board, len(selected), 'SMT placements,', len(groups), 'parts')
    # DRC constraints live in project/rule files, not only in the PCB.
    sources = [p for pattern in ('*.kicad_sch', '*.kicad_pro', '*.kicad_dru') for p in HERE.glob(pattern)]
    manifest['sources'] = {str(p.relative_to(HERE)): digest(p) for p in sorted(sources)}
    manifest['sources']['recording-bom.csv'] = digest(HERE/'recording-bom.csv')
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    update_procurement(bom)


if __name__ == '__main__':
    main()
