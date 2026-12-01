"""Export A20's seven selected prototype boards, with manufacturing HOLD.

The checked MP34 microphone comparison remains a separate, unapproved board.
No JLC placement, electrical shutdown or order approval is implied.
"""
import json
import shutil
import zipfile
from pathlib import Path

import export_quote_package as old


HERE = Path(__file__).resolve().parent
BASE = HERE / 'pdm-enable-candidate'
MP34 = HERE / 'pdm-comparison-candidate'
OUT = HERE.parent / 'manufacturing/pdm-enable-candidate'
BOARDS = dict(old.BOARDS, carrier=(100, 94, 4), **{'PDM-MP34': (18, 18, 2)})


def main():
    checks = json.loads((BASE / 'reports/candidate-checks.json').read_text())
    copper = json.loads((BASE / 'reports/public-copper-checks.json').read_text())
    assembly = json.loads((BASE / 'reports/assembly-delta.json').read_text())
    mp = json.loads((MP34 / 'reports/mp34-checks.json').read_text())
    assert checks['native_all_clear'] and checks['dfm_all_clear'] and checks['A19_unchanged']
    assert copper['all_connected'] and mp['native_checks'] == 'PASS'
    manifest = dict(revision='A20-PDM-ENABLE-STUDY', status='PROTOTYPE_SELECTED_FOR_CLAUDE_REVIEW',
                    design_adopted=True, order_ready=False, hardware_tested=False,
                    boards={}, source_sha256={}, output_sha256={})
    for name, (width, height, layers) in BOARDS.items():
        src = MP34 if name == 'PDM-MP34' else BASE
        pcb = src / (name + '.kicad_pcb')
        if name == 'PDM-MP34':
            for rel, digest in mp['sha256'].items():
                assert old.digest(src / rel) == digest, rel
        else:
            assert old.digest(pcb) == checks['boards'][name]['pcb_sha256']
            assert old.digest(pcb) == copper['boards'][name]['pcb_sha256']
        erc = json.loads((src / 'reports' / (name + '-erc.json')).read_text())
        drc = json.loads((src / 'reports' / (name + '-drc.json')).read_text())
        assert all(not sheet['violations'] for sheet in erc['sheets'])
        assert not drc.get('ignored_checks')
        assert not any(drc[k] for k in ('violations', 'unconnected_items', 'schematic_parity'))
        bom = src / 'BOM-candidate' / (name + '-BOM.csv')
        cpl = src / 'BOM-candidate' / (name + ('-CPL-UNCONFIRMED.csv' if name == 'PDM-MP34' else '-CPL.csv'))
        if name != 'PDM-MP34':
            assert old.digest(bom) == assembly['boards'][name]['BOM_sha256']
            assert old.digest(cpl) == assembly['boards'][name]['CPL_sha256']
        parts = old.read(bom)
        positions = old.read(cpl)
        refs = [ref for part in parts for ref in part['Designator'].split(',')]
        assert len(refs) == len(set(refs)) == len(positions)
        assert set(refs) == {row['Designator'] for row in positions}
        assert all(part['LCSC Part #'] for part in parts)
        dest = OUT / name
        dest.mkdir(parents=True, exist_ok=True)
        shutil.copy2(bom, dest / 'BOM.csv')
        shutil.copy2(cpl, dest / 'CPL-REVIEW.csv')
        gerber = dest / 'gerber'
        gerber.mkdir(exist_ok=True)
        layers_arg = ('F.Cu,' + ('In1.Cu,In2.Cu,' if layers == 4 else '')
                      + 'B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts')
        old.run('pcb', 'export', 'gerbers', '--layers', layers_arg,
                '--use-drill-file-origin', '--subtract-soldermask', '-o', gerber, pcb)
        old.run('pcb', 'export', 'drill', '--drill-origin', 'plot', '--excellon-separate-th',
                '--generate-report', '--report-path', dest / 'drill-report.txt', '-o', gerber, pcb)
        old.run('pcb', 'export', 'gerbers', '--layers', 'F.Paste',
                '--use-drill-file-origin', '-o', dest / 'stencil', pcb)
        old.run('sch', 'export', 'pdf', '--no-background-color', '-o', dest / 'schematic.pdf',
                src / (name + '.kicad_sch'))
        old.run('pcb', 'export', 'svg', '--layers', 'Edge.Cuts,F.Fab', '--mode-single',
                '--black-and-white', '--fit-page-to-board', '--exclude-drawing-sheet',
                '-o', dest / 'top.svg', pcb)
        package = dest / (name + '_A20_REVIEW_Gerber.zip')
        with zipfile.ZipFile(package, 'w', zipfile.ZIP_DEFLATED) as archive:
            for file in sorted(gerber.iterdir()):
                archive.write(file, file.name)
        with zipfile.ZipFile(package) as archive:
            assert archive.testzip() is None
        manifest['boards'][name] = dict(size_mm=[width, height], layers=layers,
                                        placements=len(refs), pcb_sha256=old.digest(pcb),
                                        CPL_factory_approved=False,
                                        source_directory=str(src.relative_to(HERE.parent)))
        for file in src.rglob('*'):
            if file.is_file() and (file.suffix in ('.kicad_pcb', '.kicad_sch', '.kicad_pro', '.kicad_mod', '.kicad_sym', '.csv', '.json')
                                   or file.name in ('fp-lib-table', 'sym-lib-table')):
                manifest['source_sha256'][str(file.relative_to(HERE.parent))] = old.digest(file)
        for file in dest.rglob('*'):
            if file.is_file():
                manifest['output_sha256'][str(file.relative_to(OUT))] = old.digest(file)
    (OUT / 'review-manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({'boards': {name: value['placements'] for name, value in manifest['boards'].items()},
                      'status': manifest['status'], 'order_ready': False}, indent=2))


if __name__ == '__main__':
    main()
