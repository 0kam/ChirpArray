"""Hash the selected A19 review sources and exported deliverables.

Run from any cwd after export_ldo_enable_review.py. The resulting checksum
file uses paths relative to the repository root for `shasum -a 256 -c`.
"""
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
REV = ROOT / 'hardware/rev-a'
DEST = REV / 'manufacturing/ldo-enable-candidate'
CAD = REV / 'cad'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    manifest = json.loads((DEST / 'review-manifest.json').read_text())
    assert manifest['design_adopted'] and not manifest['order_ready']
    for rel, expected in manifest['source_sha256'].items():
        assert digest(REV / rel) == expected, rel
    for rel, expected in manifest['output_sha256'].items():
        assert digest(DEST / rel) == expected, rel
    files = {REV / 'current-goal.md'}
    for folder in (CAD / 'ldo-enable-candidate', CAD / 'pdm-comparison-candidate',
                   CAD / 'low-loss-candidate'):
        files.update(path for path in folder.rglob('*') if path.is_file() and
                     (path.suffix in ('.kicad_pcb', '.kicad_sch', '.kicad_mod', '.kicad_sym', '.csv', '.json', '.md')
                      or path.name in ('fp-lib-table', 'sym-lib-table')))
    files.update(path for path in DEST.rglob('*') if path.is_file() and
                 path.name not in ('review-freeze.sha256', 'review-manifest-WIP.json'))
    for folder in (REV / 'manufacturing/low-loss-candidate',
                   REV / 'manufacturing/cost-dfm-candidate'):
        files.update(path for path in folder.rglob('*.md') if path.is_file())
    files.add(CAD / 'low-loss-input-study.md')
    files.update(CAD / name for name in (
        'build_ldo_enable_candidate.py', 'add_a19_enable_buffer.py',
        'add_a19_bias_bleed.py', 'remove_a19_em_bleed.py',
        'add_a19_em_bias_switch.py', 'import_a19_routes.py',
        'check_ldo_enable_candidate.py', 'calculate_a19_input.py',
        'calculate_a19_enable.py', 'calculate_a19_bias_discharge.py',
        'calculate_a19_stop_sequence.py', 'calculate_a19_cost.py',
        'export_ldo_enable_review.py', 'freeze_a19_review.py'))
    assert all(path.is_file() for path in files)
    lines = [f'{digest(path)}  {path.relative_to(ROOT)}' for path in sorted(files)]
    (DEST / 'review-freeze.sha256').write_text('\n'.join(lines) + '\n')
    print(json.dumps({'files': len(lines), 'revision': manifest['revision'],
                      'order_ready': manifest['order_ready']}, indent=2))


if __name__ == '__main__':
    main()
