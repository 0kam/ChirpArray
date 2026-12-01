"""Freeze A20 review inputs and exports without changing the frozen A19."""
import json
from pathlib import Path

from freeze_a19_review import digest, ROOT, REV, CAD

DEST = REV / 'manufacturing/pdm-enable-candidate'


def main():
    parent = REV / 'manufacturing/ldo-enable-candidate/review-freeze.sha256'
    parent_count = 0
    for line in parent.read_text().splitlines():
        expected, rel = line.split('  ', 1)
        assert digest(ROOT / rel) == expected, rel
        parent_count += 1
    manifest = json.loads((DEST / 'review-manifest.json').read_text())
    assert manifest['design_adopted'] and not manifest['order_ready']
    for rel, expected in manifest['source_sha256'].items():
        assert digest(REV / rel) == expected, rel
    for rel, expected in manifest['output_sha256'].items():
        assert digest(DEST / rel) == expected, rel
    files = {parent, REV / 'acoustic-vent-selection.md', REV / 'bom-major.csv'}
    files.update(ROOT / line.split('  ', 1)[1] for line in parent.read_text().splitlines())
    for folder in (CAD / 'pdm-enable-candidate', DEST):
        files.update(p for p in folder.rglob('*') if p.is_file()
                     and p.name != 'review-freeze.sha256'
                     and p.suffix not in ('.lck', '.kicad_prl'))
    files.update(CAD / name for name in ('build_pdm_enable_candidate.py',
        'check_pdm_enable_candidate.py', 'export_pdm_enable_review.py', 'freeze_a20_review.py'))
    files.update(REV / 'reviews' / name for name in ('astra-a19-2026-09-25.md',
        'astra-a19-audio-2026-09-25.md', 'a19-audio-followup-2026-09-25.md'))
    assert all(p.is_file() for p in files)
    (DEST / 'review-freeze.sha256').write_text(''.join(
        f'{digest(p)}  {p.relative_to(ROOT)}\n' for p in sorted(files)))
    print(json.dumps(dict(files=len(files), A19_files_unchanged=parent_count,
                          revision=manifest['revision'], order_ready=False), indent=2))


if __name__ == '__main__':
    main()
