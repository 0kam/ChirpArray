"""Freeze A21 review inputs and exports after checking the immutable A20 parent."""
import json
from pathlib import Path

from build_a21_review_response import OUT, MP_OUT, REV, FREEZE, digest


ROOT = REV.parents[1]
DEST = REV / 'manufacturing/claude-response-candidate'


def main():
    parent = []
    for line in FREEZE.read_text().splitlines():
        expected, rel = line.split('  ', 1)
        file = ROOT / rel
        assert digest(file) == expected, rel
        parent.append(file)
    manifest = json.loads((DEST / 'review-manifest.json').read_text())
    assert manifest['revision'] == 'A21-CLAUDE-RESPONSE'
    assert not manifest['design_adopted'] and not manifest['order_ready']
    for rel, expected in manifest['source_sha256'].items():
        assert digest(REV / rel) == expected, rel
    for rel, expected in manifest['output_sha256'].items():
        assert digest(DEST / rel) == expected, rel
    files = set(parent) | {FREEZE, REV / 'reviews/claude-a20-review.md',
                            REV / 'reviews/a21-claude-disposition.md'}
    for folder in (OUT, MP_OUT, DEST):
        files.update(p for p in folder.rglob('*') if p.is_file() and p.name != 'review-freeze.sha256'
                     and p.suffix not in ('.lck', '.kicad_prl'))
    files.update(REV / 'cad' / name for name in (
        'build_a21_review_response.py', 'check_a21_review_response.py',
        'check_a21_mp34.py', 'export_a21_review_response.py',
        'freeze_a21_review_response.py'))
    assert all(p.is_file() for p in files)
    (DEST / 'review-freeze.sha256').write_text(''.join(
        f'{digest(p)}  {p.relative_to(ROOT)}\n' for p in sorted(files)))
    print(json.dumps({'files': len(files), 'A20_files_unchanged': len(parent),
                      'revision': manifest['revision'], 'order_ready': False}, indent=2))


if __name__ == '__main__':
    main()
