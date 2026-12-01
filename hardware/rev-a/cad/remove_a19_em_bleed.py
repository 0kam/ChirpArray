"""Remove the redundant R9 from EM272, whose C5 drains through AN_PWR QOD.

Primo specifies EM272J sensitivity with a 5V supply and 3.9k load. Avoid
extra bias drop and current in this daughter. Run once after the R9 study.
"""
import json
import build_ldo_enable_candidate as b


def main():
    s = b.s
    board = 'A-EM272'
    path = b.OUT / (board + '.kicad_sch')
    tree = s.parse(path.read_text())
    tree.remove(b.instance(tree, 'symbol', 'R9'))
    ids = {s.uid(f'{board}/R9/{pin}/{kind}') for pin in ('1', '2')
           for kind in ('wire', 'label')}
    for node in list(tree):
        if isinstance(node, list) and node[0] in ('wire', 'label', 'global_label'):
            uid = s.child(node, 'uuid')
            if uid and uid[1] in ids:
                tree.remove(node)
    b.save(path, tree)
    path = b.OUT / (board + '.kicad_pcb')
    tree = s.parse(path.read_text())
    tree.remove(b.instance(tree, 'footprint', 'R9'))
    removed = []
    for segment in list(s.children(tree, 'segment')):
        start = tuple(map(float, s.child(segment, 'start')[1:3]))
        end = tuple(map(float, s.child(segment, 'end')[1:3]))
        if {tuple(round(x, 3) for x in start), tuple(round(x, 3) for x in end)} == {
                (3.175, 15.5), (3.025, 12.0)}:
            assert s.child(segment, 'net')[1].lstrip('/') == 'BIAS_FILTER'
            removed.append(s.child(segment, 'uuid')[1])
            tree.remove(segment)
    assert len(removed) == 1, removed
    for zone in s.children(tree, 'zone'):
        for polygon in list(s.children(zone, 'filled_polygon')):
            zone.remove(polygon)
    b.save(path, tree)
    for filename in ('recording-bom.csv', 'recording-nets.csv'):
        path = b.OUT / filename
        rows = b.read(path)
        before = len(rows)
        rows = [row for row in rows if not (row['board'] == board and row['reference'] == 'R9')]
        assert before - len(rows) == (1 if filename.endswith('bom.csv') else 2)
        b.write(path, rows)
    path = b.OUT / 'reports/change-record.json'
    record = json.loads(path.read_text())
    record['routed'] = False
    record['manufacturing_ready'] = False
    record['adoption'] = False
    record['added_parts_relative_A18'][board] = ['R8']
    record['EM272_bias_decision'] = 'R9 removed; C5 discharges through R1 and AN_PWR QOD.'
    path.write_text(json.dumps(record, indent=2) + '\n')
    print('EM272 R9 removed; refill zones and rerun checks.')


if __name__ == '__main__':
    main()
