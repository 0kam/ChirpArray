"""Add a passive microphone-bias discharge path to PUI and CMC A19 boards.

The replaceable microphone is not a guaranteed discharge load. R9 gives C5
its own path to ground even when the capsule is absent. Run once only.
"""
import json

import build_ldo_enable_candidate as b


def main():
    s = b.s
    out = b.OUT
    bom = b.read(out / 'recording-bom.csv')
    nets = b.read(out / 'recording-nets.csv')
    analog_ldo_boards = ('A-PUI', 'A-CMC')
    assert not any(r['reference'] == 'R9' and r['board'] in analog_ldo_boards for r in bom)
    s.init_symbols()
    for board in analog_ldo_boards:
        # Reuse R4/R5/R6's already selected 10k part and supplier code.
        existing = next(r for r in bom if (r['board'], r['reference']) == (board, 'R5'))
        s.passive(board, 'R9', '10k', 'BIAS_FILTER', 'GND', 255, 180,
                  mpn=existing['mpn'], source=existing['source'])
        s.PARTS[board, 'R9'].update(sheet=board, dnp=False, pcb_feature=False)
        tree = s.parse((out / (board + '.kicad_sch')).read_text())
        tree.append(s.parse(s.symbol_instance(board, 'R9', s.child(tree, 'uuid')[1])))
        ids = {s.uid(f'{board}/R9/{pin}/{kind}') for pin in ('1', '2')
               for kind in ('wire', 'label')}
        for node in s.parse('(root ' + s.label_wires(board, board) + ')')[1:]:
            if s.child(node, 'uuid')[1] in ids:
                tree.append(node)
        b.save(out / (board + '.kicad_sch'), tree)
        d = s.PARTS[board, 'R9']
        bom.append({key: d[key] for key in bom[0]})
        nets.extend(dict(board=board, reference='R9', pin=pin, net=net, virtual=False)
                    for pin, net in s.NETS[board, 'R9'].items())
        b.POSITIONS[board, 'R9'] = (4, 15.5)
        tree = s.parse((out / (board + '.kicad_pcb')).read_text())
        b.append_footprint(tree, board, 'R9')
        for zone in s.children(tree, 'zone'):
            for polygon in list(s.children(zone, 'filled_polygon')):
                zone.remove(polygon)
        b.save(out / (board + '.kicad_pcb'), tree)
    b.write(out / 'recording-bom.csv', bom)
    b.write(out / 'recording-nets.csv', nets)
    path = out / 'reports/change-record.json'
    record = json.loads(path.read_text())
    record.update(routed=False, manufacturing_ready=False, adoption=False,
                  added_parts_relative_A18={
                      'carrier': ['R26', 'R27', 'U25', 'C32'],
                      **{board: ['R8', 'R9'] if board in analog_ldo_boards else ['R8']
                         for board in b.DAUGHTERS}},
                  microphone_bias_discharge='R9=10k BIAS_FILTER-to-GND on PUI/CMC only; EM272 uses AN_PWR QOD')
    path.write_text(json.dumps(record, indent=2) + '\n')
    print('Added R9 to PUI and CMC; routing and native checks are required.')


if __name__ == '__main__':
    main()
