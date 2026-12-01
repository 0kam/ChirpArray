"""Gate EM272 microphone bias with the same enable as its amplifier.

Reuses the main board's TPS22918DBVR. QOD ties directly to VOUT; C5 is
behind R1=100ohm and far below the switch's 200uF direct-QOD limit.
"""
import copy
import json
import math

import build_ldo_enable_candidate as b


def main():
    s = b.s
    board = 'A-EM272'
    out = b.OUT
    bom = b.read(out / 'recording-bom.csv')
    nets = b.read(out / 'recording-nets.csv')
    assert not any(r['board'] == board and r['reference'] == 'UA3' for r in bom)
    s.init_symbols()
    carrier = s.parse((out / 'carrier_mic_mode.kicad_sch').read_text())
    symbol = copy.deepcopy(next(node for node in s.children(s.child(carrier, 'lib_symbols'), 'symbol')
                                if node[1] == 'ChirpArray:TPS22918'))
    s.SYMS['TPS22918'] = symbol
    existing = next(r for r in bom if (r['board'], r['reference']) == ('carrier', 'U9'))
    s.add_part(board, 'UA3', 'TPS22918', existing['value'], existing['mpn'],
               existing['footprint'], 260, 160, source=existing['source'])
    s.PARTS[board, 'UA3'].update(sheet=board, dnp=False, pcb_feature=False)
    s.connect(board, 'UA3', {1: '5V_AN', 2: 'GND', 3: 'AN_LDO_EN',
                             4: 'NC_UA3_4', 5: '5V_MIC_SW', 6: '5V_MIC_SW'})
    s.passive(board, 'C3', '1uF', '5V_AN', 'GND', 260, 200)
    s.PARTS[board, 'C3'].update(sheet=board, dnp=False, pcb_feature=False)
    sch = out / (board + '.kicad_sch')
    tree = s.parse(sch.read_text())
    b.change_label(tree, board, 'R1', '1', '5V_AN', '5V_MIC_SW')
    lib = s.child(tree, 'lib_symbols')
    lib.append(symbol)
    root = s.child(tree, 'uuid')[1]
    for ref in ('UA3', 'C3'):
        tree.append(s.parse(s.symbol_instance(board, ref, root)))
        pins = set(s.NETS[board, ref])
        ids = {s.uid(f'{board}/{ref}/{pin}/{kind}') for pin in pins
               for kind in ('wire', 'label', 'nc')}
        for node in s.parse('(root ' + s.label_wires(board, board) + ')')[1:]:
            if s.child(node, 'uuid')[1] in ids:
                tree.append(node)
    b.save(sch, tree)
    for row in nets:
        if (row['board'], row['reference'], row['pin']) == (board, 'R1', '1'):
            assert row['net'] == '5V_AN'
            row['net'] = '5V_MIC_SW'
    for (part_board, ref), data in s.PARTS.items():
        bom.append({key: data[key] for key in bom[0]})
        nets.extend(dict(board=part_board, reference=ref, pin=pin, net=net, virtual=False)
                    for pin, net in s.NETS[part_board, ref].items())
    b.write(out / 'recording-bom.csv', bom)
    b.write(out / 'recording-nets.csv', nets)
    path = out / (board + '.kicad_pcb')
    tree = s.parse(path.read_text())
    r1 = b.instance(tree, 'footprint', 'R1')
    pad = next(p for p in s.children(r1, 'pad') if p[1] == '1')
    center = b.pad_center(r1, pad)
    assert s.child(pad, 'net')[1] == '/5V_AN'
    s.child(pad, 'net')[1] = '/5V_MIC_SW'
    removed = []
    for segment in list(s.children(tree, 'segment')):
        if s.child(segment, 'net')[1] != '/5V_AN':
            continue
        ends = [tuple(map(float, s.child(segment, key)[1:3])) for key in ('start', 'end')]
        if any(math.dist(center, end) < .001 for end in ends):
            removed.append(s.child(segment, 'uuid')[1])
            tree.remove(segment)
    # The former R1 supply branch continues across the board from this stub.
    # Leaving it would dangle and obstruct UA3's output pad.
    for continuation in ('6087c4ec-00a5-4c84-9965-1034de31c613',
                         '74b0d359-e5e0-4088-8762-12cfe19ca301',
                         '243338f9-b517-498c-b2ed-e47806bba4a9'):
        matching = [item for item in s.children(tree, 'segment')
                    if s.child(item, 'uuid')[1] == continuation]
        assert len(matching) == 1 and s.child(matching[0], 'net')[1] == '/5V_AN'
        removed.append(continuation)
        tree.remove(matching[0])
    assert removed
    b.POSITIONS.update({(board, 'UA3'): (9, 18), (board, 'C3'): (4.5, 18)})
    for ref in ('UA3', 'C3'):
        b.append_footprint(tree, board, ref)
    # KiCad gives a schematic no-connect pin its own unconnected-* net.
    # Keep the PCB's CT pad identity equal to that exported netlist name.
    ct = next(p for p in s.children(b.instance(tree, 'footprint', 'UA3'), 'pad') if p[1] == '4')
    s.child(ct, 'net')[1] = 'unconnected-(UA3-CT-Pad4)'
    for zone in s.children(tree, 'zone'):
        for polygon in list(s.children(zone, 'filled_polygon')):
            zone.remove(polygon)
    b.save(path, tree)
    path = out / 'reports/change-record.json'
    record = json.loads(path.read_text())
    record.update(routed=False, manufacturing_ready=False, adoption=False,
                  EM272_bias_decision='UA3=TPS22918DBVR cuts microphone bias when AN_LDO_EN goes LOW; QOD direct to VOUT',
                  added_parts_relative_A18={
                      'carrier': ['R26', 'R27', 'U25', 'C32'],
                      'A-PUI': ['R8', 'R9'], 'A-CMC': ['R8', 'R9'],
                      'A-EM272': ['R8', 'UA3', 'C3']},
                  EM272_removed_track_uuids=removed)
    path.write_text(json.dumps(record, indent=2) + '\n')
    print('EM272 microphone bias switch added; routing and checks remain.')


if __name__ == '__main__':
    main()
