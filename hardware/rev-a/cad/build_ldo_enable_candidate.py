"""Create A19 from A18 without overwriting either candidate.

Only normal shutdown changes: separate LDO enable and limit OPA input
transients after its bias resistor. This is NOT a routed release.
"""
import copy
import hashlib
import json
import math
import shutil

import build_control_schematics as s
from build_input_review_candidate import read, write, save

HERE = s.HERE
SRC = HERE / 'low-loss-candidate'
OUT = HERE / 'ldo-enable-candidate'
REV = 'A19-LDO-ENABLE-STUDY'
DAUGHTERS = ('A-PUI', 'A-CMC', 'A-EM272')
POSITIONS = {('carrier', 'R26'): (93, 31), ('carrier', 'R27'): (93, 35),
             **{(b, 'R8'): (11, 11.5) for b in DAUGHTERS}}


def instance(tree, kind, ref):
    matches = [n for n in s.children(tree, kind)
               if any(p[1:3] == ['Reference', ref] for p in s.children(n, 'property'))]
    assert len(matches) == 1, (kind, ref)
    return matches[0]


def change_label(tree, board, ref, pin, old, new):
    labels = [n for n in s.children(tree, 'label') + s.children(tree, 'global_label')
              if s.child(n, 'uuid')[1] == s.uid(f'{board}/{ref}/{pin}/label')]
    assert len(labels) == 1 and labels[0][1] == old, (board, ref, pin, old)
    labels[0][1] = new


def append_resistor(tree, board, ref, value, nets, sheet, xy):
    mpn, source = ('0603WAF1001T5E', 'C21190') if value == '1k' else ('0603WAF1003T5E', 'C25803')
    s.passive(board, ref, value, *nets, *xy, mpn=mpn,
              source='https://jlcpcb.com/partdetail/' + source)
    d = s.PARTS[board, ref]
    d.update(sheet=sheet, dnp=False, pcb_feature=False)
    if not any(n[1] == 'ChirpArray:R' for n in s.children(s.child(tree, 'lib_symbols'), 'symbol')):
        sym = copy.deepcopy(s.SYMS['R']); sym[1] = 'ChirpArray:R'
        s.child(tree, 'lib_symbols').append(sym)
    rootpath = s.child(tree, 'uuid')[1]
    if board == 'carrier':
        rootpath = s.uid('carrier/root') + '/' + s.uid(sheet + '/sheet')
    tree.append(s.parse(s.symbol_instance(board, ref, rootpath)))
    # label_wires includes all new parts on this sheet; append only this ref.
    for node in s.parse('(root ' + s.label_wires(board, sheet, board == 'carrier') + ')')[1:]:
        if s.child(node, 'uuid')[1] in {
                s.uid(f'{board}/{ref}/{p}/{kind}') for p in ('1', '2') for kind in ('wire', 'label')}:
            tree.append(node)


def append_footprint(tree, board, ref):
    d = s.PARTS[board, ref]
    lib, item = d['footprint'].split(':')
    fp = s.parse((s.KICAD / 'footprints' / (lib + '.pretty') / (item + '.kicad_mod')).read_text())
    fp[1] = d['footprint']
    fp[:] = [n for n in fp if not (isinstance(n, list) and n[0] in
                                  ('version', 'generator', 'generator_version', 'property'))]
    x, y = POSITIONS[board, ref]
    sch = s.parse((OUT / (d['sheet'] + '.kicad_sch')).read_text())
    rootpath = s.child(sch, 'uuid')[1]
    if board == 'carrier':
        rootpath = s.uid('carrier/root') + '/' + s.uid(d['sheet'] + '/sheet')
    fp.extend([s.parse(f'(at {x} {y})'), s.parse(f'(uuid "{s.uid(REV+board+ref)}")'),
               s.parse(f'(path "/{rootpath}/{s.uid(board+"/"+ref)}")')])
    for key, value in [('Reference', ref), ('Value', d['value']), ('MPN', d['mpn']), ('Datasheet', d['source'])]:
        fp.append(s.parse(f'(property {s.q(key)} {s.q(value)} (at 0 0) (layer "F.Fab") '
                          '(hide yes) (effects (font (size .65 .65) (thickness .1))))'))
    for pad in s.children(fp, 'pad'):
        net = s.NETS[board, ref][pad[1]]
        pad.append(s.parse('(net ' + s.q(('' if board == 'carrier' else '/') + net) + ')'))
        pad.append(s.parse('(pintype "passive")'))
    tree.append(fp)


def pad_center(fp, pad):
    at = s.child(fp, 'at'); local = s.child(pad, 'at')
    angle = math.radians(float(at[3]) if len(at) > 3 else 0)
    x, y = map(float, local[1:3])
    return (float(at[1]) + x * math.cos(angle) + y * math.sin(angle),
            float(at[2]) - x * math.sin(angle) + y * math.cos(angle))


def main():
    assert not OUT.exists(), 'Refusing to overwrite A19.'
    baseline = {str(f.relative_to(SRC)): hashlib.sha256(f.read_bytes()).hexdigest()
                for f in SRC.rglob('*') if f.is_file()}
    shutil.copytree(SRC, OUT, ignore=shutil.ignore_patterns(
        'reports', 'BOM-candidate', 'README.md', '*.dsn', '*.ses', '*.lck', '*.kicad_prl'))
    (OUT / 'reports').mkdir()
    s.init_symbols()
    changes = [('carrier', 'J1', '73', 'NC_J1_73', 'AN_LDO_EN_REQ')]
    changes += [('carrier', 'JA'+str(i), '3', 'GND', 'AN_LDO_EN') for i in range(1, 5)]
    for board in DAUGHTERS:
        changes += [(board, 'JA0', '3', 'GND', 'AN_LDO_EN'),
                    (board, 'UA2', '3', '5V_AN', 'AN_LDO_EN'),
                    (board, 'UA1', '3', 'AMP_IN', 'AMP_IN_LIMIT')]
        if board != 'A-EM272':
            changes.append((board, 'UA3', '3', '5V_AN', 'AN_LDO_EN'))
    bom = read(OUT / 'recording-bom.csv'); nets = read(OUT / 'recording-nets.csv')
    for board, ref, pin, old, new in changes:
        row = next(r for r in nets if (r['board'], r['reference'], r['pin']) == (board, ref, pin))
        assert row['net'] == old
        row['net'] = new
    for name in ('carrier_analog', *DAUGHTERS):
        tree = s.parse((OUT / (name + '.kicad_sch')).read_text())
        board = 'carrier' if name.startswith('carrier') else name
        for b, ref, pin, old, new in changes:
            if b == board and ref != 'J1':
                change_label(tree, board, ref, pin, old, new)
        if board in DAUGHTERS:
            # Place the resistor AFTER R2. There is no new 1k/100k divider.
            append_resistor(tree, board, 'R8', '1k', ('AMP_IN', 'AMP_IN_LIMIT'), name, (225, 160))
        save(OUT / (name + '.kicad_sch'), tree)
    tree = s.parse((OUT / 'carrier_spresense.kicad_sch').read_text())
    nc = next(n for n in s.children(tree, 'no_connect')
              if s.child(n, 'uuid')[1] == s.uid('carrier/J1/73/nc'))
    x, y = map(float, s.child(nc, 'at')[1:3]); tree.remove(nc)
    j1 = instance(tree, 'symbol', 'J1')
    lib = next(n for n in s.children(s.child(tree, 'lib_symbols'), 'symbol')
               if n[1] == s.child(j1, 'lib_id')[1])
    pin = next(p for p in s.pins_of(lib) if s.child(p, 'number')[1] == '73')
    at = s.child(j1, 'at')
    px, py, direction = s.endpoint(dict(x=float(at[1]), y=float(at[2]), angle=float(at[3])), pin)
    assert (x, y) == (px, py)
    dx, dy = {0:(-5.08,0),180:(5.08,0),90:(0,5.08),270:(0,-5.08)}[direction]
    ex, ey = round(x+dx, 4), round(y+dy, 4)
    tree.append(s.parse(f'(wire (pts (xy {x} {y}) (xy {ex} {ey})) (stroke (width 0) '
                        f'(type default)) (uuid "{s.uid("carrier/J1/73/wire")}"))'))
    angle = {0:0,180:180,90:90,270:270}[direction]
    tree.append(s.parse(f'(global_label "AN_LDO_EN_REQ" (shape bidirectional) (at {ex} {ey} {angle}) '
                        '(effects (font (size 1.016 1.016)) (justify right)) '
                        f'(uuid "{s.uid("carrier/J1/73/label")}"))'))
    save(OUT / 'carrier_spresense.kicad_sch', tree)
    tree = s.parse((OUT / 'carrier_mic_mode.kicad_sch').read_text())
    append_resistor(tree, 'carrier', 'R26', '1k', ('AN_LDO_EN_REQ', 'AN_LDO_EN'), 'carrier_mic_mode', (245, 225))
    append_resistor(tree, 'carrier', 'R27', '100k', ('AN_LDO_EN', 'GND'), 'carrier_mic_mode', (245, 255))
    save(OUT / 'carrier_mic_mode.kicad_sch', tree)
    for (board, ref), d in s.PARTS.items():
        bom.append({key: d[key] for key in bom[0]})
        nets.extend(dict(board=board, reference=ref, pin=pin, net=net, virtual=False)
                    for pin, net in s.NETS[board, ref].items())
    write(OUT / 'recording-bom.csv', bom); write(OUT / 'recording-nets.csv', nets)
    removed = {}
    for board in ('carrier', *DAUGHTERS):
        path = OUT / (board + '.kicad_pcb'); tree = s.parse(path.read_text()); targets = []
        for b, ref, pin, old, new in changes:
            if b != board: continue
            fp = instance(tree, 'footprint', ref)
            pad = next(p for p in s.children(fp, 'pad') if p[1] == pin)
            prior = s.child(pad, 'net')[1]
            assert prior.lstrip('/') == old or (old.startswith('NC_') and prior.startswith('unconnected-'))
            x, y = pad_center(fp, pad)
            targets.append((x, y, prior))
            s.child(pad, 'net')[1] = ('' if board == 'carrier' else '/') + new
        removed[board] = []
        # Remove old segments incident to changed pad centres. No stale zone
        # fill is retained. Native DRC must still check edge-connected stubs.
        for seg in list(s.children(tree, 'segment')):
            ends = [tuple(map(float, s.child(seg, k)[1:3])) for k in ('start', 'end')]
            if any(s.child(seg, 'net')[1] == net and
                   any(math.dist((x, y), end) < .001 for end in ends) for x, y, net in targets):
                removed[board].append(s.child(seg, 'uuid')[1]); tree.remove(seg)
        for zone in s.children(tree, 'zone'):
            for poly in list(s.children(zone, 'filled_polygon')): zone.remove(poly)
        for b, ref in POSITIONS:
            if b == board: append_footprint(tree, board, ref)
        save(path, tree)
    for path in OUT.glob('*.kicad_sch'):
        tree = s.parse(path.read_text())
        for block in s.children(tree, 'title_block'):
            s.child(block, 'rev')[1] = REV
        save(path, tree)
    # All copied A18 evidence remains in A18; none is represented as A19 PASS.
    (OUT / 'placement.csv').unlink()
    report = dict(revision=REV, routed=False, manufacturing_ready=False, adoption=False,
                  parent='A18-LOW-LOSS-STUDY', baseline_sha256=baseline,
                  changed_pins=changes, removed_track_uuids=removed,
                  pending=['Native schematic/PCB checks and routing', 'GPIO/EN loading',
                           'Complete normal shutdown timing model', 'OPA transient/noise budget',
                           'Updated manufacturing outputs and review manifest'])
    report['new_parts'] = [dict(board=b, reference=r, value=s.PARTS[b,r]['value']) for b,r in POSITIONS]
    (OUT / 'reports/change-record.json').write_text(json.dumps(report, indent=2)+'\n')
    for name, digest in baseline.items():
        assert hashlib.sha256((SRC/name).read_bytes()).hexdigest() == digest
    print(json.dumps({'revision': REV, 'changed_pins': len(changes), 'added_parts': len(POSITIONS),
                      'routed': False, 'A18_unchanged': True}, indent=2))


if __name__ == '__main__': main()
