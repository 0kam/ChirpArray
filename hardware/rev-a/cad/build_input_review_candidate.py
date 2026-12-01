"""Create A16 from A15, preserving the routed baseline and all earlier candidates.

Run with Python. This produces a review candidate, never a release.
Native ERC, netlist parity, routing and DRC are separate required steps.
"""
import copy
import hashlib
import json
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import build_control_schematics as s
import csv

HERE = Path(__file__).resolve().parent
SRC = HERE / 'cost-dfm-candidate'
OUT = HERE / 'input-review-candidate'
CLI = Path('/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli')
PAGE = 'carrier_pdm_receiver'
ROOT = s.uid('carrier/root')
POSITIONS = {'U23': (94, 47, 0), 'C29': (91, 43, 0),
             'C30': (97, 43, 0), 'R21': (44, 3, 0),
             'R22': (57, 3, 0), 'R23': (70, 3, 0),
             'R24': (83, 3, 0), 'J5': (94, 15, 0)}


def read(path):
    return s.read_csv(path)


def write(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader(); writer.writerows(rows)


def save(file, tree):
    file.write_text(s.dump(tree) + '\n')


def add_cache(tree, key):
    symbol = copy.deepcopy(s.SYMS[key])
    symbol[1] = 'ChirpArray:' + key
    s.child(tree, 'lib_symbols').append(symbol)


def create_schematics():
    s.add_stock('C', 'Device', 'C')
    s.add_stock('R', 'Device', 'R')
    s.add_stock('SWD10', 'Connector_Generic', 'Conn_02x05_Odd_Even')
    next(x for x in s.children(s.SYMS['SWD10'],'property') if x[1]=='ki_fp_filters')[2] = 'ChirpArray:Harwin_M50-3600542'
    s.custom_ic('AXC4T245', [
        (1, 'VCCA', 'power_in', -5.08, 22.86, 270),
        (16, 'VCCB', 'power_in', 5.08, 22.86, 270),
        (2, '1DIR', 'input', -20.32, -10.16, 0),
        (3, '2DIR', 'input', -20.32, -15.24, 0),
        (15, '~{1OE}', 'input', 20.32, -10.16, 180),
        (14, '~{2OE}', 'input', 20.32, -15.24, 180),
        (8, 'GND', 'power_in', -5.08, -25.4, 90),
        (9, 'GND', 'power_in', 5.08, -25.4, 90),
        *[(4+i, ('1A1', '1A2', '2A1', '2A2')[i], 'bidirectional',
           -20.32, 12.7-5.08*i, 0) for i in range(4)],
        *[(13-i, ('1B1', '1B2', '2B1', '2B2')[i], 'tri_state',
           20.32, 12.7-5.08*i, 180) for i in range(4)],
    ], width=30.48, height=35.56)
    s.add_part('carrier', 'U23', 'AXC4T245', 'SN74AXC4T245PWR',
               'SN74AXC4T245PWR', 'Package_SO:TSSOP-16_4.4x5mm_P0.65mm',
               90.17, 88.9, source='https://www.ti.com/lit/ds/symlink/sn74axc4t245.pdf')
    s.PARTS['carrier','U23']['ref_pos'] = (114.3, 58.42, 114.3, 60.96)
    mapping = {1: '1V8_PDM', 16: '1V8_IO', 2: '1V8_PDM', 3: '1V8_PDM',
               8: 'GND', 9: 'GND', 14: 'GND', 15: 'GND'}
    for i, letter in enumerate('ABCD'):
        mapping[4+i] = 'PDM_DATA_' + letter
        mapping[13-i] = 'PDM_RX_' + letter
        s.passive('carrier', 'R'+str(21+i), '100k', 'PDM_DATA_'+letter,
                  'GND', 285.75, 63.5+i*38.1, mpn='0603WAF1003T5E',
                  source='https://jlcpcb.com/partdetail/C25803')
    s.connect('carrier', 'U23', mapping)
    for ref, rail, y in [('C29', '1V8_PDM', 63.5), ('C30', '1V8_IO', 114.3)]:
        s.passive('carrier', ref, '100nF', rail, 'GND', 203.2, y)
    for part in s.PARTS.values():
        part['sheet'] = PAGE
    tree = s.parse(f'(kicad_sch (version 20250114) (generator "chirparray") '
                   f'(uuid "{s.uid(PAGE+"/file")}") (paper "A3") (lib_symbols) '
                   '(title_block (title "PDM receive level restoration") '
                   '(date "2026-09-24") (rev "A16-INPUT-REVIEW")))')
    for key in ['AXC4T245', 'C', 'R']:
        add_cache(tree, key)
    rootpath = ROOT + '/' + s.uid(PAGE+'/sheet')
    for ref in ['U23', 'C29', 'C30', 'R21', 'R22', 'R23', 'R24']:
        tree.append(s.parse(s.symbol_instance('carrier', ref, rootpath)))
    tree.extend(s.parse('(root '+s.label_wires('carrier', PAGE, True)+')')[1:])
    for y, message in [(15, 'A16: 4 shared DATA buses / 8 microphones; A -> B fixed'),
                       (190, 'U23 is NOT an audio-DVDD power-off protection circuit.'),
                       (200, 'U11 must isolate before any SDK audio power-down.'),
                       (210, 'Clock duty, total cable load and setup/hold require measurement.')]:
        tree.append(s.parse(f'(text {s.q(message)} (at 15 {y} 0) '
                            '(effects (font (size 1.27 1.27)) (justify left)) '
                            f'(uuid "{s.uid(PAGE+message)}"))'))
    save(OUT/(PAGE+'.kicad_sch'), tree)
    root = s.parse((OUT/'carrier.kicad_sch').read_text())
    root.append(s.parse(f'(sheet (at 35 267) (size 150 15) '
                '(stroke (width .1524) (type default)) (fill (color 0 0 0 0)) '
                f'(uuid "{s.uid(PAGE+"/sheet")}") '
                '(property "Sheetname" "pdm_receiver" (at 35 265.73 0) '
                '(effects (font (size 1.27 1.27)) (justify left bottom))) '
                f'(property "Sheetfile" "{PAGE}.kicad_sch" (at 35 283.27 0) '
                '(effects (font (size 1.016 1.016)) (justify left top))) '
                f'(instances (project "carrier" (path "/{ROOT}" (page "10")))))'))
    save(OUT/'carrier.kicad_sch', root)
    file = OUT/'carrier_mic_mode.kicad_sch'
    tree = s.parse(file.read_text())
    for label in s.children(tree, 'global_label'):
        if label[1].startswith('PDM_DATA_'):
            label[1] = label[1].replace('PDM_DATA_', 'PDM_RX_')
    save(file, tree)

    # Replace only J5 and its pin wires, keeping the A15 control circuitry intact.
    file = OUT/'carrier_control.kicad_sch'
    tree = s.parse(file.read_text())
    old = {s.uid('carrier/J5')}
    old.update(s.uid(f'carrier/J5/{n}/{kind}') for n in range(1, 7)
               for kind in ['wire', 'label', 'nc'])
    tree[:] = [node for node in tree if not (isinstance(node, list)
               and s.children(node, 'uuid') and s.child(node, 'uuid')[1] in old)]
    s.add_part('carrier', 'J5', 'SWD10', 'M50-3600542', 'M50-3600542',
               'ChirpArray:Harwin_M50-3600542', 95.25, 175.26,
               source='https://www.harwin.com/products/M50-3600542')
    s.PARTS['carrier', 'J5']['sheet'] = 'carrier_control'
    s.connect('carrier', 'J5', {1: '3V3_AON', 2: 'SWDIO', 3: 'GND',
              4: 'SWCLK', 5: 'GND', 6: 'NC_J5_SWO', 7: 'NC_J5_KEY',
              8: 'NC_J5_TDI', 9: 'GND', 10: 'BLE_RESET_N'})
    add_cache(tree, 'SWD10')
    instance = s.parse(s.symbol_instance('carrier', 'J5', ROOT+'/'+s.uid('carrier_control/sheet')))
    s.child(instance, 'in_bom')[1] = s.Atom('yes')
    tree.append(instance)
    tree.extend(s.parse('(root '+s.label_wires('carrier', 'carrier_control', True)+')')[1:])
    save(file, tree)
    library = s.parse((OUT/'ChirpArray.kicad_sym').read_text())
    library.extend(copy.deepcopy(s.SYMS[key]) for key in ['AXC4T245', 'SWD10'])
    save(OUT/'ChirpArray.kicad_sym', library)
    for file in OUT.glob('carrier*.kicad_sch'):
        tree = s.parse(file.read_text())
        if s.children(tree, 'title_block'):
            s.child(s.child(tree, 'title_block'), 'rev')[1] = 'A16-INPUT-REVIEW'
        save(file, tree)


def connector_footprint():
    # Manufacturer drawing M50-360XX42 issue 17: 0.80 x 2.62 pads,
    # total width 6.50, hence pad centers +/- (6.50-2.62)/2 = 1.94.
    text = '(footprint "Harwin_M50-3600542" (version 20241229) (generator "chirparray") (layer "F.Cu") (attr smd)'
    for layer, x, y in [('F.Fab', 1.7, 3.175), ('F.CrtYd', 3.5, 3.7)]:
        text += f'(fp_rect (start {-x} {-y}) (end {x} {y}) (stroke (width .05) (type default)) (fill none) (layer "{layer}"))'
    text += '(fp_circle (center -3.1 -3.4) (end -2.95 -3.4) (stroke (width .15) (type default)) (fill none) (layer "F.SilkS"))'
    for i in range(5):
        for n, x in [(2*i+1, -1.94), (2*i+2, 1.94)]:
            text += f'(pad "{n}" smd rect (at {x} {-2.54+i*1.27}) (size 2.62 .8) (layers "F.Cu" "F.Paste" "F.Mask"))'
    (OUT/'ChirpArray.pretty/Harwin_M50-3600542.kicad_mod').write_text(text+')\n')


def metadata():
    rows = [r for r in read(OUT/'recording-bom.csv') if not (r['board']=='carrier' and r['reference']=='J5')]
    nets = [r for r in read(OUT/'recording-nets.csv') if not (r['board']=='carrier' and r['reference']=='J5')]
    for row in nets:
        if row['board']=='carrier' and row['reference']=='U11' and row['net'].startswith('PDM_DATA_'):
            row['net'] = row['net'].replace('PDM_DATA_', 'PDM_RX_')
    for (_, ref), d in s.PARTS.items():
        row = {k:d[k] for k in ['board','reference','value','mpn','footprint','source']}
        row.update(sheet=d['sheet'], dnp=False, pcb_feature=False)
        rows.append(row)
        nets.extend(dict(board='carrier',reference=ref,pin=pin,net=net,virtual=False)
                    for pin, net in s.NETS['carrier',ref].items())
    write(OUT/'recording-bom.csv', rows)
    write(OUT/'recording-nets.csv', nets)


def place():
    subprocess.run([str(CLI), 'sch', 'export', 'netlist', '--format', 'kicadxml',
                    '-o', str(OUT/'reports/carrier.xml'), str(OUT/'carrier.kicad_sch')], check=True)
    doc = ET.parse(OUT/'reports/carrier.xml')
    board = s.parse((SRC/'carrier.kicad_pcb').read_text())
    info = {(pin.attrib['ref'],pin.attrib['pin']):(net.attrib['name'],pin.attrib)
            for net in doc.findall('./nets/net') for pin in net.findall('node')}
    def ref_of(fp):
        return next(x[2] for x in s.children(fp,'property') if x[1]=='Reference')
    old = {ref_of(fp):fp for fp in s.children(board,'footprint')}
    board.remove(old.pop('J5'))
    for comp in doc.findall('./components/comp'):
        ref = comp.attrib['ref']
        if ref not in old:
            lib,name = comp.findtext('footprint').split(':')
            base = OUT/'ChirpArray.pretty' if lib=='ChirpArray' else s.KICAD/'footprints'/(lib+'.pretty')
            fp = s.parse((base/(name+'.kicad_mod')).read_text())
            fp[1] = comp.findtext('footprint')
            fp[:] = [x for x in fp if not (isinstance(x,list) and x[0] in ['version','generator','generator_version','property'])]
            x,y,angle = POSITIONS[ref]
            fp.extend([s.parse(f'(uuid "{s.uid("A16/pcb/"+ref)}")'),
                       s.parse(f'(at {x} {y} {angle})'),
                       s.parse('(path '+s.q('/'+ROOT+comp.find('sheetpath').attrib['tstamps']+comp.findtext('tstamps'))+')')])
            for key,value in [('Reference',ref),('Value',comp.findtext('value')),
                              ('MPN',comp.findtext('fields/field[@name="MPN"]')),
                              ('Datasheet',comp.findtext('datasheet') or '')]:
                fp.append(s.parse(f'(property {s.q(key)} {s.q(value)} (at 0 0 {angle}) (layer "F.Fab") '
                                  '(hide yes) (effects (font (size .65 .65) (thickness .1))))'))
            # KiCad stores a pad rotation in board coordinates, its position locally.
            for pad in s.children(fp,'pad'):
                at=s.child(pad,'at')
                if len(at)==3: at.append(s.Atom(str(angle)))
                else: at[3]=s.Atom(str(float(at[3])+angle))
            board.append(fp); old[ref]=fp
        fp=old[ref]
        for pad in s.children(fp,'pad'):
            if not pad[1]:continue
            net,attrs=info[ref,pad[1]]
            if net.startswith('unconnected-'):net=net.replace('/', '{slash}')
            pad[:]=[x for x in pad if not (isinstance(x,list) and x[0] in ['net','pinfunction','pintype'])]
            pad.append(s.parse('(net '+s.q(net)+')'))
            for key in ['pinfunction','pintype']:
                if key in attrs:pad.append(s.parse('('+key+' '+s.q(attrs[key])+')'))
    removed=[]
    for item in list(board):
        if not isinstance(item,list):continue
        if item[0]=='zone':
            item[:]=[x for x in item if not (isinstance(x,list) and x[0] in ['filled_polygon','fill_segments'])]
        if item[0] not in ['segment','via']:continue
        net=s.child(item,'net')[1].lstrip('/')
        pts=s.children(item,'start')+s.children(item,'end')+s.children(item,'at')
        local=any(29.8<=float(pt[1])<=33.3 and 3.8<=float(pt[2])<=11.2 for pt in pts)
        if net.startswith('PDM_DATA_') or net in ['SWDIO','SWCLK','BLE_RESET_N'] or (local and net in ['GND','3V3_AON']):
            removed.append(s.child(item,'uuid')[1]);board.remove(item)
    for item in s.children(board,'gr_text'):
        if item[1].startswith('carrier /'):item[1]='carrier / A16 INPUT REVIEW'
    # Add a 10 mm strip at the right for the receiver and accessible SWD plug.
    # Existing Spresense, mic connectors, RF exclusion and mounting holes stay put.
    for item in s.children(board,'gr_line'):
        if s.child(item,'layer')[1]=='Edge.Cuts':
            for pt in s.children(item,'start')+s.children(item,'end'):
                if float(pt[1])==90:pt[1]=s.Atom('100')
    for zone in s.children(board,'zone'):
        if s.children(zone,'keepout'):continue
        for polygon in s.children(zone,'polygon'):
            for pt in s.children(s.child(polygon,'pts'),'xy'):
                if float(pt[1])==89.75:pt[1]=s.Atom('99.75')
    save(OUT/'carrier.kicad_pcb',board)
    return removed


def main():
    assert not OUT.exists(), 'Refuse to overwrite an existing candidate'
    OUT.mkdir(); (OUT/'reports').mkdir(); (OUT/'BOM-candidate').mkdir()
    hashes = {}
    for file in SRC.iterdir():
        if file.is_file() and (file.suffix in ['.kicad_sch','.kicad_pcb','.kicad_pro','.kicad_sym','.csv'] or file.name.endswith('-table')):
            shutil.copy2(file,OUT/file.name)
            hashes[file.name] = hashlib.sha256(file.read_bytes()).hexdigest()
    shutil.copytree(SRC/'ChirpArray.pretty', OUT/'ChirpArray.pretty')
    create_schematics(); connector_footprint(); metadata()
    removed = place()
    (OUT/'reports/change-record.json').write_text(json.dumps({
        'revision':'A16-INPUT-REVIEW','baseline':'A15-COST-DFM',
        'baseline_sha256':hashes,'removed_trace_uuids':removed,
        'changes':['U23 PDM DATA level restoration','C29/C30 decoupling',
                   'R21-R24 idle DATA bias','J5 physical Cortex SWD pinout header'],
        'routed':False,'manufacturing_ready':False,'hardware_tested':False,
        'uploaded':False,'order_placed':False},indent=2)+'\n')
    print('Created', OUT)


if __name__=='__main__':
    main()
