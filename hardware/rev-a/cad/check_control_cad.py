"""Run KiCad ERC and compare its extracted connectivity with the design tables.

This verifies static CAD consistency, not analog behavior or manufacturability.
"""
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from build_control_schematics import HERE, HW, KICAD, parse, children, child, read_csv

CLI = KICAD.parent / 'MacOS/kicad-cli'


def main():
    reports = HERE / 'reports'
    reports.mkdir(exist_ok=True)
    scope = read_csv(HERE / 'recording-nets.csv')
    bom = read_csv(HERE / 'recording-bom.csv')
    expected = {(r['board'], r['reference'], r['pin']): r['net'] for r in scope}
    assert len(expected) == len(scope), 'Duplicate expected pins'
    # Compare independently maintained pin tables, including the integration boundary.
    for r in read_csv(HW / 'power-control-nets.csv'):
        assert expected[r['board'], r['reference'], r['pin']] == r['net'], r
    interface_count = 0
    for r in read_csv(HW / 'interfaces.csv'):
        ref = r['connector']
        key = r['board'], ref, r['pin']
        assert key in expected, ('Interface missing from CAD', r)
        if r['direction'] == 'NC':
            assert expected[key].startswith('NC_'), r
        else:
            assert expected[key] == r['net'], r
        interface_count += 1
    major = {}
    for r in read_csv(HW / 'bom-major.csv'):
        boards = ([v for v in ('A-PUI','A-CMC','A-EM272') if v in r['population_variant']]
                  if r['board']=='analog-adapter' else [r['board']])
        for board in boards:
            for ref in r['references'].split():major[board,ref]=r
    matched_parts = 0
    for r in bom:
        key = r['board'], r['reference']
        if key in major:
            assert r['mpn'] == major[key]['manufacturer_part_number'], (r, major[key])
            matched_parts += 1
        assert not r['mpn'].startswith('TBD'), r
        lib, name = r['footprint'].split(':')
        path = ((HERE / 'ChirpArray.pretty') if lib == 'ChirpArray'
                else KICAD / 'footprints' / (lib + '.pretty')) / (name + '.kicad_mod')
        fp = parse(path.read_text())
        pads = {p[1] for p in children(fp, 'pad') if p[1]}
        pins = {pin for board, ref, pin in expected if (board, ref) == key}
        assert pads == pins, (key, 'symbol/footprint pin mismatch', pads, pins)
    # Manufacturer drawing dimensions, independent of the footprint authoring code.
    for name, size, centers in [
        ('L_Cjiang_FXL0530', (1.9, 2.5), (-2.05, 2.05)),
        ('L_TDK_VLS3015CX', (1.0, 3.0), (-1.0, 1.0)),
        ('L_TDK_SPM5030T', (1.5, 2.2), (-2.1, 2.1)),
        ('L_Coilcraft_XFL3010', (1.0, 2.9), (-1.015, 1.015)),
    ]:
        fp = parse((HERE / 'ChirpArray.pretty' / (name + '.kicad_mod')).read_text())
        pads = sorted(children(fp, 'pad'), key=lambda p: p[1])
        for p, x in zip(pads, centers):
            assert tuple(map(float, child(p, 'size')[1:])) == size
            assert tuple(map(float, child(p, 'at')[1:])) == (x, 0)
    fp = parse((HERE/'ChirpArray.pretty/TI_DCK0006A.kicad_mod').read_text())
    for p in children(fp, 'pad'):
        n = int(p[1])
        xy = {1:(-1.1,-.65), 2:(-1.1,0), 3:(-1.1,.65),
              4:(1.1,.65), 5:(1.1,0), 6:(1.1,-.65)}[n]
        assert tuple(map(float, child(p,'at')[1:])) == xy
        assert tuple(map(float, child(p,'size')[1:])) == (.9,.4)
    fp = parse((HERE/'ChirpArray.pretty/TI_DCT0008A.kicad_mod').read_text())
    for p in children(fp,'pad'):
        n=int(p[1]); x=-1.9 if n<=4 else 1.9
        y=round(-.975+.65*(n-1 if n<=4 else 8-n),3)
        assert tuple(map(float,child(p,'at')[1:])) == (x,y)
        assert tuple(map(float,child(p,'size')[1:])) == (1.1,.4)
    fp = parse((HERE/'ChirpArray.pretty/IM73D122V01.kicad_mod').read_text())
    pads = {p[1]:p for p in children(fp,'pad') if p[1]}
    for pin,xy in [('1',(-.85,1.5)),('2',(-.85,.8)),('3',(.85,1.5)),('4',(.85,.8))]:
        assert tuple(map(float,child(pads[pin],'at')[1:])) == xy
        assert tuple(map(float,child(pads[pin],'size')[1:])) == (.85,.55)
        assert float(child(pads[pin],'solder_mask_margin')[1]) == -.05
    hole = [p for p in children(fp,'pad') if p[2]=='np_thru_hole']
    assert len(hole)==1 and float(child(hole[0],'drill')[1])==.8
    assert tuple(map(float,child(hole[0],'at')[1:])) == (0,-.68)
    ring=child(child(pads['5'],'primitives'),'gr_circle')
    assert float(child(ring,'width')[1]) == .46 and child(ring,'fill')[1] == 'none'
    summary = dict(kicad_version=subprocess.check_output([str(CLI), 'version'], text=True).strip(),
                   scope_pins=len(scope), bom_rows=len(bom), major_bom_matches=matched_parts,
                   interface_pins_checked=interface_count, electrical_behavior='NOT TESTED', boards={})
    all_actual = {}
    for board in ('PWR12', 'carrier', 'PDM-mic', 'A-PUI', 'A-CMC', 'A-EM272'):
        sheet = HERE / (board + '.kicad_sch')
        erc = reports / (board + '-erc.json')
        subprocess.run([str(CLI), 'sch', 'erc', '--format', 'json', '--severity-all',
                        '--exit-code-violations', '-o', str(erc), str(sheet)], check=True)
        result = json.loads(erc.read_text())
        assert not any(s['violations'] for s in result['sheets']), result
        xml = reports / (board + '.xml')
        subprocess.run([str(CLI), 'sch', 'export', 'netlist', '--format', 'kicadxml',
                        '-o', str(xml), str(sheet)], check=True)
        doc = ET.parse(xml)
        actual = {}
        functions = {}
        for net in doc.findall('./nets/net'):
            for n in net.findall('node'):
                key = (board, n.attrib['ref'], n.attrib['pin'])
                assert key not in actual, ('Duplicate extracted pin', key)
                actual[key] = (net.attrib['name'].removeprefix('/'), n.attrib['pintype'])
                functions[key] = n.attrib.get('pinfunction', '').removesuffix('_' + key[2])
        # Polarity/function checks independent of net names and pad-number sets.
        # Device:D_TVS is bidirectional (A1/A2) and is wrong for SMBJ16A.
        for ref, mapping in ({
            'D101': {'1': 'K', '2': 'A'}, 'D102': {'1': 'K', '2': 'A'},
            'Q101': {'1': 'G', '2': 'S', '3': 'D'},
            'U102': {'1': 'BST', '2': 'SW', '3': 'INTVCC', '4': 'RT', '5': 'SYNC',
                     '6': 'FB', '7': 'TR/SS', '8': 'PG', '9': 'VIN', '10': 'EN/UV', '11': 'GND/EP'},
        } if board == 'PWR12' else ({
            'Q1': {'1': 'G', '2': 'S', '3': 'D'}, 'Q2': {'1': 'G', '2': 'S', '3': 'D'},
            'U16': {'1': 'B2', '2': 'GND', '3': 'VCCA', '4': 'A2Y', '5': 'A1',
                    '6': 'OE', '7': 'VCCB', '8': 'B1Y'},
            'U2': {'1': 'VIN', '2': 'GND', '3': '~{CE}', '4': 'NC', '5': 'ST', '6': 'VOUT'},
        } if board == 'carrier' else {})).items():
            for pin, function in mapping.items():
                assert functions[board, ref, pin] == function, (board, ref, pin, function)
        wanted = {k: v for k, v in expected.items() if k[0] == board and not k[1].startswith('#')}
        assert set(actual) == set(wanted), ('Extracted pin set mismatch', set(actual) ^ set(wanted))
        for key, net in wanted.items():
            actual_net, pin_type = actual[key]
            if net.startswith('NC_'):
                assert 'no_connect' in pin_type, (key, net, actual[key])
                assert sum(n == actual_net for n, _ in actual.values()) == 1
            else:
                assert actual_net == net, (key, 'Net mismatch', net, actual_net)
        for r in (r for r in bom if r['board'] == board):
            comp = doc.find(f'./components/comp[@ref="{r["reference"]}"]')
            assert comp is not None, r
            assert comp.findtext('value') == r['value'], r
            assert comp.findtext('footprint') == r['footprint'], r
            assert comp.findtext('fields/field[@name="MPN"]') == r['mpn'], r
            assert (comp.find('property[@name="dnp"]') is not None) == (r['dnp']=='True'), r
            assert (comp.find('property[@name="exclude_from_bom"]') is not None) == (r['pcb_feature']=='True'), r
        for r in read_csv(HW / 'recording-pin-audit.csv'):
            if r['board'] != board:continue
            key = board,r['reference'],r['pin']
            assert functions[key] == r['function'], (key, functions[key], r)
            if r['net'] != 'NC':assert actual[key][0] == r['net'], (key,actual[key],r)
            else:assert 'no_connect' in actual[key][1], (key,actual[key])
        all_actual.update(actual)
        subprocess.run([str(CLI), 'sch', 'export', 'svg', '-b', '-o', str(HERE / 'preview'), str(sheet)], check=True)
        summary['boards'][board] = dict(erc_violations=0, extracted_pins_checked=len(actual), nets=len(doc.findall('./nets/net')))
    # Independent end-to-end checks: clock groups, stereo data pairs, LR ties,
    # transient clamp direction, and SD card / host separation across U5/U6.
    for i in range(1,9):
        assert all_actual['carrier',f'JD{i}','6'][0] == ('GND' if i%2 else '1V8_PDM')
        assert all_actual['carrier',f'JD{i}','5'][0] == 'PDM_DATA_'+'ABCD'[(i-1)//2]
        assert all_actual['carrier',f'JD{i}','3'][0] == all_actual['carrier',f'RD{i}','2'][0]
        ref='U12' if i<=4 else 'U13';pin='6' if ((i-1)//2)%2==0 else '3'
        assert all_actual['carrier',f'RD{i}','1'][0] == all_actual['carrier',ref,pin][0]
    for i in range(1,5):
        assert [all_actual['carrier',f'DA{i}',p][0] for p in ('1','2','3')] == ['GND','1V8_IO',f'ANA_IN_{i}']
    summary['manufacturer_pin_audit_rows'] = len(read_csv(HW/'recording-pin-audit.csv'))
    summary['population'] = dict(dnp=sum(r['dnp']=='True' for r in bom), pcb_features=sum(r['pcb_feature']=='True' for r in bom))
    summary['schematic_sheets'] = sum(len(json.loads((reports/(b+'-erc.json')).read_text())['sheets']) for b in summary['boards'])
    fp_dir=HERE/'preview/footprints';fp_dir.mkdir(exist_ok=True)
    subprocess.run([str(CLI),'fp','export','svg','--layers','F.Cu,F.Fab','--sketch-pads-on-fab-layers',
                    '-o',str(fp_dir),str(HERE/'ChirpArray.pretty')],check=True)
    for fp in (HERE/'ChirpArray.pretty').glob('*.kicad_mod'):
        assert ET.parse(fp_dir/(fp.stem+'.svg')).getroot().tag.endswith('svg'), fp
    summary['local_footprints_loaded_and_exported']=len(list((HERE/'ChirpArray.pretty').glob('*.kicad_mod')))
    (reports / 'checks.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
