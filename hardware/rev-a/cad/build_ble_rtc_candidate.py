"""Build an isolated E73/PCF85063 carrier study; never export ordering files.

Uses the existing schematic authoring code and checks unchanged connectivity
against the saved A-routing-11 tables. Run with ordinary Python 3.
"""
import copy
import csv
import json
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import build_control_schematics as b
import build_recording_schematics as r

HERE = Path(__file__).resolve().parent
OUT = HERE / 'ble-rtc-candidate'
E73 = 'https://www.cdebyte.com/pdf-down.aspx?id=2984'
RTC = 'https://www.nxp.com/docs/en/data-sheet/PCF85063A.pdf'
REMOVED = {'C143', 'C144', 'R149', '#FLG04'}


def main():
    OUT.mkdir(exist_ok=True)
    shutil.copytree(HERE/'ChirpArray.pretty', OUT/'ChirpArray.pretty', dirs_exist_ok=True)
    for name in ('sym-lib-table', 'fp-lib-table', 'carrier.kicad_pro'):
        shutil.copy2(HERE/name, OUT/name)
    b.HERE = r.HERE = OUT
    r.main()
    # Preserve procurement changes made after the original schematic authoring.
    for row in b.read_csv(HERE/'recording-bom.csv'):
        d = b.PARTS[row['board'], row['reference']]
        for key in ('value', 'mpn', 'footprint', 'source'):
            d[key] = row[key]
    b.add_stock('E73', 'RF_Module', 'E73-2G4M04S-52832')
    b.custom_ic('PCF85063ATT', [
        (1,'OSCI','input',-15.24,5.08,0), (2,'OSCO','output',-15.24,-5.08,0),
        (3,'INT','open_collector',15.24,-5.08,180),
        (4,'VSS','power_in',0,-17.78,90), (5,'SDA','bidirectional',15.24,0,180),
        (6,'SCL','input',15.24,5.08,180), (7,'CLKOUT','output',15.24,-10.16,180),
        (8,'VDD','power_in',0,17.78,270)], height=25.4)
    b.PARTS['carrier','U14'].update(symbol='E73', value='E73-2G4M04S1B',
        mpn='E73-2G4M04S1B', footprint='ChirpArray:E73_2G4M04S1B_Study', source=E73,
        ref_pos=(110.49,40.64,110.49,43.18))
    b.PARTS['carrier','U15'].update(symbol='PCF85063ATT', value='PCF85063ATT',
        mpn='PCF85063ATT/AJ', footprint='Package_SO:TSSOP-8_3x3mm_P0.65mm', source=RTC,
        ref_pos=(241.3,48.26,241.3,50.8))
    mapping = {0:'GND',1:'GND',2:'GND',6:'RTC_SCL',7:'RTC_SDA',12:'BLE_DEC4',
        13:'BLE_DCC',15:'GND',16:'3V3_AON',21:'RTC_INT_N',22:'BLE_TX',23:'BLE_RX',
        26:'BLE_RUN_DATA',27:'BLE_RUN_CLK',28:'MAIN_RUN',29:'BLE_LINK_EN',
        36:'BLE_RESET_N',37:'SWCLK',38:'SWDIO',42:'GND',43:'GND'}
    b.NETS['carrier','U14'] = {str(n):mapping.get(n, f'NC_U14_{n}') for n in range(44)}
    b.NETS['carrier','U15'] = dict(zip(map(str,range(1,9)),
        ['RTC_OSCI','RTC_OSCO','RTC_INT_N','GND','RTC_SDA','RTC_SCL','NC_U15_CLKOUT','3V3_AON']))
    b.NETS['carrier','Y1'] = {'1':'RTC_OSCI', '2':'RTC_OSCO'}
    b.PARTS['carrier','Y1'].update(x=175.26, y=63.5)
    for ref in REMOVED:
        del b.PARTS['carrier',ref]
        del b.NETS['carrier',ref]
    changed = REMOVED | {'U14','U15','Y1'}
    baseline = {(x['board'],x['reference'],x['pin']):x['net']
                for x in b.read_csv(HERE/'recording-nets.csv')}
    actual = {(bo,ref,pin):net for (bo,ref),pins in b.NETS.items() if (bo,ref) in b.PARTS
              for pin,net in pins.items()}
    unchanged = lambda k: not (k[0]=='carrier' and k[1] in changed)
    assert {k:v for k,v in baseline.items() if unchanged(k)} == {
        k:v for k,v in actual.items() if unchanged(k)}, 'Unexpected connectivity change'
    # Existing KiCad pad numbering matches the manufacturer's top view. The
    # study land extends 1.1 mm on each side of the castellated edge.
    fp = b.parse((b.KICAD/'footprints/RF_Module.pretty/E73-2G4M04S.kicad_mod').read_text())
    fp[1] = 'E73_2G4M04S1B_Study'
    for pad in b.children(fp,'pad'):
        n = int(pad[1]); at = b.child(pad,'at'); size = b.child(pad,'size')
        if 16 <= n <= 27:
            size[1:] = [b.Atom('.9'), b.Atom('2.2')]
        else:
            size[1:] = [b.Atom('2.2'), b.Atom('.9')]
    for item in fp:
        if not isinstance(item,list):continue
        layers=b.children(item,'layer')
        if layers and layers[0][1]=='F.SilkS':layers[0][1]='F.Fab'
        if layers and layers[0][1]=='F.CrtYd':
            for point in b.children(item,'start')+b.children(item,'end'):
                point[1]=b.Atom('10.1' if float(point[1])>0 else '-10.1')
                if float(point[2])>0:point[2]=b.Atom('15.7')
    fp.append(b.parse('(fp_circle (center -10.5 -7.72) (end -10.3 -7.72) '
        '(stroke (width .1) (type solid)) (fill solid) (layer "F.SilkS"))'))
    (OUT/'ChirpArray.pretty/E73_2G4M04S1B_Study.kicad_mod').write_text(b.dump(fp)+'\n')
    swd=OUT/'ChirpArray.pretty/SWD_Pogo_2x03_P2.54mm.kicad_mod'
    swd.write_text(swd.read_text().replace('(center -2.7 -2.54) (end -2.5 -2.54)',
                                        '(center 0 -4.3) (end .2 -4.3)'))
    r.write_all()
    # Keep the study limited to the carrier; all other boards retain their
    # existing routed designs and quote packages.
    for name in ('PWR12','PDM-mic','A-PUI','A-CMC','A-EM272'):
        for suffix in ('.kicad_sch','.kicad_pro'):
            (OUT/(name+suffix)).unlink()
    for name in ('recording-bom.csv','recording-nets.csv'):
        rows = [x for x in b.read_csv(OUT/name) if x['board']=='carrier']
        with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    for path in OUT.glob('carrier*.kicad_sch'):
        text=path.read_text().replace('A-recording-1','A12-study')
        text=text.replace('2026-09-09','2026-09-23').replace('01  MDBT42Q / LF crystal / SWD',
            '01  E73 / internal LF crystal / SWD')
        path.write_text(text)
    reports=OUT/'reports';reports.mkdir(exist_ok=True)
    cli=b.KICAD.parent/'MacOS/kicad-cli'
    subprocess.run([str(cli),'sch','erc','--format','json','--severity-all',
        '--exit-code-violations','-o',str(reports/'carrier-erc.json'),str(OUT/'carrier.kicad_sch')],check=True)
    subprocess.run([str(cli),'sch','export','netlist','--format','kicadxml',
        '-o',str(reports/'carrier.xml'),str(OUT/'carrier.kicad_sch')],check=True)
    doc=ET.parse(reports/'carrier.xml')
    extracted={(node.attrib['ref'],node.attrib['pin']):net.attrib['name']
               for net in doc.findall('./nets/net') for node in net.findall('node')}
    for (bo,ref,pin),net in actual.items():
        if bo!='carrier' or b.PARTS[bo,ref]['virtual']:continue
        got=extracted[ref,pin]
        assert got==net or (net.startswith('NC_') and got.startswith('unconnected-')),(ref,pin,net,got)
    for row in b.read_csv(OUT/'recording-bom.csv'):
        lib,name=row['footprint'].split(':')
        p=(OUT/'ChirpArray.pretty' if lib=='ChirpArray' else b.KICAD/'footprints'/(lib+'.pretty'))/(name+'.kicad_mod')
        pads={x[1] for x in b.children(b.parse(p.read_text()),'pad') if x[1]}
        assert pads==set(b.NETS['carrier',row['reference']]),row['reference']
    (reports/'schematic-checks.json').write_text(json.dumps({
        'revision':'A12-BLE-RTC-STUDY', 'erc_violations':0,
        'unrelated_connectivity_unchanged':True, 'symbol_footprint_pin_sets_match':True,
        'extracted_pins':len(extracted), 'hardware_tested':False,
        'manufacturing_ready':False},indent=2)+'\n')
    subprocess.run([str(cli),'sch','export','svg','-b','-o',str(OUT/'preview'),
                    str(OUT/'carrier.kicad_sch')],check=True)


if __name__=='__main__':main()
