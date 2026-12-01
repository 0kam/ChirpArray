"""Export the separate public-order candidate only after all CAD checks pass.

No upload, purchase or production approval. Run with ordinary Python 3 after
native copper validation. Reuses the existing KiCad export helpers.
"""
import csv
import json
import math
import subprocess
import zipfile
from collections import defaultdict
from pathlib import Path
import export_quote_package as old

HERE = Path(__file__).resolve().parent / 'public-order-candidate'
OUT = HERE.parent.parent / 'manufacturing' / 'public-order-candidate'
SIZES = dict(old.BOARDS, carrier=(90, 94, 4))
PART_IDS = dict(old.PART_IDS, **{
    'E73-2G4M04S1B':'C411306', 'PCF85063ATT/AJ':'C165608',
    'B2B-PH-K-S(LF)(SN)':'C131337', 'B4B-PH-K-S(LF)(SN)':'C131334',
    'B2P-VH(LF)(SN)':'C160315'})


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT/'stock-match-20260924.tsv').open() as f:
        matches=list(csv.DictReader(f,delimiter='\t'))
    assert len({r['MPN'] for r in matches})==len(matches)
    PART_IDS.update({r['MPN']:r['JLC_ID'] for r in matches})
    corrections=json.loads((OUT/'jlc-placement-corrections.json').read_text())['parts']
    parts = old.read(HERE / 'recording-bom.csv')
    # Fail closed: never create new manufacturing ZIPs from a partial route.
    native = json.loads((HERE/'reports/public-copper-checks.json').read_text())
    assert native['all_connected'] and set(native['boards']) == set(SIZES)
    for name in SIZES:
        assert old.digest(HERE/(name+'.kicad_pcb')) == native['boards'][name]['pcb_sha256']
        report = HERE/'reports'/(name+'-drc.json')
        old.run('pcb','drc','--schematic-parity','--severity-all','--format','json',
                '-o', report, HERE/(name+'.kicad_pcb'))
        d=json.loads(report.read_text())
        assert all(not d[k] for k in ('violations','unconnected_items','schematic_parity')), name
    manifest={'revision':'A13-public-order-candidate','order_ready':False,
        'stock_allocated':False,'order_placed':False,'hardware_tested':False,
        'pending':['Final placement review and manufacturing-process confirmation',
                   'Audio-DVDD shutdown and analog negative-transient protection closure',
                   'PDM clock duty-cycle and logic/timing margin closure',
                   'Final delivery-address shipping and tax (JPY approval budget prepared)',
                   'BLE supplied variant/certification documentation review',
                   'Firmware and initial programming procedure'], 'boards':{}}
    for name,(width,height,layers) in SIZES.items():
        dest=OUT/name;dest.mkdir(exist_ok=True);pcb=HERE/(name+'.kicad_pcb')
        gerber=dest/'gerber';gerber.mkdir(exist_ok=True)
        ll='F.Cu,'+('In1.Cu,In2.Cu,' if layers==4 else '')+'B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts'
        old.run('pcb','export','gerbers','--layers',ll,'--use-drill-file-origin',
                '--subtract-soldermask','-o',gerber,pcb)
        old.run('pcb','export','drill','--drill-origin','plot','--excellon-separate-th',
                '--generate-report','--report-path',dest/'drill-report.txt','-o',gerber,pcb)
        old.run('pcb','export','gerbers','--layers','F.Paste','--use-drill-file-origin',
                '-o',dest/'stencil',pcb)
        pos=dest/'positions-kicad.csv'
        # Intentionally includes THT headers; excludes off-board analog capsules
        # and copper-only features using the design BOM, not package heuristics.
        old.run('pcb','export','pos','--format','csv','--units','mm','--side','front',
                '--use-drill-file-origin','--exclude-dnp','-o',pos,pcb)
        boardparts={r['reference']:r for r in parts if r['board']==name}
        selected={k:v for k,v in boardparts.items() if v['dnp']=='False'
                  and v['pcb_feature']=='False' and k!='MA1'}
        positions={r['Ref']:r for r in old.read(pos)}
        assert set(selected)<=set(positions), (name,set(selected)-set(positions))
        cpl=[];groups=defaultdict(list)
        for ref,part in sorted(selected.items()):
            p=positions[ref];assert p['Side']=='top'
            correction=corrections.get(part['mpn'],{})
            angle=float(p['Rot']); a=math.radians(angle)
            dx=correction.get('local_x_mm',0); dy=correction.get('local_y_mm',0)
            # CPL uses y-up; local footprint offsets use KiCad's y-down frame.
            x=float(p['PosX'])+dx*math.cos(a)+dy*math.sin(a)
            y=float(p['PosY'])+dx*math.sin(a)-dy*math.cos(a)
            rotation=(angle+correction.get('rotation_ccw',0))%360
            cpl.append({'Designator':ref,'Mid X':f'{x:.6f}','Mid Y':f'{y:.6f}',
                        'Layer':'Top','Rotation':f'{rotation:.6f}'})
            groups[part['mpn'],part['footprint']].append(ref)
        old.write(dest/'CPL.csv',['Designator','Mid X','Mid Y','Layer','Rotation'],cpl)
        bom=[{'Comment':mpn,'Designator':','.join(refs),'Footprint':fp.split(':')[1],
              'Manufacturer Part Number':mpn,'LCSC Part #':PART_IDS.get(mpn,'')}
             for (mpn,fp),refs in sorted(groups.items())]
        old.write(dest/'BOM.csv',['Comment','Designator','Footprint','Manufacturer Part Number','LCSC Part #'],bom)
        omitted=[{'Designator':k,'MPN':v['mpn'],'Reason':'OFF_BOARD_CAPSULE' if k=='MA1' else 'PCB_FEATURE_OR_DNP'}
                 for k,v in boardparts.items() if k not in selected]
        old.write(dest/'not-assembled.csv',['Designator','MPN','Reason'],omitted)
        package=OUT/(name+'_A13_Gerber.zip')
        with zipfile.ZipFile(package,'w',zipfile.ZIP_DEFLATED) as z:
            for f in sorted(gerber.iterdir()):z.write(f,f.name)
        manifest['boards'][name]={'size_mm':[width,height],'layers':layers,
            'placements':len(selected),'unique_bom_rows':len(bom),
            'ids_missing':[r['Manufacturer Part Number'] for r in bom if not r['LCSC Part #']],
            'pcb_sha256':old.digest(pcb),'gerber_zip_sha256':old.digest(package),
            'bom_sha256':old.digest(dest/'BOM.csv'),'cpl_sha256':old.digest(dest/'CPL.csv')}
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps({n:{k:v for k,v in d.items() if k in ('placements','ids_missing')} for n,d in manifest['boards'].items()},indent=2))


if __name__=='__main__': main()
