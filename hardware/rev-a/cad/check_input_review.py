"""Check A16 against actual KiCad connectivity and generate review BOM/CPL.

No release, upload, manufacturing approval or hardware qualification is implied.
Run with KiCad's bundled Python; --native runs all six ERC/DRC checks first.
"""
import csv
import hashlib
import json
import shutil
import sys
import subprocess
from pathlib import Path

import pcbnew as p
import check_public_order as copper
from check_cost_dfm import audit
from build_input_review_candidate import OUT, SRC, read, write, CLI


def main():
    if '--native' in sys.argv:
        copper.HERE = OUT
        copper.main(revision='A16-INPUT-REVIEW')
    report = {'revision':'A16-INPUT-REVIEW','manufacturing_ready':False,
              'hardware_tested':False,'boards':{},'changed_boards':['carrier','PWR12']}
    baseline = json.loads((OUT/'reports/change-record.json').read_text())['baseline_sha256']
    for name, digest in baseline.items():
        assert hashlib.sha256((SRC/name).read_bytes()).hexdigest()==digest, ('Baseline changed',name)
    for name in copper.NAMES:
        drc = json.loads((OUT/'reports'/(name+'-drc.json')).read_text())
        erc = json.loads((OUT/'reports'/(name+'-erc.json')).read_text())
        assert not drc.get('ignored_checks')
        assert all(not drc[k] for k in ['violations','unconnected_items','schematic_parity'])
        assert not any(sheet['violations'] for sheet in erc['sheets'])
        geometry = audit(OUT,name)
        assert geometry['contact_or_overlap_count']==0,(name,geometry)
        if name=='carrier':assert not geometry['less_than_0_10_mm'], (name,geometry)
        assert geometry['footprints_back_side']==0
        assert geometry['all_vias_tented_top_bottom']
        board = p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
        box = board.GetBoardEdgesBoundingBox()
        size = [round(p.ToMM(box.GetWidth()),2),round(p.ToMM(box.GetHeight()),2)]
        assert max(size)<=120
        if name not in ['carrier','PWR12']:
            assert (OUT/(name+'.kicad_pcb')).read_bytes()==(SRC/(name+'.kicad_pcb')).read_bytes()
        geometry.update(size_mm=size,erc=0,drc=0,unconnected=0,parity=0)
        report['boards'][name]=geometry
    carrier = p.LoadBoard(str(OUT/'carrier.kicad_pcb'))
    j5 = carrier.FindFootprintByReference('J5')
    expected = {'1':'3V3_AON','2':'SWDIO','3':'GND','4':'SWCLK','5':'GND',
                '9':'GND','10':'BLE_RESET_N'}
    for pad in j5.Pads():
        n=pad.GetNumber()
        if n in expected:assert pad.GetNetname().lstrip('/')==expected[n]
        else:assert pad.GetNetname().startswith('unconnected-')
        assert tuple(p.ToMM(pad.GetSize()))==(2.62,.8)
    u23=carrier.FindFootprintByReference('U23')
    umap={'1':'1V8_PDM','2':'1V8_PDM','3':'1V8_PDM','8':'GND','9':'GND',
          '14':'GND','15':'GND','16':'1V8_IO'}
    for i,l in enumerate('ABCD'):
        umap[str(4+i)]='PDM_DATA_'+l;umap[str(13-i)]='PDM_RX_'+l
    assert {d.GetNumber():d.GetNetname().lstrip('/') for d in u23.Pads()}==umap
    report['pinout_checks']={'J5':'PASS','U23':'PASS'}
    report['baseline_sha256']={f.name:hashlib.sha256(f.read_bytes()).hexdigest()
                              for f in SRC.iterdir() if f.is_file() and f.suffix.startswith('.kicad_')}

    # Preserve validated placement corrections for every unchanged part. The
    # two new MPNs have raw KiCad rotations; JLC preview approval is still needed.
    bom=read(SRC/'BOM-candidate/carrier-BOM.csv')
    cpl=read(SRC/'BOM-candidate/carrier-CPL.csv')
    assert not any(r['Designator']=='J5' for r in cpl)
    for mpn,refs in [('CL10B104KB8NNNC',['C29','C30']),('0603WAF1003T5E',['R21','R22','R23','R24'])]:
        row=next(r for r in bom if r['Manufacturer Part Number']==mpn)
        row['Designator']+=','+','.join(refs)
    for ref,mpn,part,fp in [('U23','SN74AXC4T245PWR','C2867798','TSSOP-16_4.4x5mm_P0.65mm'),
                            ('J5','M50-3600542','C7297889','Harwin_M50-3600542')]:
        bom.append({'Comment':mpn,'Designator':ref,'Footprint':fp,
                    'Manufacturer Part Number':mpn,'LCSC Part #':part})
    pos=OUT/'reports/carrier-positions.csv'
    subprocess.run([str(CLI),'pcb','export','pos','--format','csv','--units','mm',
                    '--side','front','--use-drill-file-origin','--exclude-dnp','-o',str(pos),
                    str(OUT/'carrier.kicad_pcb')],check=True,capture_output=True)
    positions={r['Ref']:r for r in read(pos)}
    for ref in ['U23','J5','C29','C30','R21','R22','R23','R24']:
        r=positions[ref]
        cpl.append({'Designator':ref,'Mid X':r['PosX'],'Mid Y':r['PosY'],
                    'Layer':'Top','Rotation':f"{float(r['Rot'])%360:.6f}"})
    assert {ref for r in bom for ref in r['Designator'].split(',')}=={r['Designator'] for r in cpl}
    logical={r['reference']:r for r in read(OUT/'recording-bom.csv') if r['board']=='carrier'}
    for row in bom:
        for ref in row['Designator'].split(','):assert logical[ref]['mpn']==row['Manufacturer Part Number']
    for r in cpl:
        if r['Designator'] in ['J5','U23']:continue
        # Exact A15 CPL values are retained for the unchanged placements.
        assert r['Layer']=='Top'
    write(OUT/'BOM-candidate/carrier-BOM.csv',bom)
    write(OUT/'BOM-candidate/carrier-CPL.csv',cpl)
    for name in copper.NAMES:
        if name=='carrier':continue
        for suffix in ['BOM','CPL']:
            shutil.copy2(SRC/'BOM-candidate'/f'{name}-{suffix}.csv',OUT/'BOM-candidate'/f'{name}-{suffix}.csv')
    report['carrier_pcba_components']=len(cpl)
    report['unapproved_new_jlc_rotations']=['J5','U23']
    report['files_sha256']={str(f.relative_to(OUT)):hashlib.sha256(f.read_bytes()).hexdigest()
                             for f in sorted(OUT.rglob('*')) if f.is_file() and
                             (f.suffix.startswith('.kicad_') or f.suffix=='.csv')}
    (OUT/'reports/input-review-checks.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({n:{k:v for k,v in d.items() if k in ['size_mm','erc','drc','unconnected','parity','contact_or_overlap_count']}
                      for n,d in report['boards'].items()},indent=2))


if __name__=='__main__':main()
