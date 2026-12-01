"""Check A18 physical connectivity and assembly geometry, not analog operation.

Run with KiCad Python. Keeps the A16/A17 default checks unchanged.
"""
import hashlib
import json
import subprocess
from collections import defaultdict
from pathlib import Path
import pcbnew as p
import wx
import check_public_order as native
from check_cost_dfm import audit
from build_input_review_candidate import read, write, CLI

HERE = Path(__file__).resolve().parent
OUT = HERE/'low-loss-candidate'


def assembly_review():
    """Regenerate local review BOM/CPL; new part rotations remain unapproved."""
    dest=OUT/'BOM-candidate';dest.mkdir(exist_ok=True)
    ids={}
    for path in (HERE/'input-review-candidate/BOM-candidate').glob('*-BOM.csv'):
        for row in read(path):ids[row['Manufacturer Part Number']]=row['LCSC Part #']
    ids.update({'0603WAF1001T5E':'C21190','0603WAF1203T5E':'C25808','TMUX1112PWR':'C2877031'})
    parts=read(OUT/'recording-bom.csv');summary={}
    for name in native.NAMES:
        b=p.LoadBoard(str(HERE/'input-review-candidate'/(name+'.kicad_pcb')))
        now=p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
        baseline=read(HERE/'input-review-candidate/BOM-candidate'/f'{name}-BOM.csv')
        baseline_cpl={r['Designator']:r for r in read(HERE/'input-review-candidate/BOM-candidate'/f'{name}-CPL.csv')}
        selected={r['reference']:r for r in parts if r['board']==name and r['dnp']=='False' and r['pcb_feature']=='False' and r['reference']!='MA1'}
        pos=OUT/'reports'/f'{name}-positions.csv'
        subprocess.run([str(CLI),'pcb','export','pos','--format','csv','--units','mm','--side','front',
                        '--use-drill-file-origin','--exclude-dnp','-o',str(pos),str(OUT/(name+'.kicad_pcb'))],check=True,capture_output=True)
        raw={r['Ref']:r for r in read(pos)}
        groups=defaultdict(list);cpl=[]
        for ref,part in sorted(selected.items()):
            assert ref in raw and raw[ref]['Side']=='top'
            groups[part['mpn'],part['footprint']].append(ref)
            if ref in baseline_cpl:
                # Every retained component keeps its original position/angle;
                # reuse the previously recorded JLC origin/rotation corrections.
                before=b.FindFootprintByReference(ref);after=now.FindFootprintByReference(ref)
                assert before.GetPosition()==after.GetPosition()
                assert before.GetOrientationDegrees()==after.GetOrientationDegrees()
                cpl.append(baseline_cpl[ref])
            else:
                r=raw[ref];cpl.append({'Designator':ref,'Mid X':r['PosX'],'Mid Y':r['PosY'],
                                      'Layer':'Top','Rotation':f"{float(r['Rot'])%360:.6f}"})
        bom=[{'Comment':mpn,'Designator':','.join(refs),'Footprint':fp.split(':')[1],
              'Manufacturer Part Number':mpn,'LCSC Part #':ids[mpn]}
             for (mpn,fp),refs in sorted(groups.items())]
        assert {ref for r in bom for ref in r['Designator'].split(',')}=={r['Designator'] for r in cpl}
        write(dest/f'{name}-BOM.csv',bom);write(dest/f'{name}-CPL.csv',cpl)
        old_mpns={r['Manufacturer Part Number'] for r in baseline}
        new_mpns={r['Manufacturer Part Number'] for r in bom}
        summary[name]={'placements_before':len(baseline_cpl),'placements_after':len(cpl),
                       'mpns_added':sorted(new_mpns-old_mpns),'mpns_removed':sorted(old_mpns-new_mpns),
                       'new_raw_CPL_refs':sorted(set(selected)-set(baseline_cpl)),
                       'BOM_sha256':hashlib.sha256((dest/f'{name}-BOM.csv').read_bytes()).hexdigest(),
                       'CPL_sha256':hashlib.sha256((dest/f'{name}-CPL.csv').read_bytes()).hexdigest()}
    (OUT/'reports/assembly-delta.json').write_text(json.dumps({'status':'LOCAL_REVIEW_ONLY',
       'JLC_preview_approved':False,'boards':summary},indent=2)+'\n')


def main():
    app = wx.App(False)
    native.HERE = OUT
    native.main('A18-LOW-LOSS-STUDY', analog_shunt=True)
    b = p.LoadBoard(str(OUT/'carrier.kicad_pcb'))
    fps = {f.GetReference():f for f in b.GetFootprints()}
    expected = {1:'MIC_SWITCH_EN_N',16:'MIC_SWITCH_EN_N',9:'MIC_SWITCH_EN_N',8:'MIC_SWITCH_EN_N',
                2:'ANA_IN_1',15:'ANA_IN_2',10:'ANA_IN_3',7:'ANA_IN_4',
                3:'GND',14:'GND',11:'GND',6:'GND',5:'GND',13:'5V_SYS'}
    actual = {int(pad.GetNumber()):pad.GetNetname().lstrip('/') for pad in fps['U24'].Pads()}
    assert all(actual[n]==net for n,net in expected.items())
    assert all(actual[n].startswith('unconnected-') for n in (4,12))
    assert fps['U24'].GetFieldText('MPN')=='TMUX1112PWR'
    assert fps['R20'].GetValue()=='120k'
    assert fps['R20'].GetFieldText('MPN')=='0603WAF1203T5E'
    assert fps['R25'].GetValue()=='1k'
    assert fps['R25'].GetFieldText('MPN')=='0603WAF1001T5E'
    for ref,expected_pins in {'U9':{'1':'5V_SYS','2':'GND','3':'AN_PWR','4':'CT_AN','5':'QOD_AN','6':'5V_AN'},
                              'R25':{'1':'QOD_AN','2':'5V_AN'}}.items():
        assert {pad.GetNumber():pad.GetNetname().lstrip('/') for pad in fps[ref].Pads()}==expected_pins
    logical_bom={r['reference']:r for r in read(OUT/'recording-bom.csv') if r['board']=='carrier'}
    for i in range(1,5):
        assert 'RB'+str(i) not in fps
        ref='DA'+str(i)
        assert fps[ref].IsDNP() and logical_bom[ref]['dnp']=='True'
        for prefix,value in [('RA','1k'),('CA','1uF'),('CB','1uF'),('CF','1nF')]:
            assert fps[prefix+str(i)].GetValue()==value
    report = {'revision':'A18-LOW-LOSS-STUDY','manufacturing_ready':False,
              'electrically_qualified':False,'U24_pin_map':actual,'boards':{}}
    for name in native.NAMES:
        row = audit(OUT,name)
        assert row['contact_or_overlap_count']==0,(name,row)
        assert row['all_vias_tented_top_bottom'] and row['footprints_back_side']==0
        # The pre-existing PWR12 0.08 mm gap is reported, not silently waived.
        if name=='carrier':assert row['minimum_mask_bbox_to_via_hole_mm']>=.1
        row['pcb_sha256']=hashlib.sha256((OUT/(name+'.kicad_pcb')).read_bytes()).hexdigest()
        report['boards'][name]=row
    change = json.loads((OUT/'reports/change-record.json').read_text())
    for name,digest in change['baseline_sha256'].items():
        if name.endswith(('.kicad_pcb','.kicad_sch')):
            assert hashlib.sha256((HERE/'input-review-candidate'/name).read_bytes()).hexdigest()==digest
    (OUT/'reports/low-loss-cad-checks.json').write_text(json.dumps(report,indent=2)+'\n')
    assembly_review()
    print('A18 CAD checks passed; electrical adoption and manufacturing package remain incomplete.')


if __name__=='__main__':main()
