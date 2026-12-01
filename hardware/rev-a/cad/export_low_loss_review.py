"""Export seven checked boards for review only, without production approval.

Run both native candidate checkers first. Reuse their BOM/CPL mappings and the
existing KiCad export helper. Output remains HOLD while electrical gates are open.
"""
import json
import shutil
import zipfile
from pathlib import Path
import export_quote_package as old

HERE=Path(__file__).resolve().parent
OUT=HERE.parent/'manufacturing/low-loss-candidate'
BASE=HERE/'low-loss-candidate'
MP34=HERE/'pdm-comparison-candidate'
BOARDS=dict(old.BOARDS,carrier=(100,94,4),**{'PDM-MP34':(18,18,2)})


def main():
    physical=json.loads((BASE/'reports/low-loss-cad-checks.json').read_text())
    assembly=json.loads((BASE/'reports/assembly-delta.json').read_text())
    mp=json.loads((MP34/'reports/mp34-checks.json').read_text())
    assert mp['native_checks']=='PASS'
    manifest={'revision':'A18-LOW-LOSS-STUDY','status':'REVIEW_WORK_IN_PROGRESS',
              'design_adopted':False,'order_ready':False,'hardware_tested':False,
              'boards':{},'source_sha256':{},'output_sha256':{}}
    for name,(width,height,layers) in BOARDS.items():
        src=MP34 if name=='PDM-MP34' else BASE
        pcb=src/(name+'.kicad_pcb')
        if name=='PDM-MP34':
            for rel,digest in mp['sha256'].items():assert old.digest(src/rel)==digest,rel
        else:
            assert old.digest(pcb)==physical['boards'][name]['pcb_sha256']
        report=json.loads((src/'reports'/f'{name}-drc.json').read_text())
        assert not report.get('ignored_checks')
        assert not any(report[k] for k in ('violations','unconnected_items','schematic_parity'))
        erc=json.loads((src/'reports'/f'{name}-erc.json').read_text())
        assert all(not s['violations'] for s in erc['sheets'])
        dest=OUT/name;dest.mkdir(parents=True,exist_ok=True)
        bom=src/'BOM-candidate'/f'{name}-BOM.csv'
        cpl=src/'BOM-candidate'/f'{name}-CPL{"-UNCONFIRMED" if name=="PDM-MP34" else ""}.csv'
        if name!='PDM-MP34':
            assert old.digest(bom)==assembly['boards'][name]['BOM_sha256']
            assert old.digest(cpl)==assembly['boards'][name]['CPL_sha256']
        parts=old.read(bom);positions=old.read(cpl)
        refs=[r for p in parts for r in p['Designator'].split(',')]
        assert len(refs)==len(set(refs))==len(positions)
        assert set(refs)=={p['Designator'] for p in positions}
        assert all(p['LCSC Part #'] for p in parts)
        selected={p['reference'] for p in old.read(src/'recording-bom.csv')
                  if p['board']==name and p.get('dnp','False')=='False'
                  and p.get('pcb_feature','False')=='False' and p['reference']!='MA1'}
        assert set(refs)==selected
        if name=='carrier':assert not set(refs)&{'DA1','DA2','DA3','DA4'}
        shutil.copy2(bom,dest/'BOM.csv');shutil.copy2(cpl,dest/'CPL-REVIEW.csv')
        gerber=dest/'gerber';gerber.mkdir(exist_ok=True)
        ll='F.Cu,'+('In1.Cu,In2.Cu,' if layers==4 else '')+'B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts'
        old.run('pcb','export','gerbers','--layers',ll,'--use-drill-file-origin',
                '--subtract-soldermask','-o',gerber,pcb)
        old.run('pcb','export','drill','--drill-origin','plot','--excellon-separate-th',
                '--generate-report','--report-path',dest/'drill-report.txt','-o',gerber,pcb)
        old.run('pcb','export','gerbers','--layers','F.Paste','--use-drill-file-origin',
                '-o',dest/'stencil',pcb)
        old.run('sch','export','pdf','--no-background-color','-o',dest/'schematic.pdf',src/(name+'.kicad_sch'))
        old.run('pcb','export','svg','--layers','Edge.Cuts,F.Fab','--mode-single',
                '--black-and-white','--fit-page-to-board','--exclude-drawing-sheet','-o',dest/'top.svg',pcb)
        archive=dest/(name+'_A18_REVIEW_Gerber.zip')
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
            for f in sorted(gerber.iterdir()):z.write(f,f.name)
        with zipfile.ZipFile(archive) as z:assert z.testzip() is None
        manifest['boards'][name]={'size_mm':[width,height],'layers':layers,
            'placements':len(refs),'pcb_sha256':old.digest(pcb),'CPL_factory_approved':False,
            'source_directory':str(src.relative_to(HERE.parent))}
        for f in src.rglob('*'):
            if f.is_file() and (f.suffix in {'.kicad_pcb','.kicad_sch','.kicad_mod','.kicad_sym','.csv','.json'}
                               or f.name in {'fp-lib-table','sym-lib-table'}):
                manifest['source_sha256'][str(f.relative_to(HERE.parent))]=old.digest(f)
        for f in dest.rglob('*'):
            if f.is_file():manifest['output_sha256'][str(f.relative_to(OUT))]=old.digest(f)
    # Hash the supporting narrative and calculation code as well as CAD.
    # This remains a work-in-progress snapshot, not a final release manifest.
    support=list(OUT.glob('*.md'))+list(HERE.glob('calculate_a18_*.py'))
    support += [HERE.parent/'current-goal.md',HERE/'low-loss-input-study.md',
                HERE/'normal-shutdown-control-study.md',
                HERE/'calculate_pdm_receiver.py',HERE/'calculate_low_loss_input.py',
                HERE/'calculate_power_guard.py',Path(__file__).resolve()]
    manifest['support_sha256']={str(p.relative_to(HERE.parent)):old.digest(p) for p in sorted(support)}
    (OUT/'review-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps({'boards':{n:v['placements'] for n,v in manifest['boards'].items()},
                      'status':manifest['status'],'order_ready':False},indent=2))


if __name__=='__main__':main()
