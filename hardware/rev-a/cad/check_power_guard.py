"""Check A17 study CAD and export unapproved BOM/CPL. Run with KiCad Python.

--native refreshes six independent ERC, DRC and schematic netlists. Passing
connectivity checks does not approve the analog bias or power-off protection.
"""
import csv,hashlib,json,sys,subprocess,xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import wx,pcbnew as p
import check_public_order as native
import check_pcb_placement as copper
from check_cost_dfm import audit
from build_input_review_candidate import read,write,CLI
from build_power_guard_candidate import OUT,SRC

def main():
    app=wx.App(False)
    if '--native' in sys.argv:
        native.HERE=OUT
        with ThreadPoolExecutor(max_workers=3) as pool:list(pool.map(native.cli,native.NAMES))
    record=json.loads((OUT/'reports/change-record.json').read_text())
    for f,h in record['baseline_sha256'].items():assert hashlib.sha256((SRC/f).read_bytes()).hexdigest()==h,('Baseline changed',f)
    logical=read(OUT/'recording-nets.csv');bomrows=read(OUT/'recording-bom.csv')
    report={'revision':'A17-POWER-GUARD','manufacturing_ready':False,'hardware_tested':False,'analog_adoption':'HOLD: DC-bias loading and high-gain headroom unresolved','boards':{}}
    catalog={}
    for f in (SRC/'BOM-candidate').glob('*-BOM.csv'):
        for row in read(f):catalog[row['Manufacturer Part Number']]=row['LCSC Part #']
    catalog.update({'ADG4612BRUZ-REEL7':'C207399','TXU0101DBVR':'C7136368','0603WAF1502T5E':'C22809','0603WAF4702T5E':'C25819'})
    (OUT/'BOM-candidate').mkdir(exist_ok=True)
    for name in native.NAMES:
        d=json.loads((OUT/'reports'/f'{name}-drc.json').read_text());e=json.loads((OUT/'reports'/f'{name}-erc.json').read_text())
        assert not d['ignored_checks'] and not any(d[k] for k in ['violations','unconnected_items','schematic_parity'])
        assert not any(sh['violations'] for sh in e['sheets'])
        b=p.LoadBoard(str(OUT/(name+'.kicad_pcb')));doc=ET.parse(OUT/'reports'/f'{name}.xml')
        expected={(n.attrib['ref'],n.attrib['pin']):net.attrib['name'] for net in doc.findall('./nets/net') for n in net.findall('node')}
        actual={(f.GetReference(),pad.GetNumber()):copper.real_net(pad.GetNetname()) for f in b.GetFootprints() if not f.GetReference().startswith('H') for pad in f.Pads() if pad.GetNumber()}
        assert actual==expected,(name,'PCB net mismatch')
        table={(r['reference'],r['pin']):r['net'] for r in logical if r['board']==name and not r['reference'].startswith('#')}
        assert set(table)==set(expected)
        for key,n in table.items():assert n==expected[key].lstrip('/') or(n.startswith('NC_') and expected[key].startswith('unconnected-'))
        g=audit(OUT,name);assert not g['contact_or_overlap_count'];assert g['footprints_back_side']==0 and g['all_vias_tented_top_bottom']
        if name=='carrier':assert not g['less_than_0_10_mm'],g['less_than_0_10_mm']
        box=b.GetBoardEdgesBoundingBox();size=[p.ToMM(box.GetWidth())-.05,p.ToMM(box.GetHeight())-.05];assert max(size)<120.001
        if name not in ['carrier','PWR12']:assert (OUT/(name+'.kicad_pcb')).read_bytes()==(SRC/(name+'.kicad_pcb')).read_bytes()
        model={r['reference']:r for r in bomrows if r['board']==name}
        oldcpl={r['Designator']:r for r in read(SRC/'BOM-candidate'/f'{name}-CPL.csv')}
        old=p.LoadBoard(str(SRC/(name+'.kicad_pcb')))
        positions=OUT/'reports'/f'{name}-positions.csv'
        subprocess.run([str(CLI),'pcb','export','pos','--format','csv','--units','mm','--side','front','--use-drill-file-origin','--exclude-dnp','-o',str(positions),str(OUT/(name+'.kicad_pcb'))],check=True,capture_output=True)
        pos={r['Ref']:r for r in read(positions)};bom=[];cpl=[]
        for comp in doc.findall('./components/comp'):
            ref=comp.attrib['ref'];f=b.FindFootprintByReference(ref);mpn=comp.findtext('fields/field[@name="MPN"]')
            assert f.GetFieldText('MPN')==mpn==model[ref]['mpn']
            assert f.GetValue()==comp.findtext('value') and f.GetFPID().GetUniStringLibId()==comp.findtext('footprint')
            # Preserve baseline DNP/hand-assembly exclusions.
            if ref not in oldcpl and old.FindFootprintByReference(ref):continue
            assert mpn in catalog,(name,ref,mpn)
            bom.append({'Comment':mpn,'Designator':ref,'Footprint':f.GetFPID().GetLibItemName(),'Manufacturer Part Number':mpn,'LCSC Part #':catalog[mpn]})
            if ref in oldcpl:
                of=old.FindFootprintByReference(ref);assert of.GetPosition()==f.GetPosition() and of.GetOrientationDegrees()==f.GetOrientationDegrees()
                cpl.append(oldcpl[ref])
            else:
                q=pos[ref];cpl.append({'Designator':ref,'Mid X':q['PosX'],'Mid Y':q['PosY'],'Layer':'Top','Rotation':q['Rot']})
        assert {r['Designator'] for r in bom}=={r['Designator'] for r in cpl}
        write(OUT/'BOM-candidate'/f'{name}-BOM.csv',bom);write(OUT/'BOM-candidate'/f'{name}-CPL-UNCONFIRMED.csv',cpl)
        report['boards'][name]={'erc':0,'drc':0,'unconnected':0,'parity':0,'size_nominal_mm':size,'geometry':g,'copper':copper.all_copper_checks(b),'pcba_components':len(bom)}
        if name=='carrier':
            for ref in ['J1']+[f.GetReference() for f in old.GetFootprints() if f.GetReference().startswith('H')]:
                assert b.FindFootprintByReference(ref).GetPosition()==old.FindFootprintByReference(ref).GetPosition()
            maps={'U24':{'1':'ANA_GUARD_ON_5V','2':'ANA_IN_1','3':'ANA_RAW_1','4':'GND','5':'GND','6':'ANA_RAW_4','7':'ANA_IN_4','8':'ANA_GUARD_ON_5V','9':'ANA_GUARD_ON_5V','10':'ANA_IN_3','11':'ANA_RAW_3','13':'5V_SYS','14':'ANA_RAW_2','15':'ANA_IN_2','16':'ANA_GUARD_ON_5V'},'U26':{'1':'1V8_IO','2':'GND','3':'ANA_GUARD_ON_IO','4':'ANA_GUARD_ON_5V','5':'1V8_IO','6':'5V_SYS'}}
            for ref,pins in maps.items():
                for pad in b.FindFootprintByReference(ref).Pads():
                    if pad.GetNumber() in pins:assert pad.GetNetname().lstrip('/')==pins[pad.GetNumber()]
            for i in range(1,5):
                for ref,value in [(f'RA{i}','15k'),(f'RPD{i}','47k'),(f'RI{i}','4.7k'),(f'RBU{i}','1k'),(f'RBL{i}','1k'),(f'CB{i}','47uF')]:assert b.FindFootprintByReference(ref).GetValue()==value
        if name=='PWR12':
            for i in range(130,150):
                fp=b.FindFootprintByReference('C'+str(i));assert fp.GetFieldText('MPN')=='CL32B226KAJNNNE'
                assert {pad.GetNumber():pad.GetNetname().lstrip('/') for pad in fp.Pads()}=={'1':'VIN_RESERVE','2':'GND'}
    report['sha256']={str(f.relative_to(OUT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in OUT.rglob('*') if f.is_file() and (f.suffix.startswith('.kicad_') or f.suffix=='.csv')}
    (OUT/'reports/power-guard-checks.json').write_text(json.dumps(report,indent=2)+'\n')
    record['routed']=True;record['static_checks']='PASS';record['analog_adoption']=report['analog_adoption'];record['changes']=[c.replace('100k ADC','47k ADC') for c in record['changes']];(OUT/'reports/change-record.json').write_text(json.dumps(record,indent=2)+'\n')
    print(json.dumps({n:{k:v for k,v in d.items() if k not in ['geometry','copper']} for n,d in report['boards'].items()},indent=2))
if __name__=='__main__':main()
