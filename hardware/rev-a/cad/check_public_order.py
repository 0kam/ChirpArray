"""Validate the isolated public-order CAD with native KiCad and copper checks.

Run with KiCad's bundled Python. Does not authorize or place an order.
"""
import hashlib
import csv
import json
import subprocess
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import pcbnew as p
import check_pcb_placement as existing

HERE=Path(__file__).resolve().parent/'public-order-candidate'
CLI=existing.CLI
NAMES=existing.NAMES


def cli(name):
    report=HERE/'reports';source=HERE/(name+'.kicad_sch');board=HERE/(name+'.kicad_pcb')
    for args in [
        ['sch','erc','--format','json','--severity-all','--exit-code-violations','-o',report/(name+'-erc.json'),source],
        ['sch','export','netlist','--format','kicadxml','-o',report/(name+'.xml'),source],
        ['pcb','drc','--schematic-parity','--severity-all','--format','json','-o',report/(name+'-drc.json'),board]]:
        subprocess.run([str(CLI),*map(str,args)],check=True,capture_output=True)
    d=json.loads((report/(name+'-drc.json')).read_text())
    assert not d.get('ignored_checks')
    assert all(not d[k] for k in ('violations','unconnected_items','schematic_parity')),(name,d)


def main(revision='A13-public-order-candidate', analog_shunt=False):
    with ThreadPoolExecutor(max_workers=3) as pool:list(pool.map(cli,NAMES))
    report={'revision':revision,'all_connected':False,'order_ready':False,
            'hardware_tested':False,'boards':{}}
    rows=[];boards={};netrows=list(csv.DictReader((HERE/'recording-nets.csv').open(encoding='utf-8-sig')))
    for name in NAMES:
        b=p.LoadBoard(str(HERE/(name+'.kicad_pcb')));boards[name]=b
        doc=ET.parse(HERE/'reports'/(name+'.xml'))
        expected={(n.attrib['ref'],n.attrib['pin']):net.attrib['name'] for net in doc.findall('./nets/net') for n in net.findall('node')}
        logical={(r['reference'],r['pin']):r['net'] for r in netrows if r['board']==name and not r['reference'].startswith('#')}
        assert set(expected)==set(logical)
        for key,net in logical.items():assert net==expected[key].lstrip('/') or (net.startswith('NC_') and expected[key].startswith('unconnected-')),(name,key,net,expected[key])
        comps={c.attrib['ref']:c for c in doc.findall('./components/comp')};actual={}
        for f in b.GetFootprints():
            ref=f.GetReference()
            if ref.startswith('H'):continue
            c=comps[ref]
            assert f.GetFPID().GetUniStringLibId()==c.findtext('footprint')
            assert f.GetValue()==c.findtext('value')
            assert f.GetFieldText('MPN')==c.findtext('fields/field[@name="MPN"]')
            assert f.GetLayer()==p.F_Cu
            for pad in f.Pads():
                if pad.GetNumber():actual[ref,pad.GetNumber()]=existing.real_net(pad.GetNetname())
            x,y=p.ToMM(f.GetPosition());rows.append(dict(board=name,reference=ref,x_mm=x,y_mm=y,
                rotation_deg=f.GetOrientationDegrees(),footprint=f.GetFPID().GetUniStringLibId()))
        assert actual==expected,(name,'PCB/extracted net mismatch')
        report['boards'][name]=dict(components=len(comps),electrical_pins=len(expected),
            pcb_sha256=hashlib.sha256((HERE/(name+'.kicad_pcb')).read_bytes()).hexdigest(),
            tracks_and_vias=len(list(b.GetTracks())),copper=existing.all_copper_checks(b))
        pro=json.loads((HERE/(name+'.kicad_pro')).read_text())
        assert not pro['board']['design_settings']['drc_exclusions']
        assert all(v!='ignore' for v in pro['board']['design_settings']['rule_severities'].values())
    report['carrier_sd']=existing.sd_power_checks(boards['carrier'])
    report['power']=existing.power_checks(boards['PWR12'])
    report['guard']=existing.input_guard_checks(boards, analog_shunt=analog_shunt)
    report['reserve']=existing.reserve_checks(boards['PWR12'])
    # Keep the existing Spresense/hole/mechanical references unchanged.
    b=boards['carrier'];baseline=p.LoadBoard(str(HERE.parent/'carrier.kicad_pcb'))
    for f in baseline.GetFootprints():
        if f.GetReference()=='J1' or f.GetReference().startswith('H'):
            nf=b.FindFootprintByReference(f.GetReference());assert nf.GetPosition()==f.GetPosition()
            assert nf.GetOrientationDegrees()==f.GetOrientationDegrees(),(f.GetReference(),'Mechanical orientation changed')
            assert nf.GetLayer()==f.GetLayer(),(f.GetReference(),'Mechanical side changed')
    # Sony EXT1 top view: USB toward the bottom, odd contacts on the right.
    # Check actual contact coordinates; preserving only the footprint origin
    # would miss a rotated or renumbered replacement library footprint.
    j1=b.FindFootprintByReference('J1')
    contacts={'1':(13.44,68.9),'2':(10.36,68.9),
              '99':(13.44,49.3),'100':(10.36,49.3)}
    for number,xy in contacts.items():
        pads=[a for a in j1.Pads() if a.GetNumber()==number]
        assert len(pads)==1 and tuple(pads[0].GetPosition())==tuple(existing.vec(*xy)),('J1 contact orientation',number)
    report['spresense_contact_coordinates_mm']=contacts
    assert not any(t.GetLayer()==p.In1_Cu for t in b.GetTracks() if not isinstance(t,p.PCB_VIA))
    report['all_connected']=True
    with (HERE/'placement.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (HERE/'reports/public-copper-checks.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({n:{k:v for k,v in d.items() if k!='copper'} for n,d in report['boards'].items()},indent=2))


if __name__=='__main__':main()
