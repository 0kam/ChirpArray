"""Validate MP34 native CAD, footprint geometry, connectivity and DFM.

Run with KiCad bundled Python; --native refreshes ERC/DRC/netlist.
This does not establish electrical compatibility or approve production.
"""
import csv
import hashlib
import json
import subprocess
import sys
import xml.etree.ElementTree as ET

import pcbnew as p
import check_public_order as native
import check_pcb_placement as copper
from check_cost_dfm import audit
from build_mp34_candidate import NAME, CLI, csvfile
from build_a21_review_response import MP_OUT as OUT


def main():
    if '--native' in sys.argv:
        native.HERE = OUT
        native.cli(NAME)
    drc=json.loads((OUT/'reports'/f'{NAME}-drc.json').read_text())
    erc=json.loads((OUT/'reports'/f'{NAME}-erc.json').read_text())
    assert not drc.get('ignored_checks')
    assert all(not drc[k] for k in ['violations','unconnected_items','schematic_parity'])
    assert all(not sheet['violations'] for sheet in erc['sheets'])
    b=p.LoadBoard(str(OUT/(NAME+'.kicad_pcb')))
    doc=ET.parse(OUT/'reports'/f'{NAME}.xml')
    expected={(n.attrib['ref'],n.attrib['pin']):net.attrib['name'] for net in doc.findall('./nets/net') for n in net.findall('node')}
    actual={(f.GetReference(),pad.GetNumber()):pad.GetNetname() for f in b.GetFootprints() if not f.GetReference().startswith('H') for pad in f.Pads() if pad.GetNumber()}
    assert actual==expected
    logical={(r['reference'],r['pin']):'/'+r['net'] for r in csv.DictReader((OUT/'recording-nets.csv').open(encoding='utf-8-sig'))}
    assert logical==expected
    ud=b.FindFootprintByReference('UD1')
    pads=list(ud.Pads()); assert len(pads)==8
    pinmap={'1':'/1V8_PDM','2':'/LR_SEL','3':'/PDM_CLK','4':'/MIC_DATA','5':'/GND'}
    for pad in pads: assert pad.GetNetname()==pinmap[pad.GetNumber()]
    # Independent top-view coordinates from ST DS12698 Fig12.
    for n,xy in {'1':(9.45,5.675),'2':(9.45,4.325),'3':(8.55,4.325),'4':(8.55,5.675)}.items():
        pad=next(pad for pad in pads if pad.GetNumber()==n)
        assert tuple(pad.GetPosition())==tuple(copper.vec(*xy))
        assert tuple(pad.GetSize())==tuple(copper.vec(.4,.95))
    assert all(pad.GetAttribute()==p.PAD_ATTRIB_SMD for pad in pads)
    geometry=audit(OUT,NAME)
    assert geometry['footprints_back_side']==0
    assert geometry['contact_or_overlap_count']==0
    assert not geometry['less_than_0_10_mm']
    box=b.GetBoardEdgesBoundingBox()
    assert p.ToMM(box.GetWidth())<18.1 and p.ToMM(box.GetHeight())<18.1
    c=copper.all_copper_checks(b)
    # Native package positions: JLC rotations still need its own placement preview.
    parts={'JD0':('BM06B-GHS-TBT(LF)(SN)','C189892'),
           'UD1':('MP34DT06JTR','C503097'),
           'CD1':('CL10B105KP8NNNC','C95843'),
           'CD2':('CC0603KRX7R9BB104','C14663'),
           'RD0':('0603WAF1000T5E','C22775')}
    folder=OUT/'BOM-candidate';folder.mkdir(exist_ok=True)
    bom=[];cpl=[]
    for ref,(mpn,lcsc) in parts.items():
        f=b.FindFootprintByReference(ref);assert f.GetFieldText('MPN')==mpn
        bom.append({'Comment':mpn,'Designator':ref,'Footprint':f.GetFPID().GetLibItemName(),'Manufacturer Part Number':mpn,'LCSC Part #':lcsc})
        x,y=p.ToMM(f.GetPosition())
        cpl.append({'Designator':ref,'Mid X':f'{x:.6f}','Mid Y':f'{18-y:.6f}','Layer':'Top','Rotation':f'{f.GetOrientationDegrees():.6f}'})
    csvfile(folder/f'{NAME}-BOM.csv',bom);csvfile(folder/f'{NAME}-CPL-UNCONFIRMED.csv',cpl)
    result={'revision':'A21-CLAUDE-RESPONSE-MP34','native_checks':'PASS','erc':0,'drc':0,'unconnected':0,'parity':0,
            'manufacturing_ready':False,'hardware_tested':False,'jlc_rotation_verified':False,
            'footprint_reference':'ST DS12698 Rev3 Fig1 (bottom view), Fig11, Fig12 (PCB top view)',
            'geometry':geometry,'copper':c,'nominal_size_mm':[18,18],
            'limitations':['A16 AXC input has zero specified DC noise margin with MP34.',
                           'Routed clock/DATA, shared-bus loading and channel mapping require prototype measurement.',
                           'Standard PCBA, MSL3, top-port picking and stencil inspection pending.',
                           'No upload, quote, order or manufacturing approval.']}
    result['sha256']={str(f.relative_to(OUT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(OUT.rglob('*')) if f.is_file() and f.suffix in ['.kicad_pcb','.kicad_sch','.kicad_mod','.csv']}
    (OUT/'reports/mp34-checks.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['copper','sha256']},indent=2))


if __name__=='__main__':main()
