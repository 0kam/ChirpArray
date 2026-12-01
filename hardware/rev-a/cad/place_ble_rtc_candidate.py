"""Place the isolated BLE/RTC study using KiCad's bundled Python.

The output is deliberately unrouted; existing release/quote CAD is untouched.
Reuse the saved carrier positions, holes and rule areas, not the old placer.
"""
import csv
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pcbnew as pcb
import wx
import build_control_schematics as sexp

APP = wx.App(False)
HERE = Path(__file__).resolve().parent
OUT = HERE/'ble-rtc-candidate'
KICAD = Path('/Applications/KiCad/KiCad.app/Contents')
CLI = KICAD/'MacOS/kicad-cli'
POSITIONS = {
    'U14':(19,8.55,0), 'U15':(31,32.5,0), 'Y1':(31,28.4,0),
    'L14':(7.3,18.61,180), 'L15':(7.6,16.8,0), 'C142':(7.3,15,180),
    'C140':(3.5,19.5,180), 'C141':(10,25,0), 'J5':(31.55,7.5,0), 'J4':(32,23.5,0),
    'R140':(14,25,0), 'R141':(18,25,0), 'R142':(22,25,0),
    'R145':(26,25,0), 'R144':(17,26.6,0), 'R146':(27,26.6,0),
    'R147':(22,26.6,0), 'C145':(31,36,0), 'U18':(38,34.5,0),
    'C148':(43.5,26.7,0),
}


def v(x,y):return pcb.VECTOR2I(pcb.FromMM(x),pcb.FromMM(y))


def main():
    tree=sexp.parse((HERE/'carrier.kicad_pcb').read_text())
    tree[:]=[x for x in tree if not (isinstance(x,list) and
        (x[0] in ('segment','via') or (x[0]=='zone' and not sexp.children(x,'keepout'))))]
    base=OUT/'carrier.kicad_pcb';base.write_text(sexp.dump(tree)+'\n')
    board=pcb.LoadBoard(str(base))
    doc=ET.parse(OUT/'reports/carrier.xml')
    components={x.attrib['ref']:x for x in doc.findall('./components/comp')}
    # ponytail: a placement-only copy avoids pretending stale traces connect
    # different module pins. Route and run full copper checks before promotion.
    for zone in list(board.Zones()):
        if zone.GetZoneName()=='BLE antenna ALL copper layers':
            outline=zone.Outline();outline.RemoveAllContours();outline.NewOutline()
            for x,y in [(5.25,-10.8),(32.75,-10.8),(32.75,-.5),(5.25,-.5)]:
                outline.Append(pcb.FromMM(x),pcb.FromMM(y))
            zone.SetZoneName('E73 antenna and 5mm exterior clearance: all copper layers')
    netcodes=board.GetNetsByNetcode()
    nets={n.GetNetname():n for n in netcodes.values()}
    pininfo={}
    for net in doc.findall('./nets/net'):
        name=net.attrib['name'].replace('/', '{slash}') if net.attrib['name'].startswith('unconnected-') else net.attrib['name']
        if name not in nets:
            nets[name]=pcb.NETINFO_ITEM(board,name);board.Add(nets[name])
        for node in net.findall('node'):
            pininfo[node.attrib['ref'],node.attrib['pin']]=(nets[name],node.attrib)
    for fp in list(board.GetFootprints()):
        ref=fp.GetReference()
        if ref.startswith('H'):continue
        if ref not in components:board.Remove(fp);continue
        comp=components[ref];lib,name=comp.findtext('footprint').split(':')
        if ref in ('U14','U15'):
            path=fp.GetPath();board.Remove(fp)
            fp=pcb.FootprintLoad(str(OUT/'ChirpArray.pretty' if lib=='ChirpArray'
                else KICAD/'SharedSupport/footprints'/(lib+'.pretty')),name)
            board.Add(fp);fp.SetReference(ref);fp.SetPath(path);fp.SetFPID(pcb.LIB_ID(lib,name))
        fp.SetValue(comp.findtext('value'));fp.SetField('MPN',comp.findtext('fields/field[@name="MPN"]'))
        fp.SetField('Datasheet',comp.findtext('datasheet') or '')
        for name in ('MPN','Datasheet'):fp.GetField(name).SetVisible(False)
        fp.Value().SetVisible(False)
        if ref in POSITIONS:
            x,y,angle=POSITIONS[ref];fp.SetOrientationDegrees(angle);fp.SetPosition(v(x,y))
        fp.Reference().SetLayer(pcb.F_Fab);fp.Reference().SetPosition(fp.GetPosition())
        fp.Reference().SetTextSize(v(.65,.65));fp.Reference().SetTextThickness(pcb.FromMM(.1))
        if ref=='J5':
            for item in fp.GraphicalItems():
                if isinstance(item,pcb.PCB_SHAPE) and item.GetShape()==pcb.SHAPE_T_CIRCLE:
                    item.SetCenter(v(31.55,3.2));item.SetEnd(v(31.75,3.2))
        for pad in fp.Pads():
            if not pad.GetNumber():continue
            net,info=pininfo[ref,pad.GetNumber()];pad.SetNet(net)
            pad.SetPinFunction(info.get('pinfunction',''));pad.SetPinType(info.get('pintype',''))
    for item in list(board.GetDrawings()):
        if not isinstance(item,pcb.PCB_TEXT):continue
        text=item.GetText()
        if 'BLE ANTENNA' in text:
            item.SetText('E73 ANTENNA: 5.8mm OVERHANG / NO METAL');item.SetPosition(v(50,-4))
        elif 'carrier / A-routing' in text:item.SetText('carrier / A12 BLE-RTC STUDY')
        elif 'PARTIAL ROUTING' in text:item.SetText('PLACEMENT ONLY - NOT FOR FABRICATION')
        elif text=='MAIN / AON':board.Remove(item)
    board.SetFileName(str(OUT/'carrier.kicad_pcb'))
    pcb.SaveBoard(str(OUT/'carrier.kicad_pcb'),board)
    rows=[]
    for fp in board.GetFootprints():
        if fp.GetReference().startswith('H'):continue
        x,y=pcb.ToMM(fp.GetPosition())
        rows.append(dict(reference=fp.GetReference(),x_mm=x,y_mm=y,
            rotation_deg=fp.GetOrientationDegrees(),footprint=fp.GetFPID().GetUniStringLibId()))
    with (OUT/'placement.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    subprocess.run([str(CLI),'pcb','drc','--schematic-parity','--severity-all','--format','json',
        '-o',str(OUT/'reports/carrier-drc.json'),str(OUT/'carrier.kicad_pcb')],check=True)
    result=json.loads((OUT/'reports/carrier-drc.json').read_text())
    print(json.dumps({k:len(result[k]) for k in ('violations','unconnected_items','schematic_parity')}))
    assert not result['violations'] and not result['schematic_parity'], 'Placement study failed DRC/parity'
    assert not result.get('ignored_checks'), 'Do not ignore DRC checks'
    (OUT/'reports/placement-checks.json').write_text(json.dumps({
        'revision':'A12-BLE-RTC-STUDY', 'placement_drc_violations':0,
        'schematic_parity_violations':0, 'unconnected_items':len(result['unconnected_items']),
        'board_mm':[90,80], 'board_plus_ble_body_mm':[90,85.8], 'antenna_overhang_mm':5.8,
        'routed':False, 'manufacturing_ready':False},indent=2)+'\n')
    subprocess.run([str(CLI),'pcb','export','svg','--layers','F.Cu,F.SilkS,F.Fab,Edge.Cuts,Dwgs.User',
        '--mode-single','--fit-page-to-board','--exclude-drawing-sheet','-o',
        str(OUT/'preview/placement.svg'),str(OUT/'carrier.kicad_pcb')],check=True)


if __name__=='__main__':main()
