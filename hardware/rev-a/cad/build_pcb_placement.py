"""Initial, UNROUTED PCB placement. Run with KiCad's bundled Python.

Uses the actual exported schematic XML, not a second connectivity definition.
Default refuses to overwrite boards; --overwrite is for deliberate regeneration.
"""
import argparse
import csv
import json
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
import pcbnew as pcb
import wx
APP = wx.App(False)

HERE = Path(__file__).resolve().parent
KICAD = Path('/Applications/KiCad/KiCad.app/Contents')
CLI = KICAD / 'MacOS/kicad-cli'
LIBS = KICAD / 'SharedSupport/footprints'
BOARDS = {'carrier': (90, 80, 4), 'PWR12': (50, 38, 4),
          'PDM-mic': (18, 18, 2), 'A-PUI': (32, 24, 2),
          'A-CMC': (32, 24, 2), 'A-EM272': (32, 24, 2)}
# Coordinates in mm from top left; positive rotation is KiCad's counterclockwise.
# ponytail: explicit placement, no auto-placer; refine in KiCad for routing/stackup.
POSITIONS = {
 'carrier': {
  'J1':(11.9,59.1,90), 'U14':(12,8.3), 'J5':(24,8.5),
  'L14':(4.5,15), 'L15':(4.5,13), 'C142':(4.5,11),
  'C141':(4.5,17), 'C140':(4.5,20), 'Y1':(9,19),
  'C143':(9.5,22), 'C144':(13.5,22), 'R140':(17,18),
  'R141':(17,20), 'R142':(17,22), 'R145':(17,24), 'R149':(12,25),
  'J2':(3,24), 'J4':(23,21), 'U15':(30,30), 'C145':(30,33),
  'R146':(30,26), 'R147':(34,23.5), 'U17':(36,29), 'C147':(36,26),
  'U18':(36,34), 'C148':(36,37), 'R148':(41,29),
  'U16':(34,43), 'C146':(34,40), 'C149':(30,37),
  'U2':(42,35), 'C150':(42,32.5), 'C151':(42,38),
  'Q1':(50,42), 'Q2':(55,42), 'R143':(45,42), 'R144':(45,44.5),
  'R150':(50,45.5), 'R151':(55,45.5),
  'U5':(33,50), 'U6':(42,50), 'U7':(36,58), 'J3':(36,71),
  'C10':(32,54), 'C11':(42,54), 'C12':(31,58), 'C13':(41,58),
  'C14':(41,61), 'C15':(45.5,71), 'R9':(46,57),
  'U3':(53,69), 'L3':(56.5,69), 'C3':(51,65.5), 'C4':(59,65.5),
  'C5':(60,69.5), 'R3':(52,72), 'R4':(52,74),
  'U4':(53,58), 'C6':(52,55), 'C7':(53,61), 'C8':(57,60.5), 'R5':(57,55),
  'U8':(60,74), 'C9':(60,77), 'R6':(64.5,72), 'R7':(64.5,74), 'R8':(64.5,76),
  'U9':(61,36), 'C16':(57,33), 'C17':(65,33), 'C18':(60,39), 'R15':(65,39),
  'U10':(50,33), 'C19':(46,33), 'C20':(54,30), 'C21':(54,35.5), 'R16':(49,37),
  'U11':(62,47), 'C22':(62,43), 'R17':(69,39), 'SW1':(80,32),
  'U20':(60,58), 'U21':(64.5,57), 'U22':(64.5,61.5),
  'C26':(60.5,62), 'C27':(60.5,55.8), 'C28':(64.5,64.5),
  'U19':(60.5,53), 'C25':(53,52), 'R19':(53,54), 'R20':(64.5,53),
  'U12':(51,25), 'U13':(73,25), 'C23':(51,28), 'C24':(70,28), 'R18':(61,28),
 },
 'PWR12': {
  'J101':(5,10), 'F101':(16,8), 'Q101':(22,8), 'D101':(21,14),
  'D102':(27,8), 'R103':(24.5,10.7),
  'U101':(31,13), 'C101':(29,17), 'C102':(35,17), 'C103':(28.5,11,90),
  'C104':(33,9.5,90), 'C105':(27,14), 'L101':(35.625,15),
  'C106':(44.5,9), 'C107':(44.5,13), 'C108':(44.5,16.5),
  'R101':(36,20), 'R102':(32,20), 'R120':(28,20), 'J102':(43,21),
  'U102':(23,28), 'C120':(28,24), 'C121':(28,27), 'C122':(19.5,23),
  'C123':(18,29.5), 'C124':(31.5,26), 'C125':(31.5,33.5), 'R121':(18,32),
  'L102':(17.5,26,180), 'C126':(12.5,26), 'C127':(12.5,29),
  'R122':(28.5,29.5), 'R123':(28.5,32.5), 'J103':(36,32),
  'D103':(16,14.5), 'R107':(38,6.5),
  'C130':(3.3,18.5), 'C131':(8.3,18.5), 'C132':(13.3,18.5), 'C133':(18.3,18.5), 'C134':(6,26), 'C135':(3.3,22.0), 'C136':(8.3,22.0), 'C137':(13.3,22.0), 'C138':(18.3,22.0), 'C139':(23.3,22.0),
  'U103':(36,25.5), 'C109':(36,28.5), 'R104':(32,22.5), 'R108':(35.4,22.5),
  'R105':(32,25.5), 'R106':(40,27.2),
 },
 'PDM-mic': {'JD0':(9,13), 'UD1':(9,5), 'CD1':(13.5,6.5,90), 'RD0':(4.5,6.5,90)},
 'analog': {
  'JA0':(25,18.5), 'MA1':(4.5,8), 'UA1':(14,9), 'UA2':(25,5), 'UA3':(9,18),
  'C1':(29,5,90), 'C2':(21,5,90), 'C3':(5,18,90), 'C4':(13,18,90),
  'R1':(9,14), 'C5':(4.5,12), 'RL1':(8.3,8,90), 'C6':(10.5,8,90),
  'R2':(10.5,4.5), 'R3':(19,9), 'R4':(18,14), 'R5':(18,16.5),
  'C7':(17,21), 'R6':(14,13), 'R7':(18,12), 'JP1':(14,5), 'C8':(18,6.5),
 }
}
for i in range(1,9):
    POSITIONS['carrier'][f'JD{i}']=(40+13*((i-1)%4),9+9*((i-1)//4))
for i,xy in enumerate([(46.5,23),(46.5,25),(55.5,23),(55.5,25),(68.5,23),(68.5,25),(77.5,23),(77.5,25)],1):
    POSITIONS['carrier'][f'RD{i}']=xy
for i in range(1,5):
    y=42+10*(i-1)
    for ref,x,dy,angle in [('JA',83,0,90),('RA',77,0,90),('CA',74,0,90),('DA',69,3,0),('RB',69,0,0)]:
        POSITIONS['carrier'][ref+str(i)]=(x,y+dy,angle)
HOLES = {'carrier': [(3,6.5,2.2),(87,6.5,2.2),(87.5,78,2.2),(3,77,2.2),
                     (9,32,2.1),(25.6,32,2.1),(9,78,2.1),(25.6,78,2.1)],
         'PWR12': [(3,3,2.2),(47,3,2.2),(3,35,2.2),(47,35,2.2)],
         'PDM-mic': [(3,2.5,2.2),(15,2.5,2.2)],
         'analog': [(3,3,2.2),(29,12,2.2)]}


def v(x,y): return pcb.VECTOR2I(pcb.FromMM(x),pcb.FromMM(y))
def layers(*ids):
    s=pcb.LSET()
    for n in ids:s.AddLayer(n)
    return s

def line(b,a,z,layer=pcb.Edge_Cuts,width=.05):
    s=pcb.PCB_SHAPE();s.SetShape(pcb.SHAPE_T_SEGMENT);s.SetStart(v(*a));s.SetEnd(v(*z))
    s.SetLayer(layer);s.SetWidth(pcb.FromMM(width));b.Add(s)
def rect(b,box,layer=pcb.Dwgs_User):
    x0,y0,x1,y1=box
    pts=[(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
    for a,z in zip(pts,pts[1:]+pts[:1]):line(b,a,z,layer)
def label(b,text,x,y,size=1,layer=pcb.Dwgs_User):
    t=pcb.PCB_TEXT(b);t.SetText(text);t.SetPosition(v(x,y));t.SetTextSize(v(size,size))
    t.SetTextThickness(pcb.FromMM(.15));t.SetLayer(layer);b.Add(t)
def keepout(b,name,box,cu=True,parts=False,front=False):
    z=pcb.ZONE(b);z.SetIsRuleArea(True);z.SetZoneName(name)
    z.SetLayerSet(layers(pcb.F_Cu) if front else layers(pcb.F_Cu,pcb.B_Cu,*([pcb.In1_Cu,pcb.In2_Cu] if b.GetCopperLayerCount()==4 else [])))
    z.SetDoNotAllowTracks(cu);z.SetDoNotAllowVias(cu);z.SetDoNotAllowZoneFills(cu)
    z.SetDoNotAllowPads(cu or parts);z.SetDoNotAllowFootprints(parts)
    x0,y0,x1,y1=box;ol=z.Outline();ol.NewOutline()
    for x,y in [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]:ol.Append(pcb.FromMM(x),pcb.FromMM(y))
    b.Add(z);rect(b,box);return z

def subtract(box,cut):
    x0,y0,x1,y1=box;a,b,c,d=cut
    a,b,c,d=max(x0,a),max(y0,b),min(x1,c),min(y1,d)
    if a>=c or b>=d:return [box]
    return [r for r in [(x0,y0,x1,b),(x0,d,x1,y1),(x0,b,a,d),(c,b,x1,d)] if r[0]<r[2] and r[1]<r[3]]

def build(name,overwrite):
    path=HERE/(name+'.kicad_pcb')
    if path.exists() and not overwrite:raise SystemExit(f'{path.name} exists; edit it directly or explicitly use --overwrite')
    xml=HERE/'reports'/(name+'.xml')
    subprocess.run([str(CLI),'sch','export','netlist','--format','kicadxml','-o',str(xml),str(HERE/(name+'.kicad_sch'))],check=True,capture_output=True)
    doc=ET.parse(xml);b=pcb.BOARD();w,h,nlayers=BOARDS[name]
    b.SetCopperLayerCount(nlayers);b.GetDesignSettings().SetBoardThickness(pcb.FromMM(1.6))
    b.SetFileName(str(path));b.GetDesignSettings().SetAuxOrigin(v(0,h));b.GetDesignSettings().SetGridOrigin(v(0,0))
    rect(b,(0,0,w,h),pcb.Edge_Cuts)
    rootid=re.search(r'\(uuid "([^"]+)"', (HERE/(name+'.kicad_sch')).read_text())[1]
    netmap={};pinnets={};pininfo={}
    for n in doc.findall('./nets/net'):
        netname=n.attrib['name'];netname=netname.replace('/', '{slash}') if netname.startswith('unconnected-') else netname
        net=pcb.NETINFO_ITEM(b,netname);b.Add(net);netmap[n.attrib['name']]=net
        for p in n.findall('node'):
            key=p.attrib['ref'],p.attrib['pin'];pinnets[key]=net;pininfo[key]=p.attrib
    mapping=POSITIONS['analog'] if name.startswith('A-') else POSITIONS[name]
    csvrows=[]
    for c in doc.findall('./components/comp'):
        ref=c.attrib['ref'];lib,fpname=c.findtext('footprint').split(':')
        f=pcb.FootprintLoad(str(HERE/'ChirpArray.pretty' if lib=='ChirpArray' else LIBS/(lib+'.pretty')),fpname)
        assert f is not None,(name,ref,fpname)
        b.Add(f);f.SetReference(ref);f.SetValue(c.findtext('value'));f.SetFPID(pcb.LIB_ID(lib,fpname))
        f.SetPath(pcb.KIID_PATH('/'+rootid+c.find('sheetpath').attrib['tstamps']+c.findtext('tstamps')))
        f.SetField('MPN',c.findtext('fields/field[@name="MPN"]'))
        f.GetField('MPN').SetVisible(False)
        f.SetField('Datasheet',c.findtext('datasheet') or '')
        f.GetField('Datasheet').SetVisible(False)
        f.SetField('Description',c.findtext('fields/field[@name="Description"]') or '')
        f.GetField('Description').SetVisible(False)
        f.SetSheetname(c.find('sheetpath').attrib['names'])
        f.SetDNP(c.find('property[@name="dnp"]') is not None)
        if c.find('property[@name="exclude_from_bom"]') is not None:
            f.SetAttributes(f.GetAttributes() | pcb.FP_EXCLUDE_FROM_BOM | pcb.FP_EXCLUDE_FROM_POS_FILES)
        xy=mapping[ref];x,y=xy[:2];angle=xy[2] if len(xy)==3 else 0
        f.SetPosition(v(x,y));f.SetOrientationDegrees(angle)
        for pad in f.Pads():
            if pad.GetNumber():
                key=ref,pad.GetNumber();pad.SetNet(pinnets[key])
                pad.SetPinFunction(pininfo[key].get('pinfunction',''))
                pad.SetPinType(pininfo[key].get('pintype',''))
        f.Value().SetVisible(False)
        # References on fab stay legible without filling dense silk with labels.
        if any(isinstance(g,pcb.PCB_TEXT) and g.GetText() in ('${REFERENCE}','%R') for g in f.GraphicalItems()):f.Reference().SetVisible(False)
        f.Reference().SetLayer(pcb.F_Fab);f.Reference().SetPosition(v(x,y))
        f.Reference().SetTextAngle(pcb.EDA_ANGLE());f.Reference().SetTextSize(v(.65,.65));f.Reference().SetTextThickness(pcb.FromMM(.10))
        csvrows.append(dict(board=name,reference=ref,x_mm=x,y_mm=y,rotation_deg=angle,side='F',footprint=c.findtext('footprint')))
    for i,(x,y,d) in enumerate(HOLES['analog'] if name.startswith('A-') else HOLES[name],1):
        f=pcb.FOOTPRINT(b);f.SetReference('H'+str(i));f.SetValue(f'NPTH {d} mm');f.SetAttributes(pcb.FP_BOARD_ONLY|pcb.FP_EXCLUDE_FROM_BOM|pcb.FP_EXCLUDE_FROM_POS_FILES)
        b.Add(f);f.SetPosition(v(x,y))
        p=pcb.PAD(f);p.SetAttribute(pcb.PAD_ATTRIB_NPTH);p.SetShape(pcb.PAD_SHAPE_CIRCLE)
        p.SetSize(v(d,d));p.SetDrillSize(v(d,d));ls=pcb.LSET(pcb.LSET.AllCuMask());ls.AddLayer(pcb.F_Mask);ls.AddLayer(pcb.B_Mask);p.SetLayerSet(ls);p.SetPosition(v(x,y));f.Add(p)
        f.Reference().SetVisible(False);f.Value().SetVisible(False)
        # M2 hardware envelope is a proposed 4 mm diameter, not a fastener spec.
        s=pcb.PCB_SHAPE(f);s.SetShape(pcb.SHAPE_T_CIRCLE);s.SetCenter(v(x,y));s.SetEnd(v(x+2,y))
        s.SetLayer(pcb.F_CrtYd);s.SetWidth(pcb.FromMM(.05));f.Add(s)
    if name=='carrier':
        # Main-board TOP VIEW. DXF: center (4.9,20.9) from lower-left.
        # Thus carrier center=(7+4.9,30+50-20.9). No x mirroring.
        rect(b,(7,30,27.6,80));label(b,'SPRESENSE',19.8,45,.9)
        label(b,'3.0 mm stack',20,48,.65);label(b,'USB',17,76,1)
        blocked=[(7,30,27.6,80)]
        exceptions=[(9.4,47.2,14.4,71)]+[(x-2.1,y-2.1,x+2.1,y+2.1) for x,y,d in HOLES[name][4:]]
        for ex in exceptions:blocked=[r for box in blocked for r in subtract(box,ex)]
        for i,box in enumerate(blocked):
            keepout(b,f'Spresense underside {i}: no F pads',box,False,False,True).SetDoNotAllowPads(True)
        keepout(b,'BLE antenna ALL copper layers',(0,0,90,4.1),True)
        gnss=[(7,27.5,27.6,34)]
        for ex in exceptions[1:]:gnss=[r for box in gnss for r in subtract(box,ex)]
        for i,box in enumerate(gnss):keepout(b,f'GNSS provisional clearance {i}',box,True)
        label(b,'BLE ANTENNA - NO METAL',49,2,1)
        rect(b,(7,80,27.6,92));label(b,'USB cable access',17.3,88,1)
        rect(b,(27.8,79.4,44.2,94));label(b,'SD access',36,89,1)
        label(b,'MAIN / AON',24,18,.7)
        for i in range(1,9):
            x,y=mapping[f'JD{i}'][:2];label(b,f'PDM{i} '+('L' if i%2 else 'R'),x,y-3.8,.8,pcb.F_SilkS)
        for i in range(1,5):label(b,f'A{i}',87.8,42+10*(i-1),.8,pcb.F_SilkS)
    elif name=='PDM-mic':
        # The acoustic hole remains open through all layers; copper ring is outside.
        keepout(b,'Acoustic bore: all layers',(8.65,3.97,9.35,4.67),True).SetDoNotAllowPads(False)
        # On the back, reserve a 6 mm acoustic vent / gasket seating area.
        z=keepout(b,'Back acoustic vent seating',(6,1.32,12,7.32),True,True)
        z.SetLayerSet(layers(pcb.B_Cu));z.SetDoNotAllowPads(False)
        label(b,'SOUND: BACK',9,8.5,.7)
    label(b,name+' / A-placement-1',w/2,h+3,1)
    label(b,'UNROUTED - NOT FOR FABRICATION',w/2,h+5.5,.8)
    pcb.SaveBoard(str(path),b)
    # SaveBoard creates project defaults; retain explicit constraints after saving.
    pro=HERE/(name+'.kicad_pro');settings=json.loads(pro.read_text())
    for cls in settings['net_settings']['classes']:
        if cls['name']=='Default':cls.update(clearance=.127,track_width=.2,via_diameter=.6,via_drill=.3)
    settings['board']['design_settings']['rules'].update(min_clearance=.127,min_copper_edge_clearance=.25,
        min_hole_clearance=.25,min_track_width=.127,min_via_diameter=.5,min_through_hole_diameter=.25)
    for key,value in settings['board']['design_settings']['rule_severities'].items():
        if value=='ignore':settings['board']['design_settings']['rule_severities'][key]='warning'
    pro.write_text(json.dumps(settings,indent=2)+'\n')
    return csvrows

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--overwrite',action='store_true');args=ap.parse_args()
    if not args.overwrite:
        assert not any((HERE/(n+'.kicad_pcb')).exists() for n in BOARDS),'Boards exist; no files changed'
    rows=[]
    for n in BOARDS:rows.extend(build(n,args.overwrite))
    with (HERE/'placement.csv').open('w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(rows[0]));wr.writeheader();wr.writerows(rows)
    print(f'Created {len(BOARDS)} UNROUTED boards; {len(rows)} schematic components.')
