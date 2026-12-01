"""Check saved PCB connectivity, placement, PDM/PWR12, carrier SD and AON circuits.

Run with KiCad's bundled Python. Does not regenerate or route any PCB.
All boards must have no unconnected items; this is a static CAD check only.
"""
import csv
import heapq
import json
import subprocess
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import pcbnew as pcb
import wx

HERE=Path(__file__).resolve().parent
CLI=Path('/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli')
NAMES=('carrier','PWR12','PDM-mic','A-PUI','A-CMC','A-EM272')
SIZES={'carrier':(90,80,4),'PWR12':(50,38,4),'PDM-mic':(18,18,2),
       'A-PUI':(32,24,2),'A-CMC':(32,24,2),'A-EM272':(32,24,2)}
APP=wx.App(False)


def mm(v):return pcb.ToMM(v)
def vec(x,y):return pcb.VECTOR2I(pcb.FromMM(x),pcb.FromMM(y))
def xybox(b):return (*mm(b.GetPosition()),*mm(b.GetEnd()))
def overlap(a,b):return a[0]<b[2] and b[0]<a[2] and a[1]<b[3] and b[1]<a[3]
def courtyards(f):
    ls=pcb.LSET();ls.AddLayer(pcb.F_CrtYd)
    return xybox(f.GetLayerBoundingBox(ls))
def close(got,expected):assert all(abs(a-b)<.00001 for a,b in zip(got,expected)),(got,expected)
def real_net(s):return s.replace('{slash}','/')


def cli_check(name):
    path=HERE/(name+'.kicad_pcb');report=HERE/'reports'/(name+'-routing-drc.json')
    # Run all severities and parity; do NOT filter unconnected errors or exclusions.
    subprocess.run([str(CLI),'pcb','drc','--schematic-parity','--severity-all','--format','json','-o',str(report),str(path)],check=True,capture_output=True)
    d=json.loads(report.read_text())
    assert not d['violations'],(name,d['violations'])
    assert not d['schematic_parity'],(name,d['schematic_parity'])
    assert not d.get('ignored_checks'),(name,'DRC checks were ignored')
    assert not d['unconnected_items'],(name,d['unconnected_items'])
    preview=HERE/'preview/pcb';preview.mkdir(exist_ok=True)
    for side in (('front','F.Cu,F.SilkS,F.Fab,Edge.Cuts,Dwgs.User'),
                 *([('back','B.Cu,B.Mask,Edge.Cuts,Dwgs.User')] if name in NAMES else []),
                 *([('in1','In1.Cu,Edge.Cuts'),('in2','In2.Cu,Edge.Cuts')] if name in ('PWR12','carrier') else [])):
        fn=preview/(name+('-'+side[0] if side[0]!='front' else '')+'.svg')
        subprocess.run([str(CLI),'pcb','export','svg','--layers',side[1],'--mode-single',
                        '--fit-page-to-board','--exclude-drawing-sheet','-o',str(fn),str(path)],check=True,capture_output=True)
        assert ET.parse(fn).getroot().tag.endswith('svg')
    return len(d['unconnected_items'])


def overview(unconnected):
    ns='http://www.w3.org/2000/svg';ET.register_namespace('',ns)
    root=ET.Element('{'+ns+'}svg',{'width':'1600','height':'1120','viewBox':'0 0 1600 1120'})
    ET.SubElement(root,'{'+ns+'}rect',{'width':'1600','height':'1120','fill':'white'})
    def text(t,x,y,size=24,color='#203040'):
        e=ET.SubElement(root,'{'+ns+'}text',{'x':str(x),'y':str(y),'font-size':str(size),
                       'font-family':'Hiragino Sans, sans-serif','fill':color});e.text=t
    text('ChirpArray Rev.A ｜ 全6基板の配線・接続確認',40,56,36)
    text(f'全6基板：未配線{unconnected}件 ／ 試作発注に向けた製造レビュー中',40,101,25)
    for name,title,x,y,w,h in [
        ('carrier','主基板 90 × 80 mm / 4層',40,180,840,747),
        ('PWR12','電源基板 50 × 38 mm / 4層',950,180,560,426),
        ('PDM-mic','PDM 18 × 18 mm',950,706,210,210),
        ('A-PUI','アナログ 32 × 24 mm',1200,706,350,263)]:
        text(title,x,y-22,24)
        e=ET.parse(HERE/'preview/pcb'/(name+'.svg')).getroot()
        e.attrib.update(x=str(x),y=str(y),width=str(w),height=str(h))
        root.append(e)
        ET.SubElement(root,'{'+ns+'}rect',{'x':str(x),'y':str(y),'width':str(w),'height':str(h),'fill':'none','stroke':'#80909a','stroke-width':'1'})
    text('PUI / CMC / EM272：外形・端子・固定穴を共通化',950,1012,20)
    text('製造レビュー中。アナログ保護・実装仕様・調達確認は未完了。',40,1062,24,'#9d361d')
    text('各図の縮尺は異なります。PDM音孔は裏面から集音。A-routing-11 / 2026-09-21',40,1097,19)
    ET.ElementTree(root).write(HERE/'preview/pcb/routing-overview.svg',encoding='utf-8',xml_declaration=True)


def power_checks(b):
    tracks=[t for t in b.GetTracks() if not isinstance(t,pcb.PCB_VIA)]
    vias=[t for t in b.GetTracks() if isinstance(t,pcb.PCB_VIA)]
    # Keep the closest inner layer free of signal/power tracks and copper splits.
    assert not any(t.GetLayer()==pcb.In1_Cu for t in tracks)
    assert all(z.GetNetname()=='/GND' and z.GetFilledPolysList(z.GetLayer()).OutlineCount()==1 for z in b.Zones())
    for net in ('/SW_5V','/SW_AON','/BST_5V','/BST_AON'):
        assert all(t.GetLayer()==pcb.F_Cu for t in tracks if t.GetNetname()==net)
        assert not any(t.GetNetname()==net for t in vias)
    # No drill overlaps any SMD copper pad box: do not silently require filled
    # via-in-pad processing. This conservative geometry check is not a stencil DFM.
    for t in vias:
        x,y=mm(t.GetPosition());r=mm(t.GetDrill())/2
        for f in b.GetFootprints():
            for pad in f.Pads():
                if pad.GetAttribute()==pcb.PAD_ATTRIB_SMD and pad.GetNumber():
                    assert not overlap((x-r,y-r,x+r,y+r),xybox(pad.GetBoundingBox())),(f.GetReference(),pad.GetNumber(),'via drill in pad')
    thermal=[(23,26.2),(23.7,26.2),(23,29.8),(23.7,29.8),(22.4,30.6)]
    for xy in thermal:
        assert any(t.GetNetname()=='/GND' and tuple(t.GetPosition())==tuple(vec(*xy)) for t in vias),('Missing EP fanout via',xy)
    # Explicit short paths, measured from saved CAD segments. No assumed auto-route
    # length and no summation of the Kelvin-sense branch as if it carried load.
    paths={
        '5V_L101_to_J102':('/5V_EXT',1.0,[(pcb.F_Cu,[(37.6,15),(37.6,19.075),(37.725,19.2),(37.725,21),(43,21)])]),
        'VIN_C103_to_U101':('/VIN_PROTECTED',1.0,[(pcb.F_Cu,[(28.5,12.975),(28.775,13.25),(30.26,13.25)])]),
        'SW_U101_to_L101':('/SW_5V',1.0,[(pcb.F_Cu,[(31.74,13.75),(32.9,13.75),(33.4,14.25),(33.4,15)])]),
        '3V3_C127_to_J103':('/3V3_AON',.1,[(pcb.F_Cu,[(11.5,32.225),(11.5,31.4)]),
                                                (pcb.In2_Cu,[(11.5,31.4),(16,35.9),(36,35.9),(36,32)])]),
    }
    estimates={}
    for name,(net,current,sections) in paths.items():
        selected=[]
        for layer,points in sections:
            for a,z in zip(points,points[1:]):
                ends={tuple(vec(*a)),tuple(vec(*z))}
                found=[t for t in tracks if t.GetNetname()==net and t.GetLayer()==layer and {tuple(t.GetStart()),tuple(t.GetEnd())}==ends]
                assert len(found)==1,(name,a,z,'CAD route changed: update the measured path')
                selected.extend(found)
        estimates[name]={'length_mm':sum(mm(t.GetLength()) for t in selected),
                         'minimum_width_mm':min(mm(t.GetWidth()) for t in selected),'test_current_A':current,'cases':[]}
        for outer,inner,temp in [(35,35,20),(35,18,80),(25,18,80)]:
            rho=1.724e-8*(1+.00393*(temp-20))
            resistance=sum(rho*mm(t.GetLength())/(mm(t.GetWidth())*(outer if t.GetLayer() in (pcb.F_Cu,pcb.B_Cu) else inner)*1e-6) for t in selected)
            estimates[name]['cases'].append({'assumed_outer_copper_um':outer,'assumed_inner_copper_um':inner,'temperature_C':temp,
                'resistance_mohm':resistance*1000,'drop_mV':current*resistance*1000,'loss_mW':current**2*resistance*1000})
    return {'In1_signal_tracks':0,'ground_plane_contours_per_layer':1,'EP_fanout_ground_vias':thermal,
            'via_drill_SMD_pad_overlaps':0,'paths':estimates,
            'model':'DC copper only; rho20=1.724e-8 ohm m, alpha=0.00393/K assumed. Excludes pads, vias, connectors, ground return, devices, AC effects. All copper thicknesses are sensitivity assumptions, not process guarantees. Not a temperature-rise or current-rating validation.'}


def sd_power_checks(b):
    """Verify copper-connected pad groups, not just matching logical net labels."""
    b.BuildConnectivity();conn=b.GetConnectivity()
    pads=[a for f in b.GetFootprints() for a in f.Pads() if a.GetNumber()]
    tracks=list(b.GetTracks());vias=[t for t in tracks if isinstance(t,pcb.PCB_VIA)]
    pours=[z for z in b.Zones() if not z.GetIsRuleArea()]
    assert len(pours)==1 and pours[0].GetLayer()==pcb.In1_Cu
    assert pours[0].GetNetname()=='GND' and pours[0].IsFilled()
    assert pours[0].GetFilledPolysList(pcb.In1_Cu).OutlineCount()==1
    assert not any(t.GetLayer()==pcb.In1_Cu for t in tracks if not isinstance(t,pcb.PCB_VIA))
    for net in ('SD_SW','SD_VSET','CT_SD'):
        assert all(t.GetLayer()==pcb.F_Cu and not isinstance(t,pcb.PCB_VIA) for t in tracks if t.GetNetname()==net)
    for t in vias:
        x,y=mm(t.GetPosition());r=mm(t.GetDrill())/2
        for a in pads:
            if a.GetAttribute()==pcb.PAD_ATTRIB_SMD:
                assert not overlap((x-r,y-r,x+r,y+r),xybox(a.GetBoundingBox())),(a.GetParentFootprint().GetReference(),a.GetNumber(),'via drill in pad')
    owners={a.m_Uuid.AsString():f.GetReference() for f in b.GetFootprints() for a in f.Pads()}
    def key(a):return owners[a.m_Uuid.AsString()]+'.'+a.GetNumber()
    def connected(group):
        assert group
        reached={t.m_Uuid.AsString() for t in conn.GetConnectedItems(group[0])}
        reached.add(group[0].m_Uuid.AsString())
        assert all(a.m_Uuid.AsString() in reached for a in group),('Open copper group',[key(a) for a in group])
        return sorted(key(a) for a in group)
    complete_nets=['3V3_SD','1V8_SD','SD_SW','SD_VSET','SD_CARD_PWR','SD_A_PWR','CT_SD',
                   'SD_IO_EN_N','SD_DETECT_EN','CD_RAW_N','SD_CD_N']
    complete_nets += [prefix+lane for prefix in ('SD_','SD_A_','SD_CARD_')
                      for lane in ('CLK','CMD','DAT0','DAT1','DAT2','DAT3')]
    complete={net:connected([a for a in pads if a.GetNetname()==net]) for net in complete_nets}
    boundaries={}
    for net,keys in [('5V_SYS',{'U2.6','C3.1','U3.2'}),
                     ('1V8_IO',{'J1.79','C6.1','U4.1','U8.5','C9.1','R6.1','R8.1','R9.1'})]:
        group=[a for a in pads if key(a) in keys];assert len(group)==len(keys)
        assert all(a.GetNetname()==net for a in group)
        boundaries[net]=connected(group)
    refs={'J3','U3','U4','U5','U6','U7','U8','R3','R4','R5','R7'}|{'C'+str(i) for i in range(3,16)}
    grounds=[a for a in pads if a.GetNetname()=='GND' and (owners[a.m_Uuid.AsString()] in refs or key(a)=='J1.35')]
    grounded=connected(grounds)
    measures={}
    for name,net,points in [
        ('C3_to_U3_VIN','5V_SYS',[(50.775,68.25),(51.275,68.75),(52.275,68.75)]),
        ('U3_SW_to_L3','SD_SW',[(53.725,68.75),(54.5,68.75),(55.15,69)]),
        ('C4_to_U3_VOS','3V3_SD',[(55.525,64.5),(54.4,64.5),(54.4,67.575),(53.725,68.25)])]:
        selected=[]
        for a,z in zip(points,points[1:]):
            ends={tuple(vec(*a)),tuple(vec(*z))}
            found=[t for t in tracks if not isinstance(t,pcb.PCB_VIA) and t.GetNetname()==net and t.GetLayer()==pcb.F_Cu and {tuple(t.GetStart()),tuple(t.GetEnd())}==ends]
            assert len(found)==1,(name,a,z,'Review changed layout path');selected.extend(found)
        measures[name]={'length_mm':sum(mm(t.GetLength()) for t in selected),'minimum_width_mm':min(mm(t.GetWidth()) for t in selected)}
    return {'fully_connected_nets':complete,'connected_source_boundaries':boundaries,
            'connected_SD_ground_pads':grounded,'via_drill_SMD_pad_overlaps':0,
            'In1_signal_tracks':0,'In1_ground_contours':1,'local_paths':measures,
            'signal_paths':sd_signal_paths(b),
            'scope':'SD rails, six-lane bus, isolation enable and card detection copper. Main-power and AON boundaries are checked separately; microphone distribution is checked across the complete board. No powered, timing, signal-integrity or transient test.'}


def aon_checks(b):
    """Check always-on controls and explicit source/load copper boundaries."""
    b.BuildConnectivity();conn=b.GetConnectivity()
    pads={f.GetReference()+'.'+a.GetNumber():a for f in b.GetFootprints() for a in f.Pads() if a.GetNumber()}
    tracks=list(b.GetTracks())
    def connected(keys):
        group=[pads[k] for k in sorted(keys)]
        reached={t.m_Uuid.AsString() for t in conn.GetConnectedItems(group[0])}|{group[0].m_Uuid.AsString()}
        assert all(a.m_Uuid.AsString() in reached for a in group),('Open AON copper group',sorted(keys))
        return sorted(keys)
    nets=['5V_EXT','3V3_AON','RTC_VBACKUP','AON_POR_N','MAIN_RUN','MAIN_OFF',
          'DISCHARGE_5V','DISCHARGE_1V8','BLE_RUN_DATA','BLE_RUN_CLK','BLE_LINK_EN',
          'BLE_RX','BLE_TX','SPR_UART2_RX','SPR_UART2_TX','BLE_RESET_N','SWDIO','SWCLK',
          'RTC_SCL','RTC_SDA','RTC_INT_N','BLE_XL1','BLE_XL2','BLE_DCC','BLE_DEC4','BLE_LC_MID']
    complete={n:connected({k for k,a in pads.items() if a.GetNetname()==n}) for n in nets}
    boundaries={}
    for n,keys in [('5V_SYS',{'U2.3','U2.6','J1.2','J1.4','C151.1','R150.1','U3.2','C3.1'}),
                   ('1V8_IO',{'J1.79','C147.1','U16.7','R143.2','R151.1'})]:
        assert all(pads[k].GetNetname()==n for k in keys)
        boundaries[n]=connected(keys)
    refs={'U2','U14','U15','U16','U17','U18','Q1','Q2','J2','J4','J5'}
    refs|={'C'+str(i) for i in range(140,152)}|{'R'+str(i) for i in range(140,152)}
    grounds=connected({k for k,a in pads.items() if a.GetNetname()=='GND' and (k.split('.')[0] in refs or k=='J1.14')})
    local={}
    for n in ('BLE_XL1','BLE_XL2','BLE_DCC','BLE_DEC4','BLE_LC_MID'):
        tt=[t for t in tracks if t.GetNetname()==n]
        assert tt and all(not isinstance(t,pcb.PCB_VIA) and t.GetLayer()==pcb.F_Cu for t in tt)
        local[n]={'total_track_length_mm':round(sum(mm(t.GetLength()) for t in tt),4),'vias':0}
    paths={
        'J2_to_U2_VIN':('5V_EXT',[(pcb.B_Cu,[(3,24),(3,36),(5,38),(35,38)]),
                         (pcb.In2_Cu,[(35,38),(35,34),(38,31),(40.825,31),(41.225,31.4)]),
                         (pcb.F_Cu,[(41.225,31.4),(41.225,32.5),(41.1625,34.35)])]),
        'U2_VOUT_to_J1_2':('5V_SYS',[(pcb.F_Cu,[(42.8375,34.35),(44,34.35)]),
                         (pcb.B_Cu,[(44,34.35),(44,36),(40,40),(18,40),(4,54),(4,65),(7.9,68.9)]),
                         (pcb.F_Cu,[(7.9,68.9),(9.5,68.9),(10.36,68.9)])])}
    estimates={}
    for name,(n,sections) in paths.items():
        tt=[]
        for layer,points in sections:
            for a,z in zip(points,points[1:]):
                ends={tuple(vec(*a)),tuple(vec(*z))}
                found=[t for t in tracks if not isinstance(t,pcb.PCB_VIA) and t.GetNetname()==n and t.GetLayer()==layer and {tuple(t.GetStart()),tuple(t.GetEnd())}==ends]
                assert len(found)==1,(name,a,z,'Review changed power route');tt.extend(found)
        cases=[]
        for outer,inner,temp in [(35,35,20),(35,18,80),(25,18,80)]:
            rho=1.724e-8*(1+.00393*(temp-20))
            resistance=sum(rho*mm(t.GetLength())/(mm(t.GetWidth())*(outer if t.GetLayer() in (pcb.F_Cu,pcb.B_Cu) else inner)*1e-6) for t in tt)
            cases.append({'assumed_outer_copper_um':outer,'assumed_inner_copper_um':inner,'temperature_C':temp,
                          'resistance_mohm':resistance*1000,'drop_mV_at_1A':resistance*1000})
        estimates[name]={'length_mm':sum(mm(t.GetLength()) for t in tt),'minimum_width_mm':min(mm(t.GetWidth()) for t in tt),'cases':cases}
    return {'fully_connected_nets':complete,'connected_source_boundaries':boundaries,
            'connected_ground_pads':grounds,'front_only_local_nets':local,'main_power_paths':estimates,
            'model':'Power estimate is DC outgoing copper only. Assumed thickness and temperature; excludes pads, vias, connectors, devices and return. 1 A is a sensitivity case, not a qualified rating.',
            'scope':'Always-on BLE/RTC, latch/POR, UART isolation, SWD, main input/host feed and discharge copper. Microphone power distribution is checked across the complete board. No powered or firmware validation.'}


def sd_signal_paths(b):
    """Measure pad-centre routes; vias have zero planar length, not zero delay.

    These SD routes join at explicit segment endpoints. Fail if the endpoint
    graph no longer resolves a path; do not mistake total net/stub length for
    the main path. Native copper connectivity is checked separately above.
    """
    pads={f.GetReference()+'.'+a.GetNumber():a for f in b.GetFootprints() for a in f.Pads() if a.GetNumber()}
    # CAD rotations / mm conversion may differ by 1 nm at a shared endpoint.
    # 0.1 um quantisation is for length traversal only, never connectivity approval.
    def node(pos,layer):return (*(round(c/100) for c in pos),layer)
    def measure(net,start,end):
        graph={}
        track_ids=set()
        def link(a,z,length,uid,is_via=False):
            graph.setdefault(a,[]).append((z,length,uid,is_via))
            graph.setdefault(z,[]).append((a,length,uid,is_via))
        for t in b.GetTracks():
            if t.GetNetname()!=net:continue
            uid=t.m_Uuid.AsString();track_ids.add(uid)
            if isinstance(t,pcb.PCB_VIA):
                for layer in (pcb.In2_Cu,pcb.B_Cu):
                    link(node(t.GetPosition(),pcb.F_Cu),node(t.GetPosition(),layer),0,uid,True)
            else:link(node(t.GetStart(),t.GetLayer()),node(t.GetEnd(),t.GetLayer()),mm(t.GetLength()),uid)
        a=node(pads[start].GetPosition(),pcb.F_Cu);z=node(pads[end].GetPosition(),pcb.F_Cu)
        queue=[(0,a)];dist={a:0};previous={}
        while queue:
            length,u=heapq.heappop(queue)
            if length!=dist[u]:continue
            if u==z:break
            for v,edge,uid,is_via in graph.get(u,[]):
                if length+edge<dist.get(v,float('inf')):
                    dist[v]=length+edge;previous[v]=(u,uid,is_via);heapq.heappush(queue,(length+edge,v))
        assert z in dist,(net,start,end,'Update endpoint graph for changed route')
        vias=set();used=set();u=z
        while u!=a:
            prev,uid,is_via=previous[u];used.add(uid)
            if is_via:vias.add(u[:2])
            u=prev
        if net.startswith('SD_CARD_'):
            assert used==track_ids,(net,'Tracks outside card signal path',track_ids-used)
        return {'from':start,'to':end,'length_mm':round(dist[z],4),'via_positions_on_path':len(vias),
                'track_items_outside_path':len(track_ids-used)}
    paths={}
    for lane,j1,switch,host,a,u7a,u7b,j3 in [
        ('CLK',83,'U6',7,5,9,19,5),('CMD',85,'U6',4,2,4,20,3),
        ('DAT0',87,'U5',4,2,6,18,7),('DAT1',89,'U5',7,5,7,16,8),
        ('DAT2',91,'U5',9,11,1,23,1),('DAT3',93,'U5',12,14,3,22,2)]:
        result={
            'host':measure('SD_'+lane,f'J1.{j1}',f'{switch}.{host}'),
            'translator_A':measure('SD_A_'+lane,f'{switch}.{a}',f'U7.{u7a}'),
            'card':measure('SD_CARD_'+lane,f'U7.{u7b}',f'J3.{j3}')}
        result['main_planar_total_mm']=round(sum(x['length_mm'] for x in result.values()),4)
        paths[lane]=result
    assert not any(f.GetReference() in {'R10','R11','R12','R13','R14'} for f in b.GetFootprints())
    return {'lanes':paths,'model':'Saved CAD centreline length. Excludes device internals, pad current spreading, via barrel length and cables. Card signal tracks are limited to the U7-to-J3 path. No delay, impedance or SD timing certification.'}


def all_copper_checks(b):
    """Require every physical pad, including repeated ground pads, to be connected."""
    b.BuildConnectivity();conn=b.GetConnectivity();nets={}
    for f in b.GetFootprints():
        for pad in f.Pads():
            if pad.GetNumber() and not pad.GetNetname().startswith('unconnected-'):
                nets.setdefault(pad.GetNetname(),[]).append(pad)
    counts={}
    for net,pads in sorted(nets.items()):
        reached={x.m_Uuid.AsString() for x in conn.GetConnectedItems(pads[0])}|{pads[0].m_Uuid.AsString()}
        missing=[a.GetParentFootprint().GetReference()+'.'+a.GetNumber() for a in pads if a.m_Uuid.AsString() not in reached]
        assert not missing,('Disconnected physical pads',net,missing)
        counts[net]=len(pads)
    return {'connected_physical_pads_per_net':counts,'scope':'Native copper connectivity only; no electrical or timing validation.'}



def input_guard_checks(boards, analog_shunt=False):
    """Check the hardware override, including both ends of the changed harness."""
    expected = {
        'carrier': {
            'INPUT_OK': {'J4.4', 'R19.1', 'U21.2'},
            'MIC_INPUT_OK': {'U21.4', 'U20.6'},
            'MIC_ARM_CLK': {'U22.4', 'U20.1'},
            'MIC_POWER_ARMED': {'U20.5', 'U19.6'},
            'MIC_PATH_EN_N': {'J1.25', 'R17.2', 'U19.3', 'U22.2'},
            'MIC_SWITCH_EN_N': {'U19.4', 'R20.2', 'U11.15'},
        },
        'PWR12': {
            'INPUT_OK': {'J103.4', 'R106.2', 'U103.1'},
            'INPUT_SENSE': {'R108.2', 'R105.1', 'U103.5'},
            'INPUT_DIV_MID': {'R104.2', 'R108.1'},
        },
    }
    if analog_shunt:
        expected['carrier']['MIC_SWITCH_EN_N'] |= {'U24.1','U24.8','U24.9','U24.16'}
    for name, nets in expected.items():
        actual = {}
        for f in boards[name].GetFootprints():
            for pad in f.Pads():
                actual.setdefault(pad.GetNetname().lstrip('/'), set()).add(f.GetReference()+'.'+pad.GetNumber())
        for net, pins in nets.items():
            assert actual[net] == pins, (name, net, actual[net], pins)
    return {'pin_sets': {b: {n: sorted(p) for n, p in nets.items()} for b, nets in expected.items()},
            'scope': 'Exact guard signal nets plus all_copper_checks. No delay, hold-up or recovery qualification.'}


def reserve_checks(b):
    pads={(f.GetReference(),p.GetNumber()):p for f in b.GetFootprints() for p in f.Pads() if p.GetNumber()}
    expected={('D103','1'):'/VIN_PROTECTED',('D103','2'):'/VIN_RESERVE',
              ('R107','1'):'/VIN_PROTECTED',('R107','2'):'/VIN_RESERVE'}
    for i in range(130,140):
        expected['C'+str(i),'1']='/VIN_RESERVE';expected['C'+str(i),'2']='/GND'
    for key,net in expected.items():assert pads[key].GetNetname()==net,(key,net)
    reserve=[t for t in b.GetTracks() if t.GetNetname()=='/VIN_RESERVE']
    widths=[mm(t.GetWidth()) for t in reserve if not isinstance(t,pcb.PCB_VIA)]
    assert widths and min(widths)>=.8
    d=b.FindFootprintByReference('D103');assert d.GetFPID().GetLibNickname()=='ChirpArray' and d.GetFPID().GetLibItemName()=='D_ST_SMB_Flat'
    close(mm(pads['D103','1'].GetSize()),(1.2,2.07));close(mm(pads['D103','2'].GetSize()),(1.2,2.07))
    close(mm(pads['D103','2'].GetPosition()-pads['D103','1'].GetPosition()),(4.64,0))
    return {'parts':12,'minimum_reserve_trace_width_mm':min(widths),
            'diode_cathode':'D103.1 -> VIN_PROTECTED','diode_anode':'D103.2 -> VIN_RESERVE',
            'scope':'Saved copper plus exact polarity/pad dimensions. No transient or leakage measurement.'}


def main():
    # Only the independent native CLI reads run concurrently, each with its own output.
    with ThreadPoolExecutor(max_workers=6) as pool:unconnected=dict(zip(NAMES,pool.map(cli_check,NAMES)))
    report={'stage':'A-routing-11 / BATTERY-FAIL GUARD, RECOVERY LATCH AND RESERVE BANK ROUTED; TRANSIENT QUALIFICATION PENDING; MANUFACTURING REVIEW PENDING','kicad_version':pcb.Version(),
            'hardware_validation':'NOT TESTED','boards':{},'manufacturing_ready':False}
    pcb_bom={};boardobjs={}
    for name in NAMES:
        b=pcb.LoadBoard(str(HERE/(name+'.kicad_pcb')));boardobjs[name]=b
        w,h,nlayers=SIZES[name];box=b.GetBoardEdgesBoundingBox();close(mm(box.GetPosition()),(-.025,-.025));close(mm(box.GetSize()),(w+.05,h+.05))
        assert b.GetCopperLayerCount()==nlayers
        tracks=list(b.GetTracks());pours=[z for z in b.Zones() if not z.GetIsRuleArea()]
        if name in ('PDM-mic','PWR12'):
            expected_layers={pcb.F_Cu,pcb.B_Cu} if name=='PDM-mic' else {pcb.F_Cu,pcb.In1_Cu,pcb.In2_Cu,pcb.B_Cu}
            assert tracks and len(pours)==len(expected_layers)
            assert {z.GetLayer() for z in pours}==expected_layers
            assert all(z.GetNetname()=='/GND' and z.IsFilled() for z in pours)
            if name=='PDM-mic':assert all(t.GetNetname() in ('/GND','/PDM_DATA') for t in tracks if isinstance(t,pcb.PCB_VIA))
            else:report['PWR12_layout_checks']=power_checks(b)
        elif name=='carrier':
            report['carrier_SD_power_checks']=sd_power_checks(b)
            report['carrier_AON_checks']=aon_checks(b)
        else:
            assert tracks and len(pours)==2,(name,'Missing analog routes or planes')
            assert {z.GetLayer() for z in pours}=={pcb.F_Cu,pcb.B_Cu}
            assert all(z.GetNetname()=='/GND' and z.IsFilled() for z in pours)
        report.setdefault('all_board_copper_checks',{})[name]=all_copper_checks(b)
        fps={f.GetReference():f for f in b.GetFootprints()}
        doc=ET.parse(HERE/'reports'/(name+'.xml'));expected={}
        for n in doc.findall('./nets/net'):
            for p in n.findall('node'):expected[p.attrib['ref'],p.attrib['pin']]=n.attrib['name']
        components={c.attrib['ref']:c for c in doc.findall('./components/comp')}
        actual={}
        for ref,f in fps.items():
            if ref.startswith('H'):
                assert f.GetAttributes() & pcb.FP_BOARD_ONLY
                assert all(not p.GetNumber() and p.GetAttribute()==pcb.PAD_ATTRIB_NPTH for p in f.Pads())
                continue
            assert ref in components,(name,ref)
            c=components[ref]
            assert f.GetFPID().GetUniStringLibId()==c.findtext('footprint')
            assert f.GetValue()==c.findtext('value')
            assert f.GetFieldText('MPN')==c.findtext('fields/field[@name="MPN"]')
            assert f.GetPath().AsString().endswith(c.findtext('tstamps'))
            assert f.IsDNP()==(c.find('property[@name="dnp"]') is not None)
            assert f.GetLayer()==pcb.F_Cu,(name,ref,'Unexpected back-side assembly')
            bbox=courtyards(f)
            assert bbox[0]>=-.7 and bbox[1]>=-.7 and bbox[2]<=w+.7 and bbox[3]<=h+.7,(name,ref,bbox)
            for p in f.Pads():
                if not p.GetNumber():continue
                key=ref,p.GetNumber();net=real_net(p.GetNetname())
                assert key not in actual or actual[key]==net,(name,key,'Duplicate pad nets disagree')
                actual[key]=net
            pcb_bom[name,ref]=f
        assert actual==expected,(name,'PCB/XML pin-to-net mismatch')
        assert {r for r in fps if not r.startswith('H')}==set(components)
        pro=json.loads((HERE/(name+'.kicad_pro')).read_text())
        assert pro['board']['design_settings']['drc_exclusions']==[]
        assert all(v!='ignore' for v in pro['board']['design_settings']['rule_severities'].values())
        report['boards'][name]={'size_mm':[w,h],'copper_layers':nlayers,'schematic_components':len(components),
                               'unique_electrical_pads':len(actual),'mounting_holes':len(fps)-len(components),
                               'placement_violations':0,'schematic_parity_issues':0,
                               'unconnected_items':unconnected[name],'tracks_and_vias':len(tracks),
                               'copper_pours':len(pours)}
        if tracks:
            report['boards'][name]['routing_by_net']={net:{
                'track_length_mm':round(sum(mm(t.GetLength()) for t in tracks if t.GetNetname()==net and not isinstance(t,pcb.PCB_VIA)),4),
                'vias':sum(isinstance(t,pcb.PCB_VIA) for t in tracks if t.GetNetname()==net)
            } for net in sorted({t.GetNetname() for t in tracks})}
    report['input_guard_checks']=input_guard_checks(boardobjs)
    # Independent mating anchors: Sony top view, not mirrored back-view artwork.
    b=boardobjs['carrier'];f=b.FindFootprintByReference('J1')
    close(mm(f.GetPosition()),(11.9,59.1));close((f.GetOrientationDegrees(),),(90,))
    pads={p.GetNumber():mm(p.GetPosition()) for p in f.Pads()}
    for pin,pos in {'1':(13.44,68.9),'2':(10.36,68.9),'99':(13.44,49.3),'100':(10.36,49.3)}.items():close(pads[pin],pos)
    for ref,pos in {'H5':(9,32),'H6':(25.6,32),'H7':(9,78),'H8':(25.6,78)}.items():
        close(mm(b.FindFootprintByReference(ref).GetPosition()),pos)
    for f in b.GetFootprints():
        if f.GetReference()!='J1' and not f.GetReference().startswith('H'):
            assert not overlap(courtyards(f),(7,30,27.6,80)),('Under Spresense',f.GetReference())
    antenna=next(z for z in b.Zones() if z.GetZoneName()=='BLE antenna ALL copper layers')
    close(xybox(antenna.GetBoundingBox()),(0,0,90,4.1))
    assert all(antenna.GetLayerSet().Contains(n) for n in (pcb.F_Cu,pcb.In1_Cu,pcb.In2_Cu,pcb.B_Cu))
    assert all([antenna.GetDoNotAllowTracks(),antenna.GetDoNotAllowVias(),antenna.GetDoNotAllowPads(),antenna.GetDoNotAllowZoneFills()])
    # Feed-area exception is ONLY for the module's two unconnected internal pads.
    feed=(11.5,4.1,15.9,7.2);inside=[]
    for f in b.GetFootprints():
        for p in f.Pads():
            if p.GetNumber() and overlap(xybox(p.GetBoundingBox()),feed):inside.append((f.GetReference(),p.GetNumber(),p.GetNetname()))
    assert {(ref,n) for ref,n,net in inside}=={('U14','40'),('U14','41')},inside
    assert all(net.startswith('unconnected-') for ref,n,net in inside)
    mic=boardobjs['PDM-mic'].FindFootprintByReference('UD1')
    hole=[p for p in mic.Pads() if p.GetAttribute()==pcb.PAD_ATTRIB_NPTH]
    assert len(hole)==1;close(mm(hole[0].GetPosition()),(9,4.32));close(mm(hole[0].GetDrillSize()),(.8,.8))
    assert not any(f.GetLayer()==pcb.B_Cu for f in boardobjs['PDM-mic'].GetFootprints())
    for pair in [('A-PUI','A-CMC'),('A-PUI','A-EM272')]:
        for ref in ('JA0','MA1','H1','H2'):
            close(mm(boardobjs[pair[0]].FindFootprintByReference(ref).GetPosition()),mm(boardobjs[pair[1]].FindFootprintByReference(ref).GetPosition()))
    # Verify the human-readable coordinates against the saved CAD, including rotation.
    with (HERE/'placement.csv').open() as f:rows=list(csv.DictReader(f))
    assert len(rows)==len(pcb_bom)
    for r in rows:
        f=pcb_bom[r['board'],r['reference']];close(mm(f.GetPosition()),(float(r['x_mm']),float(r['y_mm'])))
        assert (f.GetOrientationDegrees()-float(r['rotation_deg']))%360<.00001
    report['reserve_bank']=reserve_checks(boardobjs['PWR12'])
    report['schematic_components']=len(pcb_bom)
    report['unique_electrical_pads']=sum(x['unique_electrical_pads'] for x in report['boards'].values())
    report['total_unconnected_items']=sum(unconnected.values())
    report['mechanical_check']='2D nominal dimensions only; enclosure, tolerances and actual mating NOT qualified'
    (HERE/'reports/routing-checks.json').write_text(json.dumps(report,indent=2)+'\n')
    overview(report['total_unconnected_items'])
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
