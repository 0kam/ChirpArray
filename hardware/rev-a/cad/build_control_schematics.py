"""Build the two Rev.A control schematics from the reviewed pin table.

Python stdlib only. KiCad 10 CLI performs the independent ERC/netlist check.
This is an initial authoring tool: regeneration overwrites the generated CAD.
"""

import copy
import csv
import json
import math
import re
import uuid
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
HW = HERE.parent
KICAD = Path('/Applications/KiCad/KiCad.app/Contents/SharedSupport')
NS = uuid.UUID('95bf6ec0-4a3a-45ef-987f-215ecddae601')


class Atom(str):
    pass


def parse(text):
    stack = []
    roots = []
    for token in re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+', text):
        if token == '(':
            node = []
            (stack[-1] if stack else roots).append(node)
            stack.append(node)
        elif token == ')':
            if not stack:
                raise ValueError('Unbalanced S-expression')
            stack.pop()
        else:
            if not stack:
                raise ValueError('Atom outside root')
            stack[-1].append(json.loads(token) if token.startswith('"') else Atom(token))
    if stack or len(roots) != 1:
        raise ValueError('Unbalanced or multiple roots')
    return roots[0]


def dump(node):
    if isinstance(node, list):
        return '(' + ' '.join(map(dump, node)) + ')'
    return str(node) if isinstance(node, Atom) else json.dumps(node, ensure_ascii=False)


def children(node, kind):
    return [x for x in node if isinstance(x, list) and x and x[0] == kind]


def child(node, kind):
    return children(node, kind)[0]


def uid(name):
    return str(uuid.uuid5(NS, name))


def q(value):
    return json.dumps(str(value), ensure_ascii=False)


def read_csv(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f))
    assert all(None not in r and None not in r.values() for r in rows)
    return rows


LIBS = {}
SYMS = {}


def stock(lib, name):
    if lib not in LIBS:
        LIBS[lib] = {x[1]: x for x in children(parse((KICAD/'symbols'/f'{lib}.kicad_sym').read_text()), 'symbol')}
    src = copy.deepcopy(LIBS[lib][name])
    parents = children(src, 'extends')
    if parents:
        parent_name = parents[0][1]
        base = copy.deepcopy(stock(lib, parent_name))
        own_props = {p[1] for p in children(src, 'property')}
        base = [x for x in base if not (isinstance(x, list) and x[0] == 'property' and x[1] in own_props)]
        base.extend(children(src, 'property'))
        base[1] = name
        for unit in children(base, 'symbol'):
            unit[1] = name + unit[1][len(parent_name):]
        src = base
    return src


def add_stock(key, lib, name):
    src = stock(lib, name)
    src[1] = key
    for unit in children(src, 'symbol'):
        unit[1] = key + unit[1][len(name):]
    # Local PCB features use intentionally different footprints from stock defaults.
    filters={'SWD6':'ChirpArray:SWD_Pogo_2x03_P2.54mm',
             'GainJumper':'SolderJumper-2_P1.3mm_Open_Pad1.0x1.5mm'}
    if key in filters:
        next(p for p in children(src,'property') if p[1]=='ki_fp_filters')[2]=filters[key]
    SYMS[key] = src


def custom_ic(name, pins, width=20.32, height=25.4):
    parts = [f'(symbol {q(name)} (pin_names (offset 1.016)) (in_bom yes) (on_board yes)',
             '(property "Reference" "U" (at 0 0 0) (effects (font (size 1.27 1.27))))',
             f'(property "Value" {q(name)} (at 0 0 0) (effects (font (size 1.27 1.27))))',
             f'(symbol {q(name+"_0_1")} (rectangle (start {-width/2} {height/2}) (end {width/2} {-height/2}) (stroke (width 0.254) (type default)) (fill (type background))))',
             f'(symbol {q(name+"_1_1")}']
    for number, label, kind, x, y, angle in pins:
        parts.append(f'(pin {kind} line (at {x} {y} {angle}) (length 5.08) (name {q(label)} (effects (font (size 1.016 1.016)))) (number {q(number)} (effects (font (size 1.016 1.016)))))')
    SYMS[name] = parse(' '.join(parts) + '))')


def pins_of(symbol):
    return [p for unit in children(symbol, 'symbol') for p in children(unit, 'pin')]


def init_symbols():
    for key, lib, name in [
        ('R','Device','R'),('C','Device','C'),('L','Device','L'),('Y','Device','Crystal'),
        ('F','Device','Fuse'),('D_Zener','Device','D_Zener'),('D_TVS','Device','D_Zener'),
        ('Q_NMOS','Transistor_FET','Q_NMOS_GSD'),('Q_PMOS','Transistor_FET','Q_PMOS_GSD'),
        ('Conn2','Connector_Generic','Conn_01x02'),('Conn4','Connector_Generic','Conn_01x04'),
        ('SWD6','Connector_Generic','Conn_02x03_Odd_Even'),('TP','Connector','TestPoint'),
        ('PWR_FLAG','power','PWR_FLAG'),('MDBT42Q','RF_Module','MDBT42Q-512K'),
        ('RV3028','Timer_RTC','RV-3028-C7'),('AUP74','74xGxx','74AUP1G74'),
        ('TPS3839','Power_Supervisor','TPS3839DBZ'),('TPS62932','Regulator_Switching','TPS62932'),
        ('LM66100','Power_Management','LM66100DCK')]:
        add_stock(key, lib, name)
    # SMBJ16A is unidirectional: use K/A avalanche diode, not Device:D_TVS (A1/A2).
    custom_ic('LT8606', [
        (9,'VIN','power_in',-15.24,10.16,0),(10,'EN/UV','input',-15.24,5.08,0),
        (5,'SYNC','input',-15.24,0,0),(4,'RT','passive',-15.24,-5.08,0),
        (6,'FB','input',-15.24,-10.16,0),(7,'TR/SS','passive',15.24,-10.16,180),
        (2,'SW','power_out',15.24,10.16,180),(1,'BST','passive',15.24,5.08,180),
        (3,'INTVCC','power_out',15.24,0,180),(8,'PG','open_collector',15.24,-5.08,180),
        (11,'GND/EP','power_in',0,-17.78,90)])
    custom_ic('TXU0202', [
        (5,'A1','input',-15.24,5.08,0),(4,'A2Y','tri_state',-15.24,0,0),
        (6,'OE','input',-15.24,-7.62,0),(8,'B1Y','tri_state',15.24,5.08,180),
        (1,'B2','input',15.24,0,180),(3,'VCCA','power_in',-5.08,17.78,270),
        (7,'VCCB','power_in',5.08,17.78,270),(2,'GND','power_in',0,-17.78,90)])
    custom_ic('MAIN_BOUNDARY', [
        (2,'J1.2 5V','power_in',-17.78,10.16,0),
        (4,'J1.4 5V','power_in',-17.78,5.08,0),
        (79,'J1.79 1V8','power_out',17.78,10.16,180),
        (49,'J1.49 TX','output',17.78,0,180),
        (51,'J1.51 RX','input',17.78,-5.08,180),
    ], width=25.4, height=25.4)


NETS = defaultdict(dict)
PARTS = {}


def add_part(board, ref, key, value, mpn, fp, x, y, angle=0, source='', virtual=False):
    x, y = (round(round(v / 1.27) * 1.27, 4) for v in (x, y))
    PARTS[board, ref] = dict(board=board, reference=ref, symbol=key, value=value,
        mpn=mpn, footprint=fp, x=x, y=y, angle=angle, source=source, virtual=virtual)


def connect(board, ref, mapping):
    for pin, net in mapping.items():
        old = NETS[board,ref].get(str(pin))
        assert old is None or old == net, (board,ref,pin,old,net)
        NETS[board,ref][str(pin)] = net


def passive(board, ref, value, n1, n2, x, y, angle=0, fp=None, mpn=None, source=''):
    prefix = ref[0]
    if fp is None:
        fp = ('Resistor_SMD:R_0603_1608Metric' if prefix == 'R' else 'Capacitor_SMD:C_0603_1608Metric')
    if mpn is None:
        if prefix == 'R':
            code = value.replace('k','K')
            code = re.sub(r'(\d+)\.(\d+)([KM])', r'\1\3\2', code)
            if code.isdigit(): code += 'R'
            size = '0805' if '0805' in fp else '0603'
            mpn = 'AC0603FR-0733KL' if size == '0603' and value == '33k' else f'RC{size}FR-07{code}L'
            source = ('https://yageogroup.com/component-documentation/download/specsheet/AC0603FR-0733KL'
                      if mpn == 'AC0603FR-0733KL' else 'https://www.yageo.com/en/Product/Index/rchip/rc')
        else:
            mpn = CAPS[value][0]
            fp = CAPS[value][1]
            source = CAPS[value][2]
    add_part(board,ref,prefix,value,mpn,fp,x,y,angle,source)
    connect(board,ref,{1:n1,2:n2})


CAPS = {
    '100nF':('CL10B104KB8NNNC','Capacitor_SMD:C_0603_1608Metric','https://product.samsungsem.com/mlcc/CL10B104KB8NNN.do'),
    '1uF':('CL10B105KP8NNNC','Capacitor_SMD:C_0603_1608Metric','https://product.samsungsem.com/mlcc/CL10B105KP8NNN.do'),
    '10uF':('CL31B106KBHNNNE','Capacitor_SMD:C_1206_3216Metric','https://product.samsungsem.com/mlcc/CL31B106KBHNNN.do'),
    '22uF':('CL32B226KAJNNNE','Capacitor_SMD:C_1210_3225Metric','https://product.samsungsem.com/mlcc/CL32B226KAJNNN.do'),
    '10nF':('CL10B103KB8NNNC','Capacitor_SMD:C_0603_1608Metric','https://product.samsungsem.com/mlcc/CL10B103KB8NNN.do'),
    '33nF':('CL10B333KB8NNNC','Capacitor_SMD:C_0603_1608Metric','https://product.samsungsem.com/mlcc/CL10B333KB8NNN.do'),
    '10pF':('CL10C100JB8NNNC','Capacitor_SMD:C_0603_1608Metric','https://product.samsungsem.com/mlcc/CL10C100JB8NNN.do'),
    '9.1pF':('CC0603CRNPO9BN9R1','Capacitor_SMD:C_0603_1608Metric','https://yageogroup.com/download/specsheet/CC0603CRNPO9BN9R1'),
}


def design():
    rows = read_csv(HW/'power-control-nets.csv')
    for r in rows:
        NETS[r['board'],r['reference']][r['pin']] = r['net']
    major = {(r['board'],ref):r for r in read_csv(HW/'bom-major.csv') for ref in r['references'].split()}
    configs = {
        ('PWR12','U101'):('TPS62932','Package_TO_SOT_SMD:SOT-583-8',65,145),
        ('PWR12','U102'):('LT8606','Package_SO:MSOP-10-1EP_3x3mm_P0.5mm_EP1.68x1.88mm',65,230),
        ('carrier','U14'):('MDBT42Q','ChirpArray:Raytac_MDBT42Q_RevA',80,85),
        ('carrier','U15'):('RV3028','Package_SON:MicroCrystal_C7_SON-8_1.5x3.2mm_P0.9mm',210,65),
        ('carrier','U16'):('TXU0202','Package_SO:VSSOP-8_2.3x2mm_P0.5mm',345,65),
        ('carrier','U17'):('AUP74','Package_SO:VSSOP-8_2.3x2mm_P0.5mm',210,155),
        ('carrier','U18'):('TPS3839','Package_TO_SOT_SMD:SOT-23',300,150),
        ('carrier','Q1'):('Q_NMOS','Package_TO_SOT_SMD:SOT-23',290,215),
        ('carrier','Q2'):('Q_NMOS','Package_TO_SOT_SMD:SOT-23',360,215),
    }
    for (board,ref),(key,fp,x,y) in configs.items():
        r=major[board,ref]
        value = 'RV-3028-C7' if key == 'RV3028' else r['manufacturer_part_number']
        add_part(board,ref,key,value,r['manufacturer_part_number'],fp,x,y,source=r['datasheet_or_design_source'])
    placements = {
        'PWR12': {
            'R120':(365,150),'R121':(145,250),'R122':(335,220),'R123':(375,220),
            'C120':(140,215),'C121':(175,215),'C122':(215,215),'C123':(185,250),
            'C124':(225,250),'C125':(265,250),'C126':(285,215),'C127':(350,240),
            'L102':(250,215,90),
        },
        'carrier': {
            'R140':(180,195),'R141':(220,195),'R142':(335,180),'R143':(390,105),
            'R144':(315,105),'R145':(270,35),'R146':(190,35),'R147':(230,35),
            'R148':(40,165),'R149':(200,100),'R150':(285,185),'R151':(370,185),
            'L14':(30,205,90),'L15':(75,205,90),'Y1':(35,75,0),
            'C140':(25,140),'C141':(70,150),'C142':(120,200),'C143':(20,100),
            'C144':(40,110),'C145':(245,100),'C146':(305,125),'C147':(380,125),
            'C148':(175,130),'C149':(265,125),
        }
    }
    for board, refs in placements.items():
        for ref,position in refs.items():
            vals=[r['value'] for r in rows if r['board']==board and r['reference']==ref]
            value=vals[0]
            x,y,*angle=position
            args={}
            if ref in ('R122','R123'):
                args=dict(mpn='RT0603BRD07'+('1M' if ref=='R122' else '309K')+'L',source='https://www.yageo.com/en/Product/Index/rchip/rt')
            elif ref in ('R150','R151'):
                args=dict(fp='Resistor_SMD:R_0805_2012Metric')
            elif ref.startswith(('L','Y')):
                specs={
                    'L102':('VLS3015CX-6R8M-1','ChirpArray:L_TDK_VLS3015CX',major['PWR12','L102']['datasheet_or_design_source']),
                    'L14':('LQM18DN100M70L','Inductor_SMD:L_0603_1608Metric','https://www.murata.com/products/inductor/power/overview/lineup/info/lqm'),
                    'L15':('LQG15HS15NJ02D','Inductor_SMD:L_0402_1005Metric','https://www.murata.com/-/media/webrenewal/support/referencedesign/nrf/200416-referencedesign-nordic-nrf5-flyer.ashx?la=en'),
                    'Y1':('ABS07-32.768KHZ-7-T','Crystal:Crystal_SMD_3215-2Pin_3.2x1.5mm','https://abracon.com/Resonators/ABS07.pdf'),
                }
                mpn,fp,source=specs[ref];args=dict(mpn=mpn,fp=fp,source=source)
            passive(board,ref,value,NETS[board,ref]['1'],NETS[board,ref]['2'],x,y,angle[0] if angle else 0,**args)
    # Existing 5V input/regulator circuitry, now included in the CAD scope.
    for ref,value,n1,n2,x,y in [
        ('R101','536k','5V_EXT','FB_5V',310,135),('R102','102k','FB_5V','GND',310,175),
        ('R103','1M','PMOS_GATE','GND',230,60),
        ('C101','10uF','VIN_PROTECTED','GND',140,130),('C102','10uF','VIN_PROTECTED','GND',175,130),
        ('C103','100nF','VIN_PROTECTED','GND',210,130),('C104','100nF','BST_5V','SW_5V',250,130),
        ('C105','33nF','SS_5V','GND',265,175),('C106','22uF','5V_EXT','GND',155,175),
        ('C107','22uF','5V_EXT','GND',195,175),('C108','100nF','5V_EXT','GND',230,175),
    ]:
        args={}
        if ref in ('R101','R102'):
            args=dict(mpn='RT0603BRD07'+value.upper()+'L',source='https://www.yageo.com/en/Product/Index/rchip/rt')
        passive('PWR12',ref,value,n1,n2,x,y,**args)
    passive('PWR12','L101','10uH','SW_5V','5V_EXT',115,175,90,
            fp='ChirpArray:L_Cjiang_FXL0530',mpn='FXL0530-100-M',source=major['PWR12','L101']['datasheet_or_design_source'])
    for ref,key,value,mpn,fp,x,y,angle,mapping,source in [
        ('F101','F','1A / 125V','0451001.MRL','Fuse:Fuse_Littelfuse-NANO2-451_453',85,60,90,{1:'12V_BAT',2:'BAT_FUSED'},'https://datasheet.lcsc.com/datasheet/pdf/00c9748756ca418792b5b22a2bd74996.pdf?productCode=C3099'),
        ('Q101','Q_PMOS','AO3407A','AO3407A','Package_TO_SOT_SMD:SOT-23',140,60,90,{1:'PMOS_GATE',2:'VIN_PROTECTED',3:'BAT_FUSED'},'https://www.aosmd.com/res/data_sheets/AO3407A.pdf'),
        ('D101','D_TVS','SMBJ16A','SMBJ16A','Diode_SMD:D_SMB',285,60,90,{1:'VIN_PROTECTED',2:'GND'},'https://www.littelfuse.com/products/overvoltage-protection/tvs-diodes/surface-mount/smbj/smbj16a'),
        ('D102','D_Zener','12V','BZT52H-C12,115','Diode_SMD:D_SOD-123F',190,60,90,{1:'VIN_PROTECTED',2:'PMOS_GATE'},'https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf'),
    ]:
        add_part('PWR12',ref,key,value,mpn,fp,x,y,angle,source);connect('PWR12',ref,mapping)
    for board,ref,key,mpn,fp,x,y,mapping in [
        ('PWR12','J101','Conn2','B2P-VH(LF)(SN)','Connector_JST:JST_VH_B2P-VH_1x02_P3.96mm_Vertical',30,60,{1:'12V_BAT',2:'GND'}),
        ('PWR12','J102','Conn2','B2B-PH-K-S(LF)(SN)','Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical',350,45,{1:'5V_EXT',2:'GND'}),
        ('PWR12','J103','Conn4','B4B-PH-K-S(LF)(SN)','Connector_JST:JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical',350,80,{1:'3V3_AON',2:'GND',3:'MAIN_RUN',4:'INPUT_OK'}),
        ('carrier','J2','Conn2','B2B-PH-K-S(LF)(SN)','Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical',30,245,{1:'5V_EXT',2:'GND'}),
        ('carrier','J4','Conn4','B4B-PH-K-S(LF)(SN)','Connector_JST:JST_PH_B4B-PH-K_1x04_P2.00mm_Vertical',160,245,{1:'3V3_AON',2:'GND',3:'MAIN_RUN',4:'INPUT_OK'}),
        ('carrier','J5','SWD6','PCB pogo pads','ChirpArray:SWD_Pogo_2x03_P2.54mm',95,175,{1:'3V3_AON',2:'SWDIO',3:'GND',4:'SWCLK',5:'BLE_RESET_N',6:'GND'}),
    ]:
        source = ('https://www.jst-mfg.com/product/pdf/eng/eVH.pdf' if ref=='J101'
                  else 'https://www.jst-mfg.com/product/pdf/eng/ePH.pdf')
        add_part(board,ref,key,mpn,mpn,fp,x,y,source=source if ref!='J5' else '../power-control.md')
        connect(board,ref,mapping)
    add_part('carrier','U2','LM66100','LM66100DCKR','LM66100DCKR','Package_TO_SOT_SMD:SOT-363_SC-70-6',85,245,source='https://www.ti.com/lit/ds/symlink/lm66100.pdf')
    for p in pins_of(SYMS['LM66100']):
        name=child(p,'name')[1].replace('~{','').replace('}','')
        net={'VIN':'5V_EXT','VOUT':'5V_SYS','GND':'GND','CE':'5V_SYS','ST':'NC_U2_ST','NC':'NC_U2_NC'}[name]
        connect('carrier','U2',{child(p,'number')[1]:net})
    passive('carrier','C150','1uF','5V_EXT','GND',65,275)
    passive('carrier','C151','1uF','5V_SYS','GND',110,275)
    add_part('carrier','XMAIN1','MAIN_BOUNDARY','Spresense boundary','NOT FITTED','',350,150,virtual=True)
    connect('carrier','XMAIN1',{2:'5V_SYS',4:'5V_SYS',79:'1V8_IO',49:'SPR_UART2_TX',51:'SPR_UART2_RX'})


def symbol_instance(board, ref, root_id):
    d=PARTS[board,ref];src=SYMS[d['symbol']];x,y,angle=d['x'],d['y'],d['angle']
    instance_id=uid(f'{board}/{ref}')
    visible='no' if d['virtual'] or ref.startswith('#') else 'yes'
    bbox=[(float(child(p,'at')[1]),float(child(p,'at')[2])) for p in pins_of(src)]
    top=min(-p[1] for p in bbox) if angle==0 else -7.62
    if angle == 90 and d['symbol'] in ('L','F','Q_PMOS'):
        rx,ry=x,y-8.89;vx,vy=x,y-6.35;justify=''
    elif angle == 90 and d['symbol'] in ('D_Zener','D_TVS'):
        rx,ry=x+8.89,y-1.27;vx,vy=x+8.89,y+1.27;justify=''
    elif d['symbol'] == 'Y':
        rx,ry=x,y-6.35;vx,vy=x,y-3.81;justify=''
    elif d['symbol'] in ('Q_NMOS','Q_PMOS'):
        rx,ry=x+10.16,y-1.27;vx,vy=x+10.16,y+1.27;justify=' (justify left)'
    elif d['symbol'] in ('R','C','L','Y','F','D_Zener','D_TVS'):
        rx,ry=x+3.81,y-1.27;vx,vy=x+3.81,y+1.27;justify=' (justify left)'
    else:
        rx,ry=x,y+top-7.62;vx,vy=x,y+top-5.08;justify=''
        if d['symbol'] in ('MDBT42Q','RV3028','AUP74','TXU0202','TPS3839'):
            rx = vx = x + 12.7
            ry,vy = y+top-1.27,y+top+1.27
    if d.get('ref_pos'):
        rx, ry, vx, vy = d['ref_pos']
        justify = ' (justify left)'
    hidden_ref = ref.startswith('#')
    props=[]
    for name,value,px,py,hide in [
        ('Reference',ref,rx,ry,hidden_ref),('Value',d['value'],vx,vy,hidden_ref),
        ('Footprint',d['footprint'],x,y,True),('Datasheet',d['source'],x,y,True),
        ('MPN',d['mpn'],x,y,True)]:
        props.append(f'(property {q(name)} {q(value)} (at {px} {py} {angle}) (effects (font (size 1.016 1.016)){justify}{" (hide yes)" if hide else ""}))')
    in_bom = 'no' if ref == 'J5' or d.get('pcb_feature') else visible
    dnp = 'yes' if d.get('dnp') else 'no'
    text=f'(symbol (lib_id "ChirpArray:{d["symbol"]}") (at {x} {y} {angle}) (unit 1) (in_bom {in_bom}) (on_board {visible}) (dnp {dnp}) (uuid "{instance_id}") '+''.join(props)
    for p in pins_of(src):
        number=child(p,'number')[1]
        text+=f'(pin {q(number)} (uuid "{uid(board+"/"+ref+"/pin/"+number)}"))'
    text+=f'(instances (project {q(board)} (path "/{root_id}" (reference {q(ref)}) (unit 1)))))'
    return text


def endpoint(d, pin):
    at=child(pin,'at');px,py=float(at[1]),float(at[2]);theta=math.radians(d['angle'])
    # KiCad's symbol coordinates use an upward Y axis; sheet coordinates do not.
    x=d['x']+px*math.cos(theta)-py*math.sin(theta)
    y=d['y']-px*math.sin(theta)-py*math.cos(theta)
    direction=(float(at[3])+d['angle'])%360
    return round(x,4),round(y,4),direction


def label_wires(board, sheet=None, global_labels=False):
    out=[];seen={}
    for (b,ref),d in PARTS.items():
        if b!=board:continue
        if sheet is not None and d.get('sheet', board) != sheet:continue
        pin_numbers={child(p,'number')[1] for p in pins_of(SYMS[d['symbol']])}
        assert pin_numbers==set(NETS[board,ref]),(board,ref,pin_numbers,set(NETS[board,ref]))
        for p in pins_of(SYMS[d['symbol']]):
            number=child(p,'number')[1];net=NETS[board,ref][number]
            x,y,direction=endpoint(d,p)
            if (x,y) in seen:
                assert seen[x,y]==net,(ref,number,'stacked net mismatch');continue
            seen[x,y]=net
            ident=f'{board}/{ref}/{number}'
            if net.startswith('NC_'):
                out.append(f'(no_connect (at {x} {y}) (uuid "{uid(ident+"/nc")}"))');continue
            dx,dy={0:(-5.08,0),180:(5.08,0),90:(0,5.08),270:(0,-5.08)}[direction]
            ex,ey=round(x+dx,4),round(y+dy,4)
            out.append(f'(wire (pts (xy {x} {y}) (xy {ex} {ey})) (stroke (width 0) (type default)) (uuid "{uid(ident+"/wire")}"))')
            vertical=d['symbol'] not in ('R','C','L','Y','F','D_Zener','D_TVS','Q_NMOS','Q_PMOS') and direction in (90,270)
            a=90 if vertical else 0
            align='right' if direction in (0,90) else 'left'
            if global_labels:
                # Global labels join the carrier's child sheets. Local labels would
                # silently create separate nets with identical names on each page.
                a = {0:0, 180:180, 90:90, 270:270}[direction]
                if d['symbol'] in ('R','C','L','Y','F','D_Zener','D_TVS','BAT54S','PWR_FLAG','Q_NMOS') and direction in (90,270):
                    a,align = 0,'right'
                out.append(f'(global_label {q(net)} (shape bidirectional) (at {ex} {ey} {a}) (effects (font (size 1.016 1.016)) (justify {align})) (uuid "{uid(ident+"/label")}"))')
            else:
                out.append(f'(label {q(net)} (at {ex} {ey} {a}) (effects (font (size 1.016 1.016)) (justify {align} bottom)) (uuid "{uid(ident+"/label")}"))')
    return '\n'.join(out)


def notes(board):
    lines=[]
    contents = (
        [(15,15,'PWR12 - 9..16 V battery / switched 5 V / always-on 3.3 V'),
         (15,25,'Rev.A control CAD - NOT a production release. Named nets are connected within this sheet.'),
         (15,38,'01  Battery protection and harnesses'),
         (15,105,'02  MAIN_RUN-controlled 5 V / 1 A design target'),
         (15,195,'03  Always-on LT8606 / 3.3 V / 100 mA design allocation'),
         (140,95,'TVS cathode: VIN_PROTECTED. Q101 D: BAT_FUSED; S: VIN_PROTECTED.'),
         (150,278,'U101 EN: 100k to GND. No EN-to-VIN pull-up. LT8606 SYNC: GND (Burst).')]
        if board=='PWR12' else
        [(15,15,'Carrier control - always-on BLE, RTC, UART isolation and main-power latch'),
         (15,27,'CONTROL SUBCIRCUIT ONLY. XMAIN1 represents J1 connections; it is not an added connector.'),
         (15,32,'01  MDBT42Q / LF crystal / SWD'),
         (165,23,'02  RTC'),(305,23,'03  UART 3.3 V <-> 1.8 V'),
         (155,115,'04  Main-power retention and AON POR'),
         (250,170,'05  Discharge ONLY when MAIN_RUN=0'),
         (15,227,'06  5 V reverse block / AON harness'),
         (200,283,'CLR from AON POR only. BLE reset must not cut an active recording.')]
    )
    for x,y,value in contents:
        size=1.524 if y==15 else 1.016
        lines.append(f'(text {q(value)} (at {x} {y} 0) (effects (font (size {size} {size})) (justify left)) (uuid "{uid(board+value)}"))')
    return '\n'.join(lines)


def main():
    if (HERE/'recording-nets.csv').exists():
        raise SystemExit('Full recording CAD exists. Use build_recording_schematics.py; the control-only generator would overwrite it.')
    assert parse(dump(parse('(root (x "a\\\"b") (n 1))'))) == parse('(root (x "a\\\"b") (n 1))')
    init_symbols();design()
    for board,flags in {
        'PWR12': [('12V_BAT',20,85),('GND',40,85),('VIN_PROTECTED',105,85),('5V_EXT',310,90),('3V3_AON',385,90)],
        'carrier':[('5V_EXT',20,265),('GND',145,265),('3V3_AON',180,265),('RTC_VBACKUP',225,100)],
    }.items():
        for i,(net,x,y) in enumerate(flags,1):
            ref=f'#FLG{i:02}'
            add_part(board,ref,'PWR_FLAG','PWR_FLAG','','',x,y,virtual=True)
            connect(board,ref,{1:net})
    HERE.mkdir(exist_ok=True)
    (HERE/'ChirpArray.kicad_sym').write_text('(kicad_symbol_lib (version 20241209) (generator "chirparray")\n'+'\n'.join(dump(s) for s in SYMS.values())+'\n)\n')
    for board in ('PWR12','carrier'):
        root_id=uid(board+'/root')
        cached=[]
        used={d['symbol'] for (b,_),d in PARTS.items() if b==board}
        for key in sorted(used):
            s=copy.deepcopy(SYMS[key]);s[1]='ChirpArray:'+key;cached.append(dump(s))
        sheet=f'(kicad_sch (version 20250114) (generator "chirparray") (uuid "{root_id}") (paper "A3") (lib_symbols '+ '\n'.join(cached)+')\n'
        sheet+='(title_block (title '+q(board+' power/control - review revision')+') (date "2026-09-09") (rev "A-control-1") (company "ChirpArray") (comment 1 "Schematic review only; PCB and hardware validation pending"))\n'
        sheet+=notes(board)+'\n'+label_wires(board)+'\n'
        sheet+='\n'.join(symbol_instance(b,ref,root_id) for b,ref in PARTS if b==board)
        sheet+='\n(embedded_fonts no))\n'
        assert parse(sheet)[0]=='kicad_sch'
        (HERE/f'{board}.kicad_sch').write_text(sheet)
        if not (HERE/f'{board}.kicad_pro').exists():
            (HERE/f'{board}.kicad_pro').write_text(json.dumps({'meta':{'filename':f'{board}.kicad_pro','version':1}},indent=2)+'\n')
    (HERE/'sym-lib-table').write_text('(sym_lib_table (version 7) (lib (name "ChirpArray")(type "KiCad")(uri "${KIPRJMOD}/ChirpArray.kicad_sym")(options "")(descr "Rev.A control symbols")))\n')
    (HERE/'fp-lib-table').write_text('(fp_lib_table (version 7) (lib (name "ChirpArray")(type "KiCad")(uri "${KIPRJMOD}/ChirpArray.pretty")(options "")(descr "Rev.A local footprints")))\n')
    bom=[];scope=[]
    for (board,ref),d in PARTS.items():
        for pin,net in NETS[board,ref].items():
            scope.append(dict(board=board,reference=ref,pin=pin,net=net,virtual=d['virtual']))
        if not d['virtual']:
            bom.append({k:d[k] for k in ('board','reference','value','mpn','footprint','source')})
    for filename,rows in [('scope-bom.csv',bom),('scope-nets.csv',scope)]:
        with (HERE/filename).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print(f'Generated {len(bom)} scope BOM rows (including J5 PCB pads); {len(scope)} pins including flags and integration boundary')


if __name__=='__main__':
    main()
