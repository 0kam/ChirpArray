"""Author Rev.A recording CAD; reuses the reviewed control circuit and writer.

Run this entry point to regenerate the complete six-project schematic set.
The control-only entry point remains available for historical subcircuit work.
"""
import copy
import csv
import json
import math

import build_control_schematics as b

HERE, HW = b.HERE, b.HW
TI = 'https://www.ti.com/lit/ds/symlink/'
GH = 'https://www.jst-mfg.com/product/pdf/eng/eGH.pdf'
IM73 = 'https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf'
MURATA = 'https://datasheet.lcsc.com/datasheet/pdf/9a2227c0960d033e774a76ebdabff58d.pdf?productCode=C337892'
SOT5 = 'Package_TO_SOT_SMD:SOT-23-5'
GH4 = 'Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical'
GH6 = 'Connector_JST:JST_GH_BM06B-GHS-TBT_1x06-1MP_P1.25mm_Vertical'
TMUX_FP = 'Package_SO:TSSOP-16_4.4x5mm_P0.65mm'
PAGES = {
    'carrier_control': 'Always-on BLE / RTC and main-power control',
    'carrier_spresense': 'Spresense 100-pin connector',
    'carrier_sd_power': 'SD power rails and card detect',
    'carrier_sd_bus': 'Native SDIO isolation, translation and socket',
    'carrier_mic_mode': 'Microphone power and ANA / PDM mode',
    'carrier_analog': 'Four analog inputs and transient clamps',
    'carrier_pdm': 'Eight PDM ports and clock branches',
    'carrier_mic_guard': 'Battery-fail microphone isolation',
}
BOARD, PAGE = '', ''


def part(ref, key, value, mpn, fp, x, y, mapping, source='', pcb_feature=False, dnp=False):
    b.add_part(BOARD, ref, key, value, mpn, fp, x, y, source=source)
    b.PARTS[BOARD, ref].update(sheet=PAGE, pcb_feature=pcb_feature, dnp=dnp)
    if key in ('TMUX1574','TXS02612','LVC2G125','IM73D122','AUP126','OPA376'):
        d=b.PARTS[BOARD,ref];top=min(-float(b.child(pin,'at')[2]) for pin in b.pins_of(b.SYMS[key]));d['ref_pos']=(d['x']+15.24,d['y']+top-1.27,d['x']+15.24,d['y']+top+1.27)
    if key in ('GH4','GH6','ECM_WIRES','DM3AT','TPS62840','TPS22918'):
        d=b.PARTS[BOARD,ref];rect=b.child(b.child(b.SYMS[key],'symbol'),'rectangle');height=float(b.child(rect,'start')[2]);d['ref_pos']=(d['x']-7.62,d['y']-height-6.35,d['x']-7.62,d['y']-height-3.81)
    b.connect(BOARD, ref, mapping)


def p(ref, value, n1, n2, x, y, **kwargs):
    b.passive(BOARD, ref, value, n1, n2, x, y, **kwargs)
    b.PARTS[BOARD, ref]['sheet'] = PAGE


def flag(ref, net, x, y):
    b.add_part(BOARD, ref, 'PWR_FLAG', 'PWR_FLAG', '', '', x, y, virtual=True)
    b.PARTS[BOARD, ref]['sheet'] = PAGE
    b.connect(BOARD, ref, {1: net})


def box(name, left, right, power=(), ground=(), width=25.4):
    """Single-unit symbol, retaining manufacturer pin numbers and electrical types."""
    rows = max(len(left), len(right), 3)
    height = (rows + 2) * 5.08
    pins = []
    for side, entries in [(-1, left), (1, right)]:
        for i, (num, label, kind) in enumerate(entries):
            pins.append((num, label, kind, side * (width / 2 + 5.08),
                         (rows - 1) * 2.54 - i * 5.08, 0 if side == -1 else 180))
    for side, entries in [(1, power), (-1, ground)]:
        for i, (num, label, kind) in enumerate(entries):
            pins.append((num, label, kind, (i - (len(entries)-1)/2) * 10.16,
                         side * (height / 2 + 5.08), 270 if side == 1 else 90))
    b.custom_ic(name, pins, width, height)


def symbols():
    for key, lib, name in [
        ('TMUX1574', 'Analog_Switch', 'TMUX1574PW'),
        ('TPS7A20', 'Regulator_Linear', 'TPS7A20xxxDBV'),
        ('OPA376', 'Amplifier_Operational', 'OPA376xxDBV'),
        ('BAT54S', 'Diode', 'BAT54S'), ('SW_SPDT', 'Switch', 'SW_SPDT'),
        ('GainJumper', 'Jumper', 'SolderJumper_2_Bridged'),
        ('D_Schottky', 'Device', 'D_Schottky'),
    ]:
        b.add_stock(key, lib, name)
    b.custom_ic('Conn100', [(str(2*i+side), str(2*i+side), 'passive', -10.16 if side==1 else 10.16, round((24.5-i)*2.54,4), 0 if side==1 else 180) for i in range(50) for side in (1,2)], width=10.16, height=129.54)
    for n in (4, 6):
        labels=['VDD','GND','CLK','GND','DATA','LR'] if n==6 else ['GND','AOUT','GND','5V']
        pins=[(i, labels[i-1], 'passive', -12.7, round(((n-1)/2-(i-1))*2.54,4), 0) for i in range(1,n+1)]
        pins += [('MP','SHIELD','passive',0,-17.78,90)]
        b.custom_ic(f'GH{n}',pins,width=15.24,height=25.4)
    box('TPS62840', [(2,'VIN','power_in'),(4,'EN','input'),(3,'MODE','input'),(6,'STOP','input')],
        [(7,'SW','power_out'),(8,'VOS','input'),(5,'VSET','input')], ground=[(1,'GND','power_in')])
    box('TPS22918', [(1,'VIN','power_in'),(3,'ON','input')],
        [(6,'VOUT','power_out'),(5,'QOD','passive'),(4,'CT','passive')], ground=[(2,'GND','power_in')])
    box('AUP126', [(2,'A','input'),(1,'OE','input')], [(4,'Y','tri_state')],
        power=[(5,'VCC','power_in')], ground=[(3,'GND','power_in')])
    box('LVC2G125', [(2,'1A','input'),(1,'~{1OE}','input'),(5,'2A','input'),(7,'~{2OE}','input')],
        [(6,'1Y','tri_state'),(3,'2Y','tri_state')], power=[(8,'VCC','power_in')],ground=[(4,'GND','power_in')])
    box('TXS02612', [(6,'DAT0A','bidirectional'),(7,'DAT1A','bidirectional'),(1,'DAT2A','bidirectional'),
        (3,'DAT3A','bidirectional'),(4,'CMDA','bidirectional'),(9,'CLKA','input'),(24,'SEL','input')],
        [(18,'DAT0B0','bidirectional'),(16,'DAT1B0','bidirectional'),(23,'DAT2B0','bidirectional'),
         (22,'DAT3B0','bidirectional'),(20,'CMDB0','bidirectional'),(19,'CLKB0','output'),
         (14,'DAT0B1','bidirectional'),(15,'DAT1B1','bidirectional'),(8,'DAT2B1','bidirectional'),
         (10,'DAT3B1','bidirectional'),(12,'CMDB1','bidirectional'),(13,'CLKB1','output')],
        power=[(5,'VCCA','power_in'),(21,'VCCB0','power_in'),(17,'VCCB1','power_in')],
        ground=[(2,'GND','power_in'),(11,'GND','power_in'),(25,'EP','power_in')], width=35.56)
    box('DM3AT', [(1,'DAT2','passive'),(2,'DAT3','passive'),(3,'CMD','passive'),(4,'VDD','passive'),
        (5,'CLK','passive'),(6,'VSS','passive'),(7,'DAT0','passive'),(8,'DAT1','passive')],
        [(9,'CD-B','passive'),(10,'CD-A','passive')],ground=[('SH','SHIELD','passive')])
    box('IM73D122', [(3,'CLOCK','input'),(4,'LR','input')],[(1,'DATA','tri_state')],
        power=[(2,'VDD','power_in')],ground=[(5,'GND','power_in')])
    box('ECM_WIRES', [(1,'+ / SIGNAL','passive'),(2,'- / CASE','passive')], [], width=25.4)
    box('TPS3808E', [(5,'SENSE','input'),(3,'~{MR}','input'),(4,'CT','input')],
        [(1,'~{RESET}','open_collector')], power=[(6,'VDD','power_in')], ground=[(2,'GND','power_in')])
    box('AUP1G97', [(3,'A','input'),(1,'B','input'),(6,'C','input')],
        [(4,'Y','output')], power=[(5,'VCC','power_in')], ground=[(2,'GND','power_in')])
    for key in ('AUP17','AUP14'):
        box(key, [(2,'A','input'),(1,'NC','no_connect')],[(4,'Y','output')],
            power=[(5,'VCC','power_in')],ground=[(3,'GND','power_in')])
    b.CAPS.update({
        '1nF':('CL10B102KB8NNNC','Capacitor_SMD:C_0603_1608Metric','https://product.samsungsem.com/mlcc/CL10B102KB8NNN.do'),
        '4.7uF':('CL21B475KAFNNNE','Capacitor_SMD:C_0805_2012Metric','https://product.samsungsem.com/mlcc/CL21B475KAFNNN.do'),
        '47uF':('CC1210MKX7R6BB476','Capacitor_SMD:C_1210_3225Metric','https://yageogroup.com/content/datasheet/asset/file/UPY-GPHC_X7R_6_3V-TO-250V'),
    })


def spresense():
    nets={i:f'NC_J1_{i}' for i in range(1,101)}
    for r in b.read_csv(HW/'interfaces.csv'):
        if r['board']=='carrier' and r['connector']=='J1' and r['direction'] != 'NC':
            nets[int(r['pin'])]=r['net']
    part('J1','Conn100','Spresense DF40 100-pin','DF40HC(3.0)-100DS-0.4V(51)',
         'Connector_Hirose_DF40:Hirose_DF40HC(3.0)-100DS-0.4V_2x50_P0.4mm',110,130,nets,
         'https://github.com/sonydevworld/spresense-hw-design-files/blob/master/Pin/Spresense_pin_function_en.pdf')
    flag('#FLG05','1V8_IO',245,60)


def sd_power():
    part('U3','TPS62840','TPS62840DLCR','TPS62840DLCR','Package_SON:Texas_VSON-HR-8_1.5x2mm_P0.5mm',80,80,
         {1:'GND',2:'5V_SYS',3:'GND',4:'SD_CARD_PWR',5:'SD_VSET',6:'GND',7:'SD_SW',8:'3V3_SD'},TI+'tps62840.pdf')
    for args in [('C3','10uF','5V_SYS','GND',180,65),('C4','22uF','3V3_SD','GND',245,65),
                 ('C5','100nF','3V3_SD','GND',315,65),('R3','267k','SD_VSET','GND',180,105),
                 ('R4','100k','SD_CARD_PWR','GND',245,105)]:p(*args)
    p('L3','2.2uH','SD_SW','3V3_SD',315,105,mpn='DFE201612E-2R2M=P2',fp='ChirpArray:L_Murata_DFE201612E',source=MURATA)
    flag('#FLG06','3V3_SD',375,100)
    part('U4','TPS22918','TPS22918DBVR','TPS22918DBVR','Package_TO_SOT_SMD:SOT-23-6',80,165,
         {1:'1V8_IO',2:'GND',3:'SD_A_PWR',4:'CT_SD',5:'1V8_SD',6:'1V8_SD'},TI+'tps22918.pdf')
    for args in [('C6','1uF','1V8_IO','GND',180,150),('C7','1uF','1V8_SD','GND',245,150),
                 ('C8','1nF','CT_SD','GND',315,150),('R5','100k','SD_A_PWR','GND',180,195)]:p(*args)
    part('U8','AUP126','SN74AUP1G126DBVR','SN74AUP1G126DBVR',SOT5,80,245,
         {1:'SD_DETECT_EN',2:'CD_RAW_N',3:'GND',4:'SD_CD_N',5:'1V8_IO'},TI+'sn74aup1g126.pdf')
    for args in [('C9','100nF','1V8_IO','GND',180,245),('R6','1M','1V8_IO','CD_RAW_N',235,245),
                 ('R7','100k','SD_DETECT_EN','GND',290,245),('R8','100k','1V8_IO','SD_CD_N',345,245)]:p(*args)


def tmux(ref, rail, enable, select, pairs, x, y):
    nets={i:f'NC_{ref}_{i}' for i in range(1,17)}
    nets.update({1:select,8:'GND',15:enable,16:rail})
    for idx, (d,a,c) in enumerate(pairs):
        dp,ap,cp=[(4,2,3),(7,5,6),(9,11,10),(12,14,13)][idx]
        for pin,net in [(dp,d),(ap,a),(cp,c)]:
            if net is not None:nets[pin]=net
    part(ref,'TMUX1574','TMUX1574PWR','TMUX1574PWR',TMUX_FP,x,y,nets,TI+'tmux1574.pdf')


def sd_bus():
    signals=['DAT0','DAT1','DAT2','DAT3','CMD','CLK']
    pairs=[('SD_'+s,'SD_A_'+s,None) for s in signals]
    tmux('U5','1V8_SD','SD_IO_EN_N','GND',pairs[:4],65,80)
    tmux('U6','1V8_SD','SD_IO_EN_N','GND',pairs[4:],65,185)
    nets={i:f'NC_U7_{i}' for i in range(1,26)}
    nets.update({2:'GND',11:'GND',25:'GND',5:'1V8_SD',17:'1V8_SD',21:'3V3_SD',24:'GND'})
    for s,ap,bp in zip(signals,[6,7,1,3,4,9],[18,16,23,22,20,19]):
        nets[ap]='SD_A_'+s;nets[bp]='SD_CARD_'+s
    part('U7','TXS02612','TXS02612RTWR','TXS02612RTWR',
         'Package_DFN_QFN:Texas_RTW_WQFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm',215,135,nets,TI+'txs02612.pdf')
    part('J3','DM3AT','DM3AT-SF-PEJM5','DM3AT-SF-PEJM5','Connector_Card:microSD_HC_Hirose_DM3AT-SF-PEJM5',350,90,
         {1:'SD_CARD_DAT2',2:'SD_CARD_DAT3',3:'SD_CARD_CMD',4:'3V3_SD',5:'SD_CARD_CLK',6:'GND',7:'SD_CARD_DAT0',8:'SD_CARD_DAT1',9:'CD_RAW_N',10:'GND','SH':'GND'},
         'https://www.hirose.com/product/download/?distributor=mouser&lang=en&num=DM3AT-SF-PEJM5&type=catalogue')
    for args in [('C10','100nF','1V8_SD','GND',35,235),('C11','100nF','1V8_SD','GND',90,235),
                 ('C12','100nF','1V8_SD','GND',145,235),('C13','100nF','3V3_SD','GND',200,235),
                 ('C14','100nF','1V8_SD','GND',255,235),('C15','100nF','3V3_SD','GND',310,235),
                 ('R9','100k','1V8_IO','SD_IO_EN_N',365,235)]:p(*args)
    # U7 supplies the CMD/DAT pull-ups. Omit external DNP pads and their stubs.


def mic_mode():
    part('U9','TPS22918','TPS22918DBVR','TPS22918DBVR','Package_TO_SOT_SMD:SOT-23-6',70,80,
         {1:'5V_SYS',2:'GND',3:'AN_PWR',4:'CT_AN',5:'5V_AN',6:'5V_AN'},TI+'tps22918.pdf')
    part('U10','TPS7A20','TPS7A2018PDBVR','TPS7A2018PDBVR',SOT5,70,170,
         {1:'5V_SYS',2:'GND',3:'PDM_PWR',4:'NC_U10_4',5:'1V8_PDM'},TI+'tps7a20.pdf')
    for args in [('C16','1uF','5V_SYS','GND',155,65),('C17','1uF','5V_AN','GND',205,65),
                 ('C18','1nF','CT_AN','GND',155,110),('R15','100k','AN_PWR','GND',205,110),
                 ('C19','1uF','5V_SYS','GND',155,155),('C20','4.7uF','1V8_PDM','GND',205,155),
                 ('C21','100nF','1V8_PDM','GND',155,200),('R16','100k','PDM_PWR','GND',205,200)]:p(*args)
    tmux('U11','1V8_IO','MIC_SWITCH_EN_N','MIC_MODE',
         [('ACP_MIC'+s, f'ANA_IN_{i}', 'PDM_DATA_'+s) for i,s in enumerate('ABCD',1)],315,100)
    p('C22','100nF','1V8_IO','GND',285,165)
    p('R17','100k','1V8_IO','MIC_PATH_EN_N',355,165)
    part('SW1','SW_SPDT','ANA / PDM','JS102011SAQN','Button_Switch_SMD:SW_SPDT_CK_JS102011SAQN',315,215,
         {1:'GND',2:'MIC_MODE',3:'1V8_IO'},'https://www.ckswitches.com/media/1422/js.pdf')


def mic_guard():
    part('U21','AUP17','SN74AUP1G17DBVR','SN74AUP1G17DBVR',SOT5,75,75,
         {1:'NC_U21_1',2:'INPUT_OK',3:'GND',4:'MIC_INPUT_OK',5:'1V8_IO'},TI+'sn74aup1g17.pdf')
    part('U22','AUP14','SN74AUP1G14DBVR','SN74AUP1G14DBVR',SOT5,75,160,
         {1:'NC_U22_1',2:'MIC_PATH_EN_N',3:'GND',4:'MIC_ARM_CLK',5:'1V8_IO'},TI+'sn74aup1g14.pdf')
    for ref,x,y in [('U21',75,75),('U22',75,160)]:
        b.PARTS[BOARD,ref]['ref_pos']=(x+7.62,y-25.4,x+7.62,y-22.86)
    part('U20','AUP74','SN74AUP1G74DCUR','SN74AUP1G74DCUR',
         'Package_SO:VSSOP-8_2.3x2mm_P0.5mm',200,105,
         {1:'MIC_ARM_CLK',2:'1V8_IO',3:'NC_U20_3',4:'GND',5:'MIC_POWER_ARMED',6:'MIC_INPUT_OK',7:'1V8_IO',8:'1V8_IO'},TI+'sn74aup1g74.pdf')
    part('U19','AUP1G97','SN74AUP1G97DCKR','SN74AUP1G97DCKR',
         'ChirpArray:TI_DCK0006A',325,100,
         {1:'1V8_IO',2:'GND',3:'MIC_PATH_EN_N',4:'MIC_SWITCH_EN_N',5:'1V8_IO',6:'MIC_POWER_ARMED'},
         TI+'sn74aup1g97.pdf')
    b.PARTS[BOARD,'U19']['ref_pos']=(332.62,74.6,332.62,77.14)
    for ref,x,y in [('C25',370,70),('C26',200,160),('C27',125,75),('C28',125,160)]:
        p(ref,'100nF','1V8_IO','GND',x,y)
    p('R19','330k','INPUT_OK','GND',25,160)
    p('R20','100k','1V8_IO','MIC_SWITCH_EN_N',370,160)


def input_guard():
    part('U103','TPS3808E','TPS3808EG01DBVRQ1','TPS3808EG01DBVRQ1',
         'Package_TO_SOT_SMD:SOT-23-6',480,105,
         {1:'INPUT_OK',2:'GND',3:'NC_U103_3',4:'NC_U103_4',5:'INPUT_SENSE',6:'3V3_AON'},
         TI+'tps3808e-q1.pdf')
    b.PARTS[BOARD,'U103']['ref_pos']=(487.62,79.6,487.62,82.14)
    p('R104','1M','VIN_PROTECTED','INPUT_DIV_MID',430,200,
      mpn='RT0603BRD071ML',source='https://www.yageo.com/en/Product/Index/rchip/rt')
    p('R108','909k','INPUT_DIV_MID','INPUT_SENSE',465,200,
      mpn='RT0603BRE07909KL',source='https://yageogroup.com/content/datasheet/asset/file/PYU-RT_1-TO-0-01_ROHS_L')
    p('R105','100k','INPUT_SENSE','GND',500,200,
      mpn='RT0603BRD07100KL',source='https://www.yageo.com/en/Product/Index/rchip/rt')
    p('R106','100k','3V3_AON','INPUT_OK',550,200)
    p('C109','100nF','3V3_AON','GND',555,100)


def reserve_bank():
    p('R107','330','VIN_PROTECTED','VIN_RESERVE',450,245,
      fp='Resistor_SMD:R_2512_6332Metric',mpn='3522330RFT',
      source='https://www.te.com/en/product-3-2176231-7.html')
    part('D103','D_Schottky','STPS3L40UF','STPS3L40UF','ChirpArray:D_ST_SMB_Flat',530,245,
         {1:'VIN_PROTECTED',2:'VIN_RESERVE'},'https://www.st.com/resource/en/datasheet/stps3l40.pdf')
    for i in range(10):
        p('C'+str(130+i),'22uF','VIN_RESERVE','GND',435+(i%5)*30,300+(i//5)*45)


def analog_inputs():
    for i,y in enumerate([55,115,175,235],1):
        part(f'JA{i}','GH4',f'ANALOG {i}','BM04B-GHS-TBT(LF)(SN)',GH4,55,y,
             {1:'GND',2:f'AOUT_{i}',3:'GND',4:'5V_AN','MP':'GND'},GH)
        p(f'RA{i}','33k',f'AOUT_{i}',f'ANA_RC_{i}',125,y)
        p(f'CA{i}','1uF',f'ANA_RC_{i}',f'ANA_IN_{i}',190,y)
        p(f'RB{i}','1M',f'ANA_IN_{i}','GND',255,y)
        part(f'DA{i}','BAT54S','BAT54S','BAT54S,215','Package_TO_SOT_SMD:SOT-23',335,y,
             {1:'GND',2:'1V8_IO',3:f'ANA_IN_{i}'},'https://assets.nexperia.com/documents/data-sheet/BAT54S.pdf')


def pdm_ports():
    for ref,x in [('U12',90),('U13',280)]:
        part(ref,'LVC2G125','SN74LVC2G125DCTR','SN74LVC2G125DCTR','ChirpArray:TI_DCT0008A',x,70,
             {1:'GND',2:'ACP_CLK_DMIC',3:ref+'_CLK2',4:'GND',5:'ACP_CLK_DMIC',6:ref+'_CLK1',7:'GND',8:'1V8_PDM'},TI+'sn74lvc2g125.pdf')
    p('C23','100nF','1V8_PDM','GND',170,65)
    p('C24','100nF','1V8_PDM','GND',365,65)
    p('R18','100k','ACP_CLK_DMIC','GND',190,110)
    for i in range(1,9):
        x=65+(i-1)%4*95;y=135+(i-1)//4*75
        source=f'U{12+(i-1)//4}_CLK{1+((i-1)//2)%2}'
        p(f'RD{i}','33',source,f'PDM_CLK_{i}',x-25,y-20)
        part(f'JD{i}','GH6',f'PDM {i} / '+('L' if i%2 else 'R'),'BM06B-GHS-TBT(LF)(SN)',GH6,x,y+15,
             {1:'1V8_PDM',2:'GND',3:f'PDM_CLK_{i}',4:'GND',5:'PDM_DATA_'+'ABCD'[(i-1)//2],6:'GND' if i%2 else '1V8_PDM','MP':'GND'},GH)


def pdm_mic():
    part('JD0','GH6','Cable to carrier JD1..8','BM06B-GHS-TBT(LF)(SN)',GH6,65,100,
         {1:'1V8_PDM',2:'GND',3:'PDM_CLK',4:'GND',5:'PDM_DATA',6:'LR_SEL','MP':'GND'},GH)
    part('UD1','IM73D122','IM73D122V01XTMA1','IM73D122V01XTMA1','ChirpArray:IM73D122V01',185,100,
         {1:'MIC_DATA',2:'1V8_PDM',3:'PDM_CLK',4:'LR_SEL',5:'GND'},IM73)
    p('CD1','1uF','1V8_PDM','GND',285,80)
    p('RD0','100','MIC_DATA','PDM_DATA',285,125)
    flag('#FLG01','1V8_PDM',55,180);flag('#FLG02','GND',95,180)


def adapter(variant):
    mic,bias,ldo,rl={
        'A-PUI':('AOM-5024L-HD-R','3V0_BIAS','TPS7A2030PDBVR','2.2k'),
        'A-CMC':('CMC-6035-130T','2V0_BIAS','TPS7A0220PDBVR','2.2k'),
        'A-EM272':('EM272J','5V_AN',None,'3.9k'),
    }[variant]
    mic_source={'A-PUI':'https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf',
                'A-CMC':'https://www.sameskydevices.com/product/audio/microphones/electret-condenser-microphones/cmc-6035-130t',
                'A-EM272':'https://www.primocorp.co.jp/product-corp/fileview/11/EM272J.pdf'}[variant]
    part('JA0','GH4','Cable to carrier JA1..4','BM04B-GHS-TBT(LF)(SN)',GH4,60,65,
         {1:'GND',2:'AOUT',3:'GND',4:'5V_AN','MP':'GND'},GH)
    part('UA2','TPS7A20','TPS7A2033PDBVR','TPS7A2033PDBVR',SOT5,170,60,
         {1:'5V_AN',2:'GND',3:'5V_AN',4:'NC_UA2_4',5:'3V3_AMP'},TI+'tps7a20.pdf')
    p('C1','1uF','5V_AN','GND',250,55);p('C2','1uF','3V3_AMP','GND',305,55)
    if ldo:
        part('UA3','TPS7A20',ldo,ldo,SOT5,60,135,
             {1:'5V_AN',2:'GND',3:'5V_AN',4:'NC_UA3_4',5:bias},TI+('tps7a02' if variant=='A-CMC' else 'tps7a20')+'.pdf')
        p('C3','1uF','5V_AN','GND',125,120);p('C4','1uF',bias,'GND',175,120)
    p('R1','100',bias,'BIAS_FILTER',235,120)
    p('C5','47uF','BIAS_FILTER','GND',285,120)
    p('RL1',rl,'BIAS_FILTER','MIC_PLUS',340,120)
    part('MA1','ECM_WIRES',mic,mic,'ChirpArray:ECM_Lead_Wire_Pads',60,205,
         {1:'MIC_PLUS',2:'GND'},mic_source)
    p('C6','1uF','MIC_PLUS','AMP_IN',140,195)
    p('R2','100k','AMP_IN','VREF',195,195)
    part('UA1','OPA376','OPA376AIDBVR','OPA376AIDBVR',SOT5,280,195,
         {1:'AMP_OUT',2:'GND',3:'AMP_IN',4:'AMP_FB',5:'3V3_AMP'},TI+'opa376.pdf')
    p('R3','100','AMP_OUT','AOUT',355,190)
    p('R4','10k','3V3_AMP','VREF',35,235)
    p('R5','10k','VREF','GND',80,235)
    p('C7','47uF','VREF','GND',125,235)
    p('R6','10k','AMP_FB','VREF',175,235)
    p('R7','30.1k','AMP_OUT','AMP_FB',235,235)
    part('JP1','GainJumper','Closed 1x / Open 4.01x','PCB solder bridge',
         'Jumper:SolderJumper-2_P1.3mm_Open_Pad1.0x1.5mm',300,235,
         {1:'AMP_OUT',2:'AMP_FB'},pcb_feature=True)
    p('C8','100nF','3V3_AMP','GND',365,235)
    flag('#FLG01','5V_AN',345,55);flag('#FLG02','GND',385,55)


def footprint(name, body, pads, extra='', descr=''):
    w,h=body
    # Include the leads, not just the package body, in the courtyard.
    halfx,halfy=w/2,h/2
    for pad in pads:
        node=b.parse(pad);at=b.child(node,'at');size=b.child(node,'size')
        halfx=max(halfx,abs(float(at[1]))+float(size[1])/2)
        halfy=max(halfy,abs(float(at[2]))+float(size[2])/2)
    halfx,halfy=round(halfx+.25,3),round(halfy+.25,3)
    text=f'''(footprint "{name}" (version 20241229) (generator "chirparray") (layer "F.Cu")
(descr {b.q(descr)}) (attr smd)
(property "Reference" "REF**" (at 0 {-h/2-1.1} 0) (layer "F.SilkS") (effects (font (size 0.8 0.8)(thickness 0.12))))
(property "Value" "{name}" (at 0 {h/2+1.1} 0) (layer "F.Fab") (effects (font (size 0.7 0.7)(thickness 0.1))))
(fp_rect (start {-w/2} {-h/2})(end {w/2} {h/2})(stroke (width 0.1)(type default))(fill none)(layer "F.Fab"))
(fp_rect (start {-halfx} {-halfy})(end {halfx} {halfy})(stroke (width 0.05)(type default))(fill none)(layer "F.CrtYd"))
'''+ '\n'.join(pads)+'\n'+extra+'\n)\n'
    if name=='ECM_Lead_Wire_Pads':text=text.replace('(attr smd)','(attr through_hole)')
    b.parse(text)
    (HERE/'ChirpArray.pretty'/(name+'.kicad_mod')).write_text(text)


def smd(num,x,y,w,h,layers='"F.Cu" "F.Paste" "F.Mask"'):
    return f'(pad {b.q(num)} smd roundrect (at {x} {y})(size {w} {h})(layers {layers})(roundrect_rratio 0.1))'


def footprints():
    footprint('L_TDK_VLS3015CX',(3.2,3.2),[smd(1,-1,0,1,3),smd(2,1,0,1,3)],
              descr='TDK VLS3015CX-1 p3: 1x3mm pads, 1mm inner gap; body max3.2x3.2, height1.5')
    footprint('L_Cjiang_FXL0530',(5.75,5.4),[smd(1,-2.05,0,1.9,2.5),smd(2,2.05,0,1.9,2.5)],
              descr='Cjiang FXL0530 p3-4: inner gap2.2, outer span6.0, pad height2.5; body max5.75x5.4')
    # TI DCK0006A, drawing 4214835/D (11/2024): centres 2.2, pitch .65.
    footprint('TI_DCK0006A',(1.25,2.0),
        [smd(n,x,y,.9,.4) for n,x,y in [(1,-1.1,-.65),(2,-1.1,0),(3,-1.1,.65),(4,1.1,.65),(5,1.1,0),(6,1.1,-.65)]],
        '(fp_circle (center -.45 -.8)(end -.35 -.8)(stroke(width .1)(type default))(fill solid)(layer "F.Fab"))',
        'TI DCK0006A manufacturer land 4214835/D; 6x0.9x0.4 mm, row centres2.2, pitch0.65')
    # ST STPS3L40 Rev5 Fig13: pad 1.20 x 2.07, centres 4.64, overall 5.84 mm.
    footprint('D_ST_SMB_Flat',(5.6,3.95),[smd(1,-2.32,0,1.2,2.07),smd(2,2.32,0,1.2,2.07)],
              '(fp_line (start -1.65 -1.4)(end -1.65 1.4)(stroke(width .15)(type default))(layer "F.Fab"))',
              'ST STPS3L40UF SMB Flat; cathode pad1; DS1947 Rev5 Fig13 recommended land')
    # TI DCT0008A drawing 4220784/D, Oct 2025: row centres 3.8, NOT 4.3 mm.
    pads=[]
    for i in range(4):
        pads += [smd(i+1,-1.9,round(-.975+.65*i,3),1.1,.4),smd(8-i,1.9,round(-.975+.65*i,3),1.1,.4)]
    footprint('TI_DCT0008A',(3,3),pads,
              '(fp_circle (center -1.35 -1.3)(end -1.2 -1.3)(stroke (width 0.1)(type default))(fill solid)(layer "F.Fab"))',
              'TI DCT0008A manufacturer land; 8x1.1x0.4, row centres3.8, pitch0.65; assembly review pending')
    # Engineering land based on Murata package dimensions; not a manufacturer land recommendation.
    footprint('L_Murata_DFE201612E',(2,1.6),[smd(1,-.85,0,1,1.9),smd(2,.85,0,1,1.9)],
              descr='DFE201612E body2.0x1.6; proposed land1.0x1.9 centres1.7; PCBA land acceptance pending')
    footprint('ECM_Lead_Wire_Pads',(5.08,2.54),[
        f'(pad "{i}" thru_hole {"rect" if i==1 else "circle"} (at {x} 0)(size 2 2)(drill 1)(layers "*.Cu" "*.Mask"))'
        for i,x in [(1,-1.27),(2,1.27)]],
        '(fp_text user "+" (at -1.27 -1.65 0)(layer "F.SilkS")(effects(font(size .8 .8)(thickness .12))))\n'
        '(fp_text user "-" (at 1.27 -1.65 0)(layer "F.SilkS")(effects(font(size .8 .8)(thickness .12))))',
        'Manual solder pads for external capsule wires; NOT capsule body outline; strain relief external')
    pads=[]
    for num,x,y in [(1,-.85,1.5),(2,-.85,.8),(3,.85,1.5),(4,.85,.8)]:
        # SMD land: 0.05 mm mask overlap per side, 0.75 x 0.45 mm exposed.
        pads.append(f'(pad "{num}" smd rect (at {x} {y})(size .85 .55)(layers "F.Cu" "F.Mask")(solder_mask_margin -.05))')
        pads.append(f'(pad "" smd oval (at {x} {y})(size .65 .4)(layers "F.Paste"))')
    # Ground copper ring, r=.58..1.04. Anchor is ON the ring, not in the sound port.
    pads.append('''(pad "5" smd custom (at .81 -.68)(size .2 .2)(layers "F.Cu")
(options (clearance outline)(anchor circle))
(primitives (gr_circle (center -.81 0)(end 0 0)(width .46)(fill none))))''')
    pads.append('(pad "" np_thru_hole circle (at 0 -.68)(size .8 .8)(drill .8)(layers "*.Cu" "*.Mask"))')
    extra='(fp_circle (center 0 -.68)(end .8 -.68)(stroke(width .4)(type default))(fill none)(layer "F.Mask"))\n'
    # Curved stencil windows: radial limits 0.6..1.0 mm, rounded ends r=0.2.
    # A 22-degree centreline arc leaves >=0.12 mm between adjacent windows.
    # This is a documented DFM adaptation of Fig.13, not a digitized master.
    for deg in range(30,360,60):
        angle=math.radians(deg);cx=.8*math.cos(angle);cy=.8*math.sin(angle)
        points=[]
        def point(x,y):
            points.append((x*math.cos(angle)-y*math.sin(angle)-cx,
                           x*math.sin(angle)+y*math.cos(angle)-cy))
        for t in range(-11,12):
            rad=math.radians(t);point(math.cos(rad),math.sin(rad))
        for t in range(11,192,3):
            rad=math.radians(t);point(.8*math.cos(math.radians(11))+.2*math.cos(rad),
                                     .8*math.sin(math.radians(11))+.2*math.sin(rad))
        for t in range(11,-12,-1):
            rad=math.radians(t);point(.6*math.cos(rad),.6*math.sin(rad))
        for t in range(169,350,3):
            rad=math.radians(t);point(.8*math.cos(math.radians(-11))+.2*math.cos(rad),
                                     .8*math.sin(math.radians(-11))+.2*math.sin(rad))
        pts=' '.join(f'(xy {x:.6f} {y:.6f})' for x,y in points)
        pads.append(f'(pad "" smd custom (at {cx:.6f} {cy-.68:.6f})(size .1 .1)(layers "F.Paste")'
                    f'(options (clearance outline)(anchor circle))(primitives (gr_poly (pts {pts})(width 0)(fill yes))))')
    extra+='(fp_circle (center -.85 1.5)(end -.75 1.5)(stroke(width .08)(type default))(fill solid)(layer "F.Fab"))'
    footprint('IM73D122V01',(3,4),pads,extra,
        'Infineon DS Fig12/13; top view pin1 bottom left, NPTH0.8 at(0,-.68); ring copper r.58..1.04; SMD mask, curved 6-window stencil, documented DFM adaptation')


NOTES = {
 'carrier':[(15,30,'8ch PDM or 4ch analog / <=48 kHz / BLE available while main recording power is OFF.'),(15,40,'Global labels connect all nine carrier sheets. 48 kHz synchronization is UNCONFIRMED.'),(15,50,'Analog clamp qualification, PCB routing and PCBA preparation remain before hardware release.')],
 'carrier_spresense':[(200,85,'J1.79 is an OUTPUT from Spresense; do not inject external 1.8 V.'),
  (200,95,'PWR_FLAG declares that external source for ERC; it is not a component.'),
  (200,115,'Unused contacts are individually marked NC, including MICBIAS and ACP_VSYS.'),
  (200,135,'GPIO allocation is exclusive: no PWM / I2C1 / SPI4 on control pins.'),
  (200,155,'48 kHz inter-channel synchronization is UNCONFIRMED for localization.')],
 'carrier_sd_power':[(15,30,'U3 DLC package has 8 pins and NO exposed pad. VSET 267k selects 3.3 V.'),
  (15,120,'Input C3: verify >=4.7 uF effective at 5 V; C4: verify >=11 uF effective at 3.3 V.'),
  (235,195,'OE is enabled only after SD power and bus are ready.')],
 'carrier_sd_bus':[(15,30,'U5/U6: EN=1 isolates. SEL=0 routes A contacts. Unused contacts remain NC.'),
  (280,175,'CMD/DAT use U7 internal pull-ups.'),
  (280,185,'R10..R14 omitted; no signal stubs.'),
  (280,195,'No clock pull-up.'),
  (15,280,'J3 pin9=CD-B, pin10=CD-A; closes on insertion. All SH pads -> GND. U7 SEL=0 selects B0.')],
 'carrier_mic_mode':[(15,30,'Default: AN_PWR=0, PDM_PWR=0, MIC_PATH_EN_N=1. Enable only the chosen microphone rail.'),
  (15,245,'SW1: pin2 common; pin1 ANA/GND; pin3 PDM/1.8 V. Operate only while main power is OFF.'),
  (15,255,'ANA: enable AFE bias, wait >=2 s initially, then connect U11; isolate U11 BEFORE power-down.')],
 'carrier_analog':[(15,30,'33k + 1uF + BAT54S. Room-temperature clamp candidate; cold / sustained transient qualification PENDING.'),
  (15,280,'Estimated passband gain 0.590 at Rin=50k, bleed=1M. Prototype only: inspect negative transients and rail injection.')],
 'carrier_pdm':[(15,30,'One source clock -> 4 buffer outputs -> 8 individually terminated cables. Ioff-rated buffers.'),
  (15,280,'JD odd: LR=GND. JD even: LR=1V8_PDM. Cable 1:1, <=20 cm; no hot plug. Clock timing requires measurement.')],
 'carrier_mic_guard':[(15,30,'INPUT_OK=0 overrides the MCU and isolates U11. R17 keeps the MCU request HIGH during reset.'),
  (15,200,'Supply fault clears U20. Recovery alone cannot re-arm; MCU must request HIGH then LOW.'),
  (15,215,'J4 pin4 is now INPUT_OK, not GND. PWR12 J103 pin4 must match; harness is not hot-pluggable.'),
  (15,235,'U22 creates a rising clock on MCU enable (HIGH to LOW). U21 cleans the asynchronous clear edge.'),
  (15,250,'Prototype design review only. INPUT_OK is not an audio-DVDD measurement.')],
 'PDM-mic':[(15,30,'One microphone per board; 8 boards for 8 channels. LR arrives through the 1:1 cable.'),
  (15,225,'Bottom acoustic port: PCB NPTH diameter 0.8 mm. Do not obstruct port with solder, flux or coating.'),
  (15,235,'Keep all-layer copper away from acoustic bore; ring pad5 is GND. Stencil/assembly review is pending.'),
  (15,245,'RD0 is at the microphone output, not at the carrier. CD1 must be adjacent to VDD.')],
}


def note_text(page, title):
    rows=[(15,15,title)] + NOTES.get(page,[])
    if page.startswith('A-'):
        rows += [(15,30,'Amplified adapter; JP1 initially CLOSED (1x). Open for 4.01x. Manually solder JP1 closed for initial 1x; manual capsule wires.'),
                 (15,280,'Wait >=2 s initially for bias settling. Acoustic vent and enclosure are separate; verify noise with the final vent.')]
    return '\n'.join(f'(text {b.q(t)} (at {x} {y} 0)(effects(font(size {1.524 if y==15 else 1.016} {1.524 if y==15 else 1.016}))(justify left))(uuid "{b.uid(page+t)}"))' for x,y,t in rows)


def write_all():
    (HERE/'ChirpArray.kicad_sym').write_text('(kicad_symbol_lib (version 20241209)(generator "chirparray")\n'+'\n'.join(b.dump(s) for s in b.SYMS.values())+'\n)\n')
    boards=['PWR12','carrier','PDM-mic','A-PUI','A-CMC','A-EM272']
    for board in boards:
        pages=[board]+(list(PAGES) if board=='carrier' else [])
        root=b.uid(board+'/root')
        for page in pages:
            sheetid=b.uid(page+'/sheet')
            rootpath=root if page==board else root+'/'+sheetid
            selected=[ref for (bo,ref),d in b.PARTS.items() if bo==board and d.get('sheet',bo)==page]
            cache=[]
            for key in sorted({b.PARTS[board,ref]['symbol'] for ref in selected}):
                s=copy.deepcopy(b.SYMS[key]);s[1]='ChirpArray:'+key;cache.append(b.dump(s))
            title=PAGES.get(page,page+' - recording schematic review')
            paper='A2' if board=='PWR12' else 'A3'
            text=f'(kicad_sch(version 20250114)(generator "chirparray")(uuid "{root if page==board else b.uid(page+"/file")}")(paper "{paper}")\n(lib_symbols '+ '\n'.join(cache)+')\n'
            text+='(title_block(title '+b.q(title)+')(date "2026-09-09")(rev "A-recording-1")(company "ChirpArray")(comment 1 "Schematic review only; PCB, PCBA and hardware validation pending"))\n'
            if page=='PWR12':text+=b.notes(page)
            elif page=='carrier_control':
                text+=b.notes('carrier').replace('Carrier control - always-on BLE, RTC, UART isolation and main-power latch','Carrier - BLE / RTC / main power; recording circuits on child sheets').replace('CONTROL SUBCIRCUIT ONLY. XMAIN1 represents J1 connections; it is not an added connector.','Rev.A recording CAD. Global net labels connect all carrier pages. Not a production release.')
            elif page=='carrier':
                text+=note_text(page,'ChirpArray Rev.A - carrier schematic index')
                for i,name in enumerate(PAGES):
                    x=35+(i%2)*190;y=75+(i//2)*48
                    sid=b.uid(name+'/sheet')
                    text+=f'''(sheet(at {x} {y})(size 150 22)(stroke(width .1524)(type default))(fill(color 0 0 0 0))(uuid "{sid}")
(property "Sheetname" {b.q(name.removeprefix('carrier_'))}(at {x} {y-1.27} 0)(effects(font(size 1.27 1.27))(justify left bottom)))
(property "Sheetfile" {b.q(name+'.kicad_sch')}(at {x} {y+23.27} 0)(effects(font(size 1.016 1.016))(justify left top)))
(instances(project "carrier"(path "/{root}"(page "{i+2}")))))\n'''
                    text+=f'(text {b.q(PAGES[name])}(at {x+5} {y+11} 0)(effects(font(size 1.27 1.27))(justify left))(uuid "{b.uid(name+"/caption")}"))'
            else:text+=note_text(page,title)
            text+='\n'+b.label_wires(board,page,global_labels=board=='carrier')+'\n'
            text+='\n'.join(b.symbol_instance(board,ref,rootpath) for ref in selected)
            text+='\n(embedded_fonts no))\n'
            b.parse(text);(HERE/(page+'.kicad_sch')).write_text(text)
        if not (HERE/(board+'.kicad_pro')).exists():
            (HERE/(board+'.kicad_pro')).write_text(json.dumps({'meta':{'filename':board+'.kicad_pro','version':1}},indent=2)+'\n')
    rows=[];nets=[]
    for (board,ref),d in b.PARTS.items():
        for pin,net in b.NETS[board,ref].items():nets.append(dict(board=board,reference=ref,pin=pin,net=net,virtual=d['virtual']))
        if not d['virtual']:
            r={k:d[k] for k in ('board','reference','value','mpn','footprint','source')}
            r.update(sheet=d.get('sheet',board),dnp=d.get('dnp',False),pcb_feature=d.get('pcb_feature',ref=='J5'))
            rows.append(r)
    for name,data in [('recording-bom.csv',rows),('recording-nets.csv',nets)]:
        with (HERE/name).open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
    print(f'Generated {len(rows)} BOM rows; {len(nets)} pins; {sum(len(PAGES)+1 if b=="carrier" else 1 for b in boards)} sheets / {len(boards)} projects')


def main():
    global BOARD,PAGE
    b.init_symbols();symbols();b.design()
    del b.PARTS['carrier','XMAIN1'];del b.NETS['carrier','XMAIN1']
    for (bo,ref),d in b.PARTS.items():
        if bo=='carrier':d['sheet']='carrier_control'
    b.PARTS['carrier','C146']['x']=325.12
    BOARD=PAGE='PWR12';input_guard();reserve_bank()
    for board,flags in {
        'PWR12':[('12V_BAT',20,85),('GND',40,85),('VIN_PROTECTED',105,85),('5V_EXT',310,90),('3V3_AON',385,90)],
        'carrier':[('5V_EXT',20,265),('GND',145,265),('3V3_AON',180,265),('RTC_VBACKUP',225,100)],
    }.items():
        BOARD=board;PAGE='carrier_control' if board=='carrier' else board
        for i,(net,x,y) in enumerate(flags,1):flag(f'#FLG{i:02}',net,x,y)
    BOARD='carrier'
    for page,fn in [('carrier_spresense',spresense),('carrier_sd_power',sd_power),('carrier_sd_bus',sd_bus),
                    ('carrier_mic_mode',mic_mode),('carrier_analog',analog_inputs),('carrier_pdm',pdm_ports),
                    ('carrier_mic_guard',mic_guard)]:
        PAGE=page;fn()
    BOARD=PAGE='PDM-mic';pdm_mic()
    for variant in ('A-PUI','A-CMC','A-EM272'):
        BOARD=PAGE=variant;adapter(variant)
    footprints();write_all()


if __name__=='__main__':main()
