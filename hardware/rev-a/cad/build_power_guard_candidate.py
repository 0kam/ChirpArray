"""Create isolated A17 guard CAD from A16; routing/qualification are separate.

Never run over an existing candidate. Preserve all previously routed boards.
"""
import copy
import hashlib
import json
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
import build_control_schematics as s
import build_recording_schematics as r
from build_input_review_candidate import read, write, save, CLI

HERE=Path(__file__).resolve().parent
SRC=HERE/'input-review-candidate'
OUT=HERE/'power-guard-candidate'
PAGE='carrier_analog_guard'
REV='A17-POWER-GUARD'
DS='https://www.analog.com/media/en/technical-documentation/data-sheets/adg4612_4613.pdf'
POS={'U24':(110,28,0),'U25':(104,42,0),'U26':(112,42,0),
     'C31':(104,28,90),'C32':(104,47,0),'C33':(108,47,0),'C34':(115,47,0),
     'R25':(116,37,90)}


def add_sheet():
    s.init_symbols();r.symbols();r.BOARD='carrier';r.PAGE=PAGE
    r.box('ADG4612',[(3,'S1','passive'),(14,'S2','passive'),(11,'S3','passive'),(6,'S4','passive'),
                    (1,'IN1','input'),(16,'IN2','input'),(9,'IN3','input'),(8,'IN4','input')],
          [(2,'D1','passive'),(15,'D2','passive'),(10,'D3','passive'),(7,'D4','passive'),(12,'NC','no_connect')],
          power=[(13,'VDD','power_in')],ground=[(4,'VSS','power_in'),(5,'GND','power_in')])
    r.box('TXU0101',[(3,'A','input'),(5,'OE','input')],[(4,'BY','tri_state')],
          power=[(1,'VCCA','power_in'),(6,'VCCB','power_in')],ground=[(2,'GND','power_in')])
    m={4:'GND',5:'GND',13:'5V_SYS',12:'NC_U24_12',1:'ANA_GUARD_ON_5V',16:'ANA_GUARD_ON_5V',9:'ANA_GUARD_ON_5V',8:'ANA_GUARD_ON_5V'}
    for i,(sp,dp) in enumerate([(3,2),(14,15),(11,10),(6,7)],1):m[sp]=f'ANA_RAW_{i}';m[dp]=f'ANA_IN_{i}'
    r.part('U24','ADG4612','ADG4612BRUZ-REEL7','ADG4612BRUZ-REEL7',r.TMUX_FP,85,100,m,DS)
    r.part('U25','AUP14','SN74AUP1G14DBVR','SN74AUP1G14DBVR',r.SOT5,75,230,
           {1:'NC_U25_1',2:'MIC_SWITCH_EN_N',3:'GND',4:'ANA_GUARD_ON_IO',5:'1V8_IO'},r.TI+'sn74aup1g14.pdf')
    r.part('U26','TXU0101','TXU0101DBVR','TXU0101DBVR','Package_TO_SOT_SMD:SOT-23-6',210,230,
           {1:'1V8_IO',2:'GND',3:'ANA_GUARD_ON_IO',4:'ANA_GUARD_ON_5V',5:'1V8_IO',6:'5V_SYS'},r.TI+'txu0101.pdf')
    for ref,net,x,y in [('C31','5V_SYS',185,80),('C32','1V8_IO',75,300),('C33','1V8_IO',185,300),('C34','5V_SYS',255,300)]:r.p(ref,'100nF',net,'GND',x,y)
    r.p('R25','100k','ANA_GUARD_ON_5V','GND',185,135,mpn='0603WAF1003T5E',source='https://jlcpcb.com/partdetail/C25803')
    for i in range(1,5):
        y=65+(i-1)*80
        r.p(f'RI{i}','4.7k',f'ANA_REF_{i}',f'ANA_IN_{i}',340,y,
            mpn='0603WAF4701T5E',source='https://jlcpcb.com/partdetail/C23162')
        for ref,n1,n2,x in [(f'RBU{i}','1V8_IO',f'ANA_REF_{i}',405),(f'RBL{i}',f'ANA_REF_{i}','GND',460)]:
            r.p(ref,'1k',n1,n2,x,y,mpn='0805W8F1001T5E',fp='Resistor_SMD:R_0805_2012Metric',source='https://jlcpcb.com/partdetail/C17513')
        r.p(f'CB{i}','47uF',f'ANA_REF_{i}','GND',515,y)
        r.p(f'RPD{i}','47k','ACP_MIC'+'ABCD'[i-1],'GND',340,y+35,
            mpn='0603WAF4702T5E',source='https://jlcpcb.com/partdetail/C25819')
        py=8+(i-1)*15
        POS.update({f'RI{i}':(104,py,0),f'RBU{i}':(110,py,0),f'RBL{i}':(116,py,0),f'CB{i}':(112,py+6,0),f'RPD{i}':(104,py+6,0)})
    # Keep the control ICs below the four independent bias cells.
    POS.update({'U24':(110,72,0),'U25':(104,64,0),'U26':(112,64,0),
                'C31':(116,72,0),'C32':(104,69,0),'C33':(108,59,0),'C34':(116,64,0),'R25':(116,77,0)})
    tree=s.parse(f'(kicad_sch (version 20250114) (generator "chirparray") (uuid "{s.uid(PAGE+"/file")}") (paper "A2") (lib_symbols) '
                 f'(title_block (title "Analog power-off guard and independent bias") (date "2026-09-24") (rev "{REV}")))')
    keys={d['symbol'] for d in s.PARTS.values()}
    library=s.parse((OUT/'ChirpArray.kicad_sym').read_text())
    existing={x[1] for x in s.children(library,'symbol')}
    for key in sorted(keys):
        sym=copy.deepcopy(s.SYMS[key]);sym[1]='ChirpArray:'+key;s.child(tree,'lib_symbols').append(sym)
        if key not in existing:library.append(copy.deepcopy(s.SYMS[key]))
    root=s.uid('carrier/root');path=root+'/'+s.uid(PAGE+'/sheet')
    for (_,ref) in s.PARTS:tree.append(s.parse(s.symbol_instance('carrier',ref,path)))
    tree.extend(s.parse('(root '+s.label_wires('carrier',PAGE,True)+')')[1:])
    for y,note in [(15,'A17 prototype candidate. Normal shutdown: isolate, wait >=10 us, then disable microphone/audio power.'),
                   (355,'Four separate bias filters avoid a shared reference coupling the microphone channels.'),
                   (365,'ADG4612 accepts negative signals but passes them while ON: early isolation and rail hold-up are mandatory.'),
                   (375,'Leakage, charge injection, input bias and power-collapse waveforms remain prototype qualification items.')]:
        tree.append(s.parse(f'(text {s.q(note)} (at 15 {y} 0) (effects (font (size 1.016 1.016)) (justify left)) (uuid "{s.uid(PAGE+note)}"))'))
    save(OUT/(PAGE+'.kicad_sch'),tree);save(OUT/'ChirpArray.kicad_sym',library)
    tree=s.parse((OUT/'carrier.kicad_sch').read_text())
    tree.append(s.parse(f'(sheet (at 210 267) (size 150 15) (stroke (width .1524) (type default)) (fill (color 0 0 0 0)) '
                       f'(uuid "{s.uid(PAGE+"/sheet")}") (property "Sheetname" "analog_guard" (at 210 265.73 0) (effects (font (size 1.27 1.27)) (justify left bottom))) '
                       f'(property "Sheetfile" "{PAGE}.kicad_sch" (at 210 283.27 0) (effects (font (size 1.016 1.016)) (justify left top))) '
                       f'(instances (project "carrier" (path "/{root}" (page "11")))))'))
    save(OUT/'carrier.kicad_sch',tree)


def change_existing():
    f=OUT/'carrier_analog.kicad_sch';tree=s.parse(f.read_text())
    ids={s.uid(f'carrier/{ref}{i}/2/label') for ref in ['CA'] for i in range(1,5)}
    ids.update(s.uid(f'carrier/RB{i}/1/label') for i in range(1,5))
    for label in s.children(tree,'global_label'):
        if s.child(label,'uuid')[1] in ids:label[1]=label[1].replace('ANA_IN_','ANA_RAW_')
    for sym in s.children(tree,'symbol'):
        props={x[1]:x for x in s.children(sym,'property')}
        if props['Reference'][2] in ['RA1','RA2','RA3','RA4']:
            props['Value'][2]='15k';props['MPN'][2]='0603WAF1502T5E';props['Datasheet'][2]='https://jlcpcb.com/partdetail/C22809'
    for text in s.children(tree,'text'):
        if '33k' in text[1]:text[1]='A17: 15k + 1uF -> negative-tolerant U24 -> U11. See analog_guard sheet for bias and leakage control.'
    save(f,tree)
    r.BOARD=r.PAGE='PWR12'
    for i in range(10):
        ref=f'C{140+i}'
        r.p(ref,'22uF','VIN_RESERVE','GND',55+(i%5)*70,300+(i//5)*45)
    f=OUT/'PWR12.kicad_sch';tree=s.parse(f.read_text());root=s.child(tree,'uuid')[1]
    for ref in [f'C{140+i}' for i in range(10)]:tree.append(s.parse(s.symbol_instance('PWR12',ref,root)))
    tree.extend(s.parse('(root '+s.label_wires('PWR12','PWR12')+')')[1:])
    tree.append(s.parse(f'(text "A17: reserve bank 22uF x20. Allow >=2 seconds charge before enabling microphones." (at 15 382 0) (effects (font (size 1.016 1.016)) (justify left)) (uuid "{s.uid("A17powernote")}"))'))
    save(f,tree)
    for f in list(OUT.glob('carrier*.kicad_sch'))+[OUT/'PWR12.kicad_sch']:
        tree=s.parse(f.read_text())
        if s.children(tree,'title_block'):s.child(s.child(tree,'title_block'),'rev')[1]=REV
        save(f,tree)


def metadata():
    rows=read(OUT/'recording-bom.csv');nets=read(OUT/'recording-nets.csv')
    for row in rows:
        if row['board']=='carrier' and row['reference'] in ['RA1','RA2','RA3','RA4']:
            row.update(value='15k',mpn='0603WAF1502T5E',source='https://jlcpcb.com/partdetail/C22809')
    for row in nets:
        if row['board']=='carrier' and row['reference'] in [f'{r}{i}' for r in ['CA','RB'] for i in range(1,5)] and row['net'].startswith('ANA_IN_'):
            row['net']=row['net'].replace('ANA_IN_','ANA_RAW_')
    for (board,ref),d in s.PARTS.items():
        row={k:d[k] for k in ['board','reference','value','mpn','footprint','source','sheet']};row.update(dnp=False,pcb_feature=False);rows.append(row)
        nets.extend(dict(board=board,reference=ref,pin=pin,net=net,virtual=False) for pin,net in s.NETS[board,ref].items())
    write(OUT/'recording-bom.csv',rows);write(OUT/'recording-nets.csv',nets)


def place(name):
    subprocess.run([str(CLI),'sch','export','netlist','--format','kicadxml','-o',str(OUT/'reports'/f'{name}.xml'),str(OUT/f'{name}.kicad_sch')],check=True)
    doc=ET.parse(OUT/'reports'/f'{name}.xml');board=s.parse((OUT/f'{name}.kicad_pcb').read_text())
    def ref(fp):return next(x[2] for x in s.children(fp,'property') if x[1]=='Reference')
    old={ref(f):f for f in s.children(board,'footprint')}
    info={(p.attrib['ref'],p.attrib['pin']):(net.attrib['name'],p.attrib) for net in doc.findall('./nets/net') for p in net.findall('node')}
    for comp in doc.findall('./components/comp'):
        refnum=comp.attrib['ref'];isnew=refnum not in old
        if isnew:
            lib,item=comp.findtext('footprint').split(':');base=OUT/'ChirpArray.pretty' if lib=='ChirpArray' else s.KICAD/'footprints'/(lib+'.pretty')
            fp=s.parse((base/(item+'.kicad_mod')).read_text());fp[1]=comp.findtext('footprint')
            fp[:]=[n for n in fp if not(isinstance(n,list) and n[0] in ['version','generator','generator_version','property'])]
            if name=='carrier':x,y,a=POS[refnum]
            else:
                i=int(refnum[1:])-140;x,y,a=16+(i%5)*6,41+(i//5)*6,0
            fp.extend([s.parse(f'(at {x} {y} {a})'),s.parse(f'(uuid "{s.uid(REV+"/pcb/"+name+refnum)}")'),
                       s.parse('(path '+s.q('/'+s.uid(name+'/root')+comp.find('sheetpath').attrib['tstamps']+comp.findtext('tstamps'))+')')])
            for pad in s.children(fp,'pad'):
                at=s.child(pad,'at')
                if len(at)==3:at.append(s.Atom(str(a)))
                else:at[3]=s.Atom(str(float(at[3])+a))
            board.append(fp);old[refnum]=fp
        fp=old[refnum]
        for key,value in [('Reference',refnum),('Value',comp.findtext('value')),('MPN',comp.findtext('fields/field[@name="MPN"]')),('Datasheet',comp.findtext('datasheet') or '')]:
            prop=next((x for x in s.children(fp,'property') if x[1]==key),None)
            if prop:prop[2]=value
            else:fp.append(s.parse(f'(property {s.q(key)} {s.q(value)} (at 0 0) (layer "F.Fab") (hide yes) (effects (font (size .65 .65) (thickness .1))))'))
        for pad in s.children(fp,'pad'):
            if not pad[1]:continue
            net,attrs=info[refnum,pad[1]]
            if net.startswith('unconnected-'):net=net.replace('/', '{slash}')
            pad[:]=[x for x in pad if not(isinstance(x,list) and x[0] in ['net','pinfunction','pintype'])]
            pad.append(s.parse('(net '+s.q(net)+')'))
            for key in ['pinfunction','pintype']:
                if key in attrs:pad.append(s.parse('('+key+' '+s.q(attrs[key])+')'))
    for item in list(board):
        if not isinstance(item,list):continue
        if item[0]=='zone':
            item[:]=[x for x in item if not(isinstance(x,list) and x[0] in ['filled_polygon','fill_segments'])]
            if s.children(item,'keepout'):continue
            for poly in s.children(item,'polygon'):
                for xy in s.children(s.child(poly,'pts'),'xy'):
                    if name=='carrier' and float(xy[1])>99:xy[1]=s.Atom(str(float(xy[1])+20))
                    if name=='PWR12' and float(xy[2])>37:xy[2]=s.Atom(str(float(xy[2])+12))
        if name=='carrier' and item[0] in ['segment','via'] and s.child(item,'net')[1].lstrip('/').startswith('ANA_IN_'):board.remove(item)
        if item[0]=='gr_line' and s.child(item,'layer')[1]=='Edge.Cuts':
            for pt in s.children(item,'start')+s.children(item,'end'):
                if name=='carrier' and float(pt[1])==100:pt[1]=s.Atom('120')
                if name=='PWR12' and float(pt[2])==38:pt[2]=s.Atom('50')
        if item[0]=='gr_text' and ('A16' in item[1] or item[1].startswith(name+' /')):item[1]=name+' / A17 GUARD'
    save(OUT/f'{name}.kicad_pcb',board)


def main():
    if OUT.exists():raise SystemExit('Refusing to overwrite A17 candidate.')
    shutil.copytree(SRC,OUT,ignore=shutil.ignore_patterns('reports','BOM-candidate','*.dsn','*.ses','*.lck','*-backups'))
    (OUT/'reports').mkdir()
    baseline={str(f.relative_to(SRC)):hashlib.sha256(f.read_bytes()).hexdigest() for f in SRC.glob('*.kicad_*')}
    add_sheet();change_existing();metadata()
    for name in ['carrier','PWR12']:place(name)
    (OUT/'reports/change-record.json').write_text(json.dumps({'revision':REV,'baseline':'A16-INPUT-REVIEW','baseline_sha256':baseline,
        'routed':False,'manufacturing_ready':False,'hardware_tested':False,
        'changes':['ADG4612 analog isolation with TXU0101 enable drive','15k series input and four independent 4.7k/1k/1k/47uF bias networks',
                   '47k ADC-side idle pulldowns','20 reserve capacitors; PWR12 50x50 mm; carrier 120x94 mm'],
        'qualification':'Conditional design model only. Leakage, charge injection, audio rails and transients untested.'},indent=2)+'\n')
    print(OUT)


if __name__=='__main__':main()
