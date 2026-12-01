"""Create the A18 normal-sequence study from immutable A16 CAD.

Initial placement only. Electrical adoption, routing and release are separate.
Uses existing schematic/placement writers; never overwrites a candidate.
"""
import copy
import hashlib
import json
import shutil
from pathlib import Path

import build_control_schematics as s
import build_recording_schematics as r
import build_power_guard_candidate as layout
from build_input_review_candidate import read, write, save

HERE = Path(__file__).resolve().parent
SRC = HERE / 'input-review-candidate'
OUT = HERE / 'low-loss-candidate'
REV = 'A18-LOW-LOSS-STUDY'
PAGE = 'carrier_analog_shunt'
DS = 'https://www.ti.com/lit/ds/symlink/tmux1111.pdf'
POS = {'U24': (94, 70, 0), 'C31': (94, 75, 0)}
for i in range(1, 5):
    POS['CF'+str(i)] = (69, 32+10*i, 0)
    POS['CB'+str(i)] = (74, 35+10*i, 0)


def sheet(page, title, notes):
    parts = {ref: d for (board, ref), d in s.PARTS.items() if board == 'carrier' and d['sheet'] == page}
    tree = s.parse(f'(kicad_sch (version 20250114) (generator "chirparray") '
                   f'(uuid "{s.uid(page+"/file")}") (paper "A3") (lib_symbols) '
                   f'(title_block (title {s.q(title)}) (date "2026-09-24") (rev "{REV}")))')
    for key in sorted({d['symbol'] for d in parts.values()}):
        sym = copy.deepcopy(s.SYMS[key]); sym[1] = 'ChirpArray:'+key
        s.child(tree, 'lib_symbols').append(sym)
    rootpath = s.uid('carrier/root')+'/'+s.uid(page+'/sheet')
    for ref in parts:
        tree.append(s.parse(s.symbol_instance('carrier', ref, rootpath)))
    tree.extend(s.parse('(root '+s.label_wires('carrier', page, True)+')')[1:])
    for y, text in notes:
        tree.append(s.parse(f'(text {s.q(text)} (at 15 {y} 0) '
            f'(effects (font (size 1.016 1.016)) (justify left)) (uuid "{s.uid(page+text)}"))'))
    save(OUT/(page+'.kicad_sch'), tree)


def analog_schematic():
    s.init_symbols(); r.symbols(); r.BOARD = 'carrier'; r.PAGE = 'carrier_analog'
    # Preserve connectors, diode options and their reference/pin identities.
    r.analog_inputs()
    for i, y in enumerate((55, 115, 175, 235), 1):
        del s.PARTS['carrier','RB'+str(i)]; del s.NETS['carrier','RB'+str(i)]
        s.PARTS['carrier','DA'+str(i)]['dnp'] = True
        s.PARTS['carrier', 'RA'+str(i)].update(value='1k', mpn='0603WAF1001T5E',
            source='https://jlcpcb.com/partdetail/C21190')
        # Two established 1uF parts avoid adding a new capacitor procurement SKU.
        r.p('CB'+str(i), '1uF', 'ANA_RC_'+str(i), 'ANA_IN_'+str(i), 240, y)
        r.p('CF'+str(i), '1nF', 'ANA_IN_'+str(i), 'GND', 285, y,
            mpn='CL10B102KB8NNNC', source='https://product.samsungsem.com/mlcc/CL10B102KB8NNN.do')
    sheet('carrier_analog', 'Low-loss analog input - electrical adoption pending', [
        (15, 'A18 STUDY: RA=1k; CA+CB=2uF; CF=1nF. RB DC loads removed.'),
        (28, 'DA1-4 DNP: no external clamp leakage or overload protection. Ordinary power sequencing required.'),
        (280, 'U24 grounds ANA_IN during ordinary startup/shutdown; see analog_shunt sheet.'),
    ])


def schematics():
    analog_schematic()
    r.PAGE = PAGE
    r.box('TMUX1112', [(1,'SEL1','input'),(16,'SEL2','input'),(9,'SEL3','input'),(8,'SEL4','input')],
        [(2,'D1','passive'),(15,'D2','passive'),(10,'D3','passive'),(7,'D4','passive'),
         (4,'NC1','no_connect'),(12,'NC2','no_connect')],
        power=[(13,'VDD','power_in')],
        ground=[(3,'S1','passive'),(14,'S2','passive'),(11,'S3','passive'),(6,'S4','passive'),(5,'GND','power_in')],
        width=50.8)
    mapping = {1:'MIC_SWITCH_EN_N',16:'MIC_SWITCH_EN_N',9:'MIC_SWITCH_EN_N',8:'MIC_SWITCH_EN_N',
        2:'ANA_IN_1',15:'ANA_IN_2',10:'ANA_IN_3',7:'ANA_IN_4',
        3:'GND',14:'GND',11:'GND',6:'GND',5:'GND',13:'5V_SYS',4:'NC_U24_4',12:'NC_U24_12'}
    r.part('U24','TMUX1112','TMUX1112PWR','TMUX1112PWR',r.TMUX_FP,100,110,mapping,DS)
    r.p('C31','100nF','5V_SYS','GND',235,75)
    sheet(PAGE, 'Four-channel startup/shutdown shunt', [
        (15, 'A18 STUDY - not approved for ordering. No powered-off analog protection in TMUX1112.'),
        (185, 'HIGH: U11 isolated, U24 shunts ON. LOW: U11 enabled, U24 shunts OFF.'),
        (200, 'Keep 5V_SYS stable while U24 clamps microphone power transitions.'),
        (215, 'Normal stop: isolate/shunt -> wait -> microphone OFF -> discharge -> SDK audio OFF -> main OFF.'),
        (230, 'Startup: establish isolation/shunt before microphone ON; settle before enabling U11.'),
        (245, 'Logic HIGH margin, settling, diode leakage and overload remain design-review gates.'),
    ])
    library = s.parse((OUT/'ChirpArray.kicad_sym').read_text())
    library.append(copy.deepcopy(s.SYMS['TMUX1112']))
    save(OUT/'ChirpArray.kicad_sym', library)
    root = s.parse((OUT/'carrier.kicad_sch').read_text())
    root.append(s.parse(f'(sheet (at 210 267) (size 150 15) (stroke (width .1524) (type default)) '
        f'(fill (color 0 0 0 0)) (uuid "{s.uid(PAGE+"/sheet")}") '
        '(property "Sheetname" "analog_shunt" (at 210 265.73 0) (effects (font (size 1.27 1.27)) (justify left bottom))) '
        f'(property "Sheetfile" "{PAGE}.kicad_sch" (at 210 283.27 0) (effects (font (size 1.016 1.016)) (justify left top))) '
        f'(instances (project "carrier" (path "/{s.uid("carrier/root")}" (page "11")))))'))
    save(OUT/'carrier.kicad_sch', root)
    for file in OUT.glob('carrier*.kicad_sch'):
        tree = s.parse(file.read_text())
        if s.children(tree, 'title_block'):
            s.child(s.child(tree, 'title_block'), 'rev')[1] = REV
        save(file, tree)


def metadata():
    rows = [x for x in read(OUT/'recording-bom.csv') if not (x['board']=='carrier' and x['sheet']=='carrier_analog')]
    replaced = {ref for board,ref in s.PARTS} | {'RB'+str(i) for i in range(1,5)}
    nets = [x for x in read(OUT/'recording-nets.csv') if not (x['board']=='carrier' and x['reference'] in replaced)]
    for (board,ref), d in s.PARTS.items():
        row = {key:d[key] for key in ('board','reference','value','mpn','footprint','source','sheet')}
        row.update(dnp=d.get('dnp',False), pcb_feature=False); rows.append(row)
        nets.extend(dict(board=board,reference=ref,pin=pin,net=net,virtual=False) for pin,net in s.NETS[board,ref].items())
    write(OUT/'recording-bom.csv', rows); write(OUT/'recording-nets.csv', nets)


def update_control_pullup():
    """Keep the U19 LOW-state load below the specified 20 uA test point."""
    values = {'Value':'120k', 'MPN':'0603WAF1203T5E',
              'Datasheet':'https://jlcpcb.com/partdetail/26551-0603WAF1203T5E/C25808'}
    for name, kind in [('carrier.kicad_pcb','footprint'),
                       ('carrier_mic_guard.kicad_sch','symbol')]:
        path = OUT/name; tree = s.parse(path.read_text())
        matches = [item for item in s.children(tree,kind)
                   if any(prop[1:3]==['Reference','R20'] for prop in s.children(item,'property'))]
        assert len(matches)==1
        for prop in s.children(matches[0],'property'):
            if prop[1] in values: prop[2] = values[prop[1]]
        save(path,tree)
    rows = read(OUT/'recording-bom.csv')
    row = next(row for row in rows if (row['board'],row['reference'])==('carrier','R20'))
    row.update(value=values['Value'],mpn=values['MPN'],source=values['Datasheet'])
    write(OUT/'recording-bom.csv',rows)


def mark_clamps_dnp():
    path=OUT/'carrier.kicad_pcb'; tree=s.parse(path.read_text())
    found=set()
    for fp in s.children(tree,'footprint'):
        ref=next(x[2] for x in s.children(fp,'property') if x[1]=='Reference')
        if ref in {'DA1','DA2','DA3','DA4'}:
            attr=s.child(fp,'attr')
            if 'dnp' not in attr:attr.append(s.Atom('dnp'))
            found.add(ref)
    assert len(found)==4
    save(path,tree)


def main():
    if OUT.exists():
        raise SystemExit('Refusing to overwrite A18 candidate.')
    shutil.copytree(SRC,OUT,ignore=shutil.ignore_patterns('reports','BOM-candidate','*.dsn','*.ses','*.lck','*-backups','README.md'))
    (OUT/'reports').mkdir()
    baseline = {str(f.relative_to(SRC)):hashlib.sha256(f.read_bytes()).hexdigest() for f in SRC.glob('*.kicad_*')}
    schematics(); metadata()
    tree = s.parse((OUT/'carrier.kicad_pcb').read_text())
    for fp in list(s.children(tree,'footprint')):
        ref = next(x[2] for x in s.children(fp,'property') if x[1]=='Reference')
        if ref in {'RB'+str(i) for i in range(1,5)}:
            tree.remove(fp)
    save(OUT/'carrier.kicad_pcb',tree)
    # Existing writer preserves unaffected pads and removes analog-input routing.
    # Undo its A17-only outline extension: the smaller A18 addition fits A16 size.
    layout.OUT=OUT; layout.POS=POS; layout.REV=REV
    layout.place('carrier')
    tree = s.parse((OUT/'carrier.kicad_pcb').read_text())
    for item in tree:
        if not isinstance(item,list):continue
        if item[0]=='zone' and not s.children(item,'keepout'):
            for poly in s.children(item,'polygon'):
                for xy in s.children(s.child(poly,'pts'),'xy'):
                    if float(xy[1])>119:xy[1]=s.Atom(str(float(xy[1])-20))
        if item[0]=='gr_line' and s.child(item,'layer')[1]=='Edge.Cuts':
            for xy in s.children(item,'start')+s.children(item,'end'):
                if float(xy[1])==120:xy[1]=s.Atom('100')
    for text in s.children(tree,'gr_text'):
        if 'A17 GUARD' in text[1]:text[1]='carrier / A18 STUDY'
    save(OUT/'carrier.kicad_pcb',tree)
    update_control_pullup()
    mark_clamps_dnp()
    record = {'revision':REV,'baseline':'A16-INPUT-REVIEW','baseline_sha256':baseline,
        'routed':False,'manufacturing_ready':False,'hardware_tested':False,'adoption':'NOT_ADOPTED',
        'changes':['RA 33k -> 1k; RB DC bleeds removed','CA+CB two existing 1uF parts in parallel; CF 1nF to GND',
                   'TMUX1112PWR U24 shunt with 5V_SYS supply; shared U11 disable control',
                   'BAT54S DA1-4 not assembled; footprints retained, no overload protection claimed',
                   'A16 power board and microphone adapters unchanged; carrier remains 100x94 mm'],
        'open_design_gates':['U19/U24 DC logic margins and switching load','Normal startup/stop settling and rail ordering',
                             'Diode leakage, recording DC offset and large-signal input bounds',
                             'Full routing, DRC, independent connectivity, DFM and manufacturing outputs']}
    (OUT/'reports/change-record.json').write_text(json.dumps(record,indent=2)+'\n')
    assert all(hashlib.sha256((SRC/f).read_bytes()).hexdigest()==h for f,h in baseline.items())
    print(OUT)


if __name__ == '__main__':
    main()
