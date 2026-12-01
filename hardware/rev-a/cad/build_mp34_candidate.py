"""Generate the independent MP34 comparison board; never modify A16.

The generated PCB has component placement and microphone fanout only.
The routed PCB and its native check report are the deliverables.
"""
import copy
import csv
import json
import shutil
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET

import build_control_schematics as s
import build_recording_schematics as r

HERE = Path(__file__).resolve().parent
SRC = HERE / 'input-review-candidate'
OUT = HERE / 'pdm-comparison-candidate'
NAME = 'PDM-MP34'
DS = 'https://www.st.com/resource/en/datasheet/mp34dt06j.pdf'
CLI = '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli'
POS = {'JD0': (9, 13, 0), 'UD1': (9, 5, 0),
       'CD1': (15, 8.3, 0), 'CD2': (12, 8.3, 0), 'RD0': (6.2, 8.4, 0)}


def save(path, tree):
    path.write_text(s.dump(tree) + '\n')


def csvfile(path, rows):
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)


def main():
    if OUT.exists():
        raise SystemExit('Refusing to overwrite comparison CAD (including manual routing).')
    OUT.mkdir(); (OUT/'reports').mkdir(); (OUT/'ChirpArray.pretty').mkdir()
    for name in ['fp-lib-table', 'sym-lib-table']:
        shutil.copy2(SRC/name, OUT/name)
    shutil.copy2(SRC/'PDM-mic.kicad_pro', OUT/(NAME+'.kicad_pro'))
    s.init_symbols(); r.symbols()
    r.BOARD = r.PAGE = NAME
    r.box('MP34DT06J', [(3, 'CLK', 'input'), (2, 'LR', 'input')],
          [(4, 'DOUT', 'tri_state')], power=[(1, 'VDD', 'power_in')],
          ground=[(5, 'GND_RING', 'power_in')])
    r.part('JD0', 'GH6', 'Cable to carrier JD1..8', 'BM06B-GHS-TBT(LF)(SN)',
           r.GH6, 65, 100, {1:'1V8_PDM',2:'GND',3:'PDM_CLK',4:'GND',5:'PDM_DATA',6:'LR_SEL','MP':'GND'}, r.GH)
    r.part('UD1', 'MP34DT06J', 'MP34DT06JTR', 'MP34DT06JTR',
           'ChirpArray:MP34DT06J_ST_Fig12', 180, 100,
           {1:'1V8_PDM',2:'LR_SEL',3:'PDM_CLK',4:'MIC_DATA',5:'GND'}, DS)
    r.p('CD1', '1uF', '1V8_PDM', 'GND', 280, 80)
    r.p('CD2', '100nF', '1V8_PDM', 'GND', 335, 80)
    r.p('RD0', '100', 'MIC_DATA', 'PDM_DATA', 280, 135,
        mpn='0603WAF1000T5E', source='https://jlcpcb.com/partdetail/C22775')
    r.flag('#FLG01', '1V8_PDM', 65, 180); r.flag('#FLG02', 'GND', 105, 180)
    root = s.uid(NAME+'/root')
    sch = s.parse(f'(kicad_sch (version 20250114) (generator "chirparray") (uuid "{root}") (paper "A3") (lib_symbols) '
                  '(title_block (title "MP34DT06J comparison microphone") (date "2026-09-24") (rev "A17-MP34-EVAL")))')
    keys = {d['symbol'] for d in s.PARTS.values()}
    library = s.parse('(kicad_symbol_lib (version 20241209) (generator "chirparray"))')
    for key in sorted(keys):
        library.append(copy.deepcopy(s.SYMS[key]))
        sym = copy.deepcopy(s.SYMS[key]); sym[1] = 'ChirpArray:'+key
        s.child(sch, 'lib_symbols').append(sym)
    for (_, ref) in s.PARTS:
        sch.append(s.parse(s.symbol_instance(NAME, ref, root)))
    sch.extend(s.parse('(root '+s.label_wires(NAME, NAME)+')')[1:])
    for y, note in [(20,'MP34DT06J: separate evaluation board, 8 channels + 2 spares.'),
                    (30,'Same GH6 pinout; fit matching microphones to each shared DATA pair.'),
                    (210,'TOP acoustic port: no PCB sound hole. Do not wash, coat or obstruct the port.'),
                    (220,'Standard PCBA / MSL3. Follow ST DS12698 Rev3 picking and reflow instructions.'),
                    (230,'AXC receiver has zero specified DC noise margin with MP34: evaluate DATA levels and timing.')]:
        sch.append(s.parse(f'(text {s.q(note)} (at 15 {y} 0) (effects (font (size 1.016 1.016)) (justify left)) (uuid "{s.uid(NAME+note)}"))'))
    save(OUT/(NAME+'.kicad_sch'), sch); save(OUT/'ChirpArray.kicad_sym', library)
    # DS12698 Rev3 Fig12, PCB TOP view. The bottom-view Fig1 is mirrored.
    fp = s.parse('(footprint "MP34DT06J_ST_Fig12" (version 20241229) (generator "chirparray") (layer "F.Cu") (attr smd))')
    for layer, x, y in [('F.Fab',1.5,2),('F.CrtYd',1.85,2.35)]:
        fp.append(s.parse(f'(fp_rect (start {-x} {-y}) (end {x} {y}) (stroke (width .05) (type default)) (fill none) (layer "{layer}"))'))
    # Sound port in Fig11 is 0.78 mm toward CLK/LR end in this orientation.
    fp.append(s.parse('(fp_circle (center 0 -.78) (end .125 -.78) (stroke (width .05) (type default)) (fill none) (layer "F.Fab"))'))
    fp.append(s.parse('(fp_circle (center 1.7 2.15) (end 1.8 2.15) (stroke (width .1) (type default)) (fill none) (layer "F.SilkS"))'))
    pads = [(1,.45,.675,.4,.95),(2,.45,-.675,.4,.95),
            (3,-.45,-.675,.4,.95),(4,-.45,.675,.4,.95),
            (5,-1.225,0,.35,2.3),(5,1.225,0,.35,2.3),
            (5,0,-1.725,1.3,.35),(5,0,1.725,1.3,.35)]
    for n,x,y,w,h in pads:
        fp.append(s.parse(f'(pad "{n}" smd rect (at {x} {y}) (size {w} {h}) (layers "F.Cu" "F.Paste" "F.Mask"))'))
    save(OUT/'ChirpArray.pretty/MP34DT06J_ST_Fig12.kicad_mod', fp)
    bom = [{k:d[k] for k in ['board','reference','value','mpn','footprint','source','sheet']}
           for d in s.PARTS.values() if not d['reference'].startswith('#')]
    nets = [dict(board=NAME, reference=ref, pin=pin, net=net, virtual=False)
            for (_,ref), mapping in s.NETS.items() for pin,net in mapping.items() if not ref.startswith('#')]
    csvfile(OUT/'recording-bom.csv', bom); csvfile(OUT/'recording-nets.csv', nets)
    subprocess.run([CLI,'sch','export','netlist','--format','kicadxml','-o',str(OUT/'reports'/f'{NAME}.xml'),str(OUT/(NAME+'.kicad_sch'))],check=True)
    doc = ET.parse(OUT/'reports'/f'{NAME}.xml')
    mapping = {(p.attrib['ref'],p.attrib['pin']):(net.attrib['name'],p.attrib)
               for net in doc.findall('./nets/net') for p in net.findall('node')}
    board = s.parse((SRC/'PDM-mic.kicad_pcb').read_text())
    def ref(f): return next(x[2] for x in s.children(f,'property') if x[1]=='Reference')
    board[:] = [x for x in board if not (isinstance(x,list) and (x[0] in ['segment','via','zone'] or (x[0]=='footprint' and not ref(x).startswith('H'))))]
    for comp in doc.findall('./components/comp'):
        refnum=comp.attrib['ref']; lib,name=comp.findtext('footprint').split(':')
        base=OUT/'ChirpArray.pretty' if lib=='ChirpArray' else s.KICAD/'footprints'/(lib+'.pretty')
        f=s.parse((base/(name+'.kicad_mod')).read_text()); f[1]=comp.findtext('footprint')
        f[:]=[x for x in f if not (isinstance(x,list) and x[0] in ['version','generator','generator_version','property'])]
        x,y,a=POS[refnum]
        f.extend([s.parse(f'(at {x} {y} {a})'), s.parse(f'(uuid "{s.uid(NAME+"/pcb/"+refnum)}")'),
                  s.parse(f'(path "/{root}/{s.uid(NAME+"/"+refnum)}")')])
        for key,value in [('Reference',refnum),('Value',comp.findtext('value')),('MPN',comp.findtext('fields/field[@name="MPN"]')),('Datasheet',comp.findtext('datasheet') or '')]:
            f.append(s.parse(f'(property {s.q(key)} {s.q(value)} (at 0 0) (layer "F.Fab") (hide yes) (effects (font (size .65 .65) (thickness .1))))'))
        for pad in s.children(f,'pad'):
            if not pad[1]: continue
            net,attrs=mapping[refnum,pad[1]]
            pad.append(s.parse('(net '+s.q(net)+')'))
            for key in ['pinfunction','pintype']:
                if key in attrs: pad.append(s.parse('('+key+' '+s.q(attrs[key])+')'))
        board.append(f)
    for t in s.children(board,'gr_text'):
        if 'PDM-mic' in t[1]: t[1]='MP34 / A17'
    save(OUT/(NAME+'.kicad_pcb'),board)
    print(OUT)


if __name__ == '__main__': main()
