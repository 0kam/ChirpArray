"""Add R25 to the U9 discharge branch, preserving the recording signal path.

One-time A18 migration. The routed board remains authoritative afterwards.
"""
import uuid
import build_low_loss_candidate as b


def main():
    s=b.s;r=b.r
    rows=b.read(b.OUT/'recording-bom.csv');nets=b.read(b.OUT/'recording-nets.csv')
    assert not any(x['board']=='carrier' and x['reference']=='R25' for x in rows)
    s.init_symbols();r.symbols();r.BOARD='carrier';r.PAGE='carrier_mic_mode';r.mic_mode()
    previous={x['reference']:x for x in rows if x['board']=='carrier'}
    for (board,ref),d in s.PARTS.items():
        d.update({key:previous[ref][key] for key in ('value','mpn','footprint','source')})
    for pin,net in list(s.NETS['carrier','U11'].items()):
        s.NETS['carrier','U11'][pin]=net.replace('PDM_DATA_','PDM_RX_')
    old={(x['reference'],str(x['pin'])):x['net'] for x in nets if x['board']=='carrier'}
    assert all(old[ref,str(pin)]==net for (board,ref),pins in s.NETS.items() for pin,net in pins.items())
    s.NETS['carrier','U9']['5']='QOD_AN'
    r.p('R25','1k','QOD_AN','5V_AN',250,65,mpn='0603WAF1001T5E',source='https://jlcpcb.com/partdetail/C21190')
    b.sheet('carrier_mic_mode','Microphone power and selection',[
        (15,'A18: R25 limits U9 QOD current; it is not in the microphone signal path.'),
        (28,'Default AN_PWR=0, PDM_PWR=0, MIC_PATH_EN_N=1. Enable only the selected microphone rail.'),
        (275,'Keep 5V_SYS alive during ordinary shutdown; discharge timing requires source and bias analysis.')])
    rows=[x for x in rows if not(x['board']=='carrier' and x['sheet']=='carrier_mic_mode')]
    refs={ref for board,ref in s.PARTS}
    nets=[x for x in nets if not(x['board']=='carrier' and x['reference'] in refs)]
    for (board,ref),d in s.PARTS.items():
        row={k:d[k] for k in ('board','reference','value','mpn','footprint','source','sheet')}
        row.update(dnp=d.get('dnp',False),pcb_feature=d.get('pcb_feature',False));rows.append(row)
        nets.extend(dict(board=board,reference=ref,pin=pin,net=net,virtual=False) for pin,net in s.NETS[board,ref].items())
    b.write(b.OUT/'recording-bom.csv',rows);b.write(b.OUT/'recording-nets.csv',nets)
    path=b.OUT/'carrier.kicad_pcb';tree=s.parse(path.read_text())
    u9=next(fp for fp in s.children(tree,'footprint') if any(p[1:3]==['Reference','U9'] for p in s.children(fp,'property')))
    pad=next(p for p in s.children(u9,'pad') if p[1]=='5');s.child(pad,'net')[1]='QOD_AN'
    remove={'0f9dc215-fba9-4c71-85ee-1cc338ee5665','497489f3-f014-4ff9-95f1-30554e946b2e'}
    found=[x for x in s.children(tree,'segment') if s.child(x,'uuid')[1] in remove]
    assert len(found)==2
    for x in found:tree.remove(x)
    d=s.PARTS['carrier','R25'];lib,item=d['footprint'].split(':')
    fp=s.parse((s.KICAD/'footprints'/(lib+'.pretty')/(item+'.kicad_mod')).read_text())
    fp[1]=d['footprint']
    fp[:]=[x for x in fp if not(isinstance(x,list) and x[0] in ('version','generator','generator_version','property'))]
    root=s.uid('carrier/root');page=s.uid('carrier_mic_mode/sheet')
    st=s.parse((b.OUT/'carrier_mic_mode.kicad_sch').read_text())
    sym=next(x for x in s.children(st,'symbol') if any(p[1:3]==['Reference','R25'] for p in s.children(x,'property')))
    fp.extend([s.parse('(at 65 36 0)'),s.parse(f'(uuid "{uuid.uuid4()}")'),
               s.parse(f'(path "/{root}/{page}/{s.child(sym,"uuid")[1]}")')])
    for key,value in [('Reference','R25'),('Value','1k'),('MPN',d['mpn']),('Datasheet',d['source'])]:
        fp.append(s.parse(f'(property {s.q(key)} {s.q(value)} (at 0 0) (layer "F.Fab") (hide yes) (effects (font (size .65 .65) (thickness .1))))'))
    for pad in s.children(fp,'pad'):
        net='QOD_AN' if pad[1]=='1' else '5V_AN'
        pad.append(s.parse('(net '+s.q(net)+')'))
        pad.append(s.parse('(pintype "passive")'))
    tree.append(fp)
    for net,points in [('QOD_AN',[(62.1375,36),(64.175,36)]),
                       ('5V_AN',[(65.825,36),(67,36),(67,33.8)])]:
        for a,z in zip(points,points[1:]):
            tree.append(s.parse(f'(segment (start {a[0]} {a[1]}) (end {z[0]} {z[1]}) (width .3) (layer "F.Cu") (net "{net}") (uuid "{uuid.uuid4()}"))'))
    b.save(path,tree)
    print('Added R25=1k to U9 QOD; run native checks and refill zones.')


if __name__=='__main__':main()
