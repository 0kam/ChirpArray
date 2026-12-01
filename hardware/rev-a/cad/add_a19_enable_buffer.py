"""Replace A19's direct GPIO drive with the existing AUP126 part.

CXD5602's specified VOL=0.4V does not meet LDO EN LOW<=0.3V. The
buffer restores the LOW level; R27 now biases its local input, not its output.
"""
import copy
import json

import build_ldo_enable_candidate as b


def main():
    s = b.s; out = b.OUT; page = 'carrier_mic_mode'
    bom = b.read(out/'recording-bom.csv'); nets = b.read(out/'recording-nets.csv')
    assert not any(r['board']=='carrier' and r['reference']=='U25' for r in bom)
    s.init_symbols()
    source = s.parse((out/'carrier_sd_power.kicad_sch').read_text())
    symbol = copy.deepcopy(next(n for n in s.children(s.child(source,'lib_symbols'),'symbol')
                                if n[1]=='ChirpArray:AUP126'))
    s.SYMS['AUP126'] = symbol
    previous = next(r for r in bom if r['board']=='carrier' and r['reference']=='U8')
    s.add_part('carrier','U25','AUP126',previous['value'],previous['mpn'],previous['footprint'],310,250,
               source=previous['source'])
    s.PARTS['carrier','U25'].update(sheet=page,dnp=False,pcb_feature=False)
    # DBV: 1 OE, 2 A, 3 GND, 4 Y, 5 VCC. OE is permanently enabled.
    s.connect('carrier','U25',{1:'1V8_IO',2:'AN_LDO_EN_REQ',3:'GND',4:'AN_LDO_EN_DRV',5:'1V8_IO'})
    s.passive('carrier','C32','100nF','1V8_IO','GND',380,250)
    s.PARTS['carrier','C32'].update(sheet=page,dnp=False,pcb_feature=False)
    tree = s.parse((out/(page+'.kicad_sch')).read_text())
    b.change_label(tree,'carrier','R26','1','AN_LDO_EN_REQ','AN_LDO_EN_DRV')
    b.change_label(tree,'carrier','R27','1','AN_LDO_EN','AN_LDO_EN_REQ')
    lib = s.child(tree,'lib_symbols')
    if not any(n[1]=='ChirpArray:AUP126' for n in s.children(lib,'symbol')): lib.append(symbol)
    for ref in ('U25','C32'):
        tree.append(s.parse(s.symbol_instance('carrier',ref,s.uid('carrier/root')+'/'+s.uid(page+'/sheet'))))
    tree.extend(s.parse('(root '+s.label_wires('carrier',page,True)+')')[1:])
    b.save(out/(page+'.kicad_sch'),tree)
    for r in nets:
        if (r['board'],r['reference'],r['pin'])==('carrier','R26','1'):
            assert r['net']=='AN_LDO_EN_REQ';r['net']='AN_LDO_EN_DRV'
        if (r['board'],r['reference'],r['pin'])==('carrier','R27','1'):
            assert r['net']=='AN_LDO_EN';r['net']='AN_LDO_EN_REQ'
    for (board,ref),d in s.PARTS.items():
        bom.append({key:d[key] for key in bom[0]})
        nets.extend(dict(board=board,reference=ref,pin=pin,net=net,virtual=False)
                    for pin,net in s.NETS[board,ref].items())
    b.write(out/'recording-bom.csv',bom);b.write(out/'recording-nets.csv',nets)
    tree = s.parse((out/'carrier.kicad_pcb').read_text())
    for ref,net in [('R26','AN_LDO_EN_DRV'),('R27','AN_LDO_EN_REQ')]:
        fp=b.instance(tree,'footprint',ref)
        s.child(next(p for p in s.children(fp,'pad') if p[1]=='1'),'net')[1]=net
    removed=[]
    for item in list(s.children(tree,'segment')+s.children(tree,'via')):
        if s.child(item,'net')[1] in ('AN_LDO_EN_REQ','AN_LDO_EN'):
            removed.append(s.child(item,'uuid')[1]);tree.remove(item)
    b.POSITIONS.update({('carrier','U25'):(88,31),('carrier','C32'):(88,27)})
    for ref in ('U25','C32'): b.append_footprint(tree,'carrier',ref)
    b.save(out/'carrier.kicad_pcb',tree)
    path=out/'reports/change-record.json';record=json.loads(path.read_text())
    record.update(routed=False,manufacturing_ready=False,adoption=False,
                  buffer_revision='A19 uses U25=AUP126; R27 moved to GPIO input',
                  buffered_control_removed_tracks=removed,
                  added_parts_relative_A18={'carrier':['R26','R27','U25','C32'],
                                            **{name:['R8'] for name in b.DAUGHTERS}})
    path.write_text(json.dumps(record,indent=2)+'\n')
    check=out/'reports/candidate-checks.json'
    if check.exists():check.rename(out/'reports/pre-buffer-native-checks.json')
    print('Added U25/C32; native checks and control routing must be repeated.')


if __name__=='__main__':main()
