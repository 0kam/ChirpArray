"""Create the isolated A15 cost/DFM review candidate; never edit A13 or order."""
import csv
import hashlib
import json
import shutil
from pathlib import Path
import pcbnew as p
from build_control_schematics import parse, dump, children

HERE = Path(__file__).resolve().parent
SRC = HERE / 'public-order-candidate'
GAIN = HERE / 'analog-unity-candidate'
OUT = HERE / 'cost-dfm-candidate'
MFG = HERE.parent / 'manufacturing/public-order-candidate'
NAMES = ['carrier', 'PWR12', 'PDM-mic', 'A-PUI', 'A-CMC', 'A-EM272']
# Same resistance, 1%, thick film, >= original power/voltage ratings.
# Precision RT-series feedback/supervisor resistors and capacitors are retained.
BASIC = {
 'RC0603FR-07100KL': ('0603WAF1003T5E', 'C25803'),
 'RC0603FR-071ML': ('0603WAF1004T5E', 'C22935'),
 'RC0603FR-0733RL': ('0603WAF330JT5E', 'C23140'),
 'RC0603FR-0710KL': ('0603WAF1002T5E', 'C25804'),
 'RC0603FR-07100RL': ('0603WAF1000T5E', 'C22775'),
 'RC0603FR-074K7L': ('0603WAF4701T5E', 'C23162'),
 'RC0603FR-072K2L': ('0603WAF2201T5E', 'C4190'),
 'RC0603FR-07330KL': ('0603WAF3303T5E', 'C23137'),
 'RC0603FR-073K9L': ('0603WAF3901T5E', 'C23018'),
 'RC0805FR-071KL': ('0805W8F1001T5E', 'C17513'),
 'RC0805FR-07470RL': ('0805W8F4700T5E', 'C17710'),
}
PCBA_CONNECTORS = {'carrier': {'J2','J4'}, 'PWR12': {'J101','J102','J103'}}

def read(path):
 with path.open(encoding='utf-8-sig', newline='') as f: return list(csv.DictReader(f))

def write(path, rows):
 with path.open('w', encoding='utf-8-sig', newline='') as f:
  w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)

def update_metadata(file):
 text=file.read_text()
 for old,(new,_) in BASIC.items():text=text.replace('"'+old+'"','"'+new+'"')
 text=text.replace('A14-GAIN','A15-COST').replace('A-placement-1','A15-COST').replace('UNROUTED - NOT FOR FABRICATION','PROTOTYPE - NOT RELEASED')
 tree=parse(text);links={mpn:'https://jlcpcb.com/partdetail/'+part for mpn,part in BASIC.values()}
 for item in children(tree,'symbol')+children(tree,'footprint'):
  props={node[1]:node for node in children(item,'property')}
  mpn=props.get('MPN',[None,None,''])[2]
  if mpn in links and 'Datasheet' in props:props['Datasheet'][2]=links[mpn]
 file.write_text(dump(tree)+'\n')

def main():
 assert not OUT.exists(), 'Refuse to overwrite an existing review candidate'
 OUT.mkdir(); (OUT/'reports').mkdir(); (OUT/'BOM-candidate').mkdir()
 hashes={}
 for src in SRC.iterdir():
  if src.suffix in ('.kicad_pcb','.kicad_sch','.kicad_pro','.kicad_sym') or src.name in ('fp-lib-table','sym-lib-table','LICENSE-KICAD-LIBRARY.txt','recording-bom.csv','recording-nets.csv','placement.csv'):
   source=GAIN/src.name if src.name.startswith('A-') and (GAIN/src.name).exists() else src
   shutil.copy2(source,OUT/src.name);hashes[str(source.relative_to(HERE))]=hashlib.sha256(source.read_bytes()).hexdigest()
 shutil.copytree(SRC/'ChirpArray.pretty',OUT/'ChirpArray.pretty')
 for file in OUT.iterdir():
  if file.suffix in ('.kicad_sch','.kicad_pcb'):
   update_metadata(file)
 rows=read(SRC/'recording-bom.csv')
 gainrows={(r['board'],r['reference']):r for r in read(GAIN/'recording-bom.csv')}
 for i,r in enumerate(rows):
  if r['board'].startswith('A-'):r=rows[i]=gainrows[(r['board'],r['reference'])].copy()
  if r['mpn'] in BASIC:
   r['mpn'],lcsc=BASIC[r['mpn']];r['source']='https://jlcpcb.com/partdetail/'+lcsc
 write(OUT/'recording-bom.csv',rows)
 # These two ground vias touch the capacitor copper-pad bounding boxes.
 # They attach through zones, not track endpoints. Move outward by 0.20 mm.
 b=p.LoadBoard(str(OUT/'PWR12.kicad_pcb'));moved=[]
 for v in b.GetTracks():
  if isinstance(v,p.PCB_VIA) and tuple(p.ToMM(v.GetPosition())) in [(10.,20.),(20.,20.)]:
   assert v.GetNetname().lstrip('/')=='GND'
   assert not any(not isinstance(t,p.PCB_VIA) and (t.GetStart()==v.GetPosition() or t.GetEnd()==v.GetPosition()) for t in b.GetTracks())
   before=list(p.ToMM(v.GetPosition()));v.SetPosition(p.VECTOR2I(v.GetPosition().x,p.FromMM(20.2)))
   moved.append({'uuid':v.m_Uuid.AsString(),'from_mm':before,'to_mm':list(p.ToMM(v.GetPosition()))})
 assert len(moved)==2
 p.ZONE_FILLER(b).Fill(b.Zones());p.SaveBoard(str(OUT/'PWR12.kicad_pcb'),b)
 child_moves=json.loads((HERE/'cost-dfm-via-moves.json').read_text())
 for name,adjustments in child_moves.items():
  b=p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
  vias={v.m_Uuid.AsString():v for v in b.GetTracks() if isinstance(v,p.PCB_VIA)}
  for v in vias.values():
   v.SetDrill(p.FromMM(.3));v.SetWidth(p.FromMM(.6))
  for item in adjustments:
   v=vias[item['uuid']];old=v.GetPosition()
   assert all(abs(a-z)<1e-6 for a,z in zip(p.ToMM(old),item['from_mm']))
   new=p.VECTOR2I(*[p.FromMM(a) for a in item['to_mm']])
   for track in b.GetTracks():
    if isinstance(track,p.PCB_VIA):continue
    if track.GetStart()==old:track.SetStart(new)
    if track.GetEnd()==old:track.SetEnd(new)
   v.SetPosition(new)
  p.ZONE_FILLER(b).Fill(b.Zones());p.SaveBoard(str(OUT/(name+'.kicad_pcb')),b)
 changes=[]
 for name in NAMES:
  bom=read((GAIN/'BOM-candidate'/(name+'-BOM.csv')) if name.startswith('A-') else MFG/name/'BOM.csv')
  keep=[]
  for row in bom:
   old=row['Manufacturer Part Number']
   if old in BASIC:
    new,part=BASIC[old];changes.append({'board':name,'references':row['Designator'],'old_mpn':old,'new_mpn':new,'jlc_id':part,'library_class_checked':'Basic','source':'https://jlcpcb.com/partdetail/'+part})
    row['Comment']=new;row['Manufacturer Part Number']=new;row['LCSC Part #']=part
   keep.append(row)
  write(OUT/'BOM-candidate'/(name+'-BOM.csv'),keep)
  cpl=read(MFG/name/'CPL.csv')
  assert {r['Designator'] for r in cpl}=={ref for r in keep for ref in r['Designator'].split(',')}
  write(OUT/'BOM-candidate'/(name+'-CPL.csv'),cpl)
 (OUT/'reports/change-record.json').write_text(json.dumps({'revision':'A15-COST-DFM','baseline_sha256':hashes,'basic_substitutions':changes,'via_moves':moved,'analog_via_changes':child_moves,'analog_vias_diameter_drill_mm':[.6,.3],'manual_connectors_total':0,'manufacturing_ready':False,'uploaded':False,'order_placed':False},indent=2)+'\n')
 print('Created',OUT,'Basic MPN/board substitutions:',len(changes))

if __name__=='__main__':main()
