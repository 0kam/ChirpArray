"""Audit A15 geometry and procurement consistency. Run with KiCad Python.

Optional --native repeats the existing full ERC/DRC/copper suite.
A bounding-box clearance is conservative for round/chamfered pads.
No fabrication tolerance, paste process, or hardware qualification is implied.
"""
import csv
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path
import pcbnew as p
from build_cost_dfm_candidate import HERE, OUT, SRC, NAMES, BASIC, PCBA_CONNECTORS, read

def gap(x,y,r,box,expansion=0):
 x0,y0,w,h=box
 return math.hypot(max(x0-expansion-x,0,x-x0-w-expansion),max(y0-expansion-y,0,y-y0-h-expansion))-r

def audit(folder,name):
 b=p.LoadBoard(str(folder/(name+'.kicad_pcb')))
 vias=[v for v in b.GetTracks() if isinstance(v,p.PCB_VIA)]
 pads=[a for f in b.GetFootprints() for a in f.Pads() if a.GetAttribute()==p.PAD_ATTRIB_SMD and a.IsOnLayer(p.F_Mask)]
 near=[];minimum=float('inf')
 for v in vias:
  x,y=p.ToMM(v.GetPosition());radius=p.ToMM(v.GetDrill())/2
  for a in pads:
   box=a.GetBoundingBox();xy=p.ToMM(box.GetOrigin());wh=p.ToMM(box.GetSize())
   d=gap(x,y,radius,(*xy,*wh),p.ToMM(a.GetSolderMaskExpansion(p.F_Cu)))
   minimum=min(minimum,d)
   if d<.1-1e-6:near.append({'via_uuid':v.m_Uuid.AsString(),'via_mm':[x,y],'pad':a.GetParentFootprint().GetReference()+'.'+a.GetNumber(),'mask_bbox_to_hole_mm':round(d,6)})
 return {'via_count':len(vias),'via_sizes_diameter_drill_mm':dict(Counter(f'{p.ToMM(v.GetWidth(p.F_Cu)):.3f}/{p.ToMM(v.GetDrill()):.3f}' for v in vias)),
  'all_vias_tented_top_bottom':all(v.IsTented(p.F_Cu) and v.IsTented(p.B_Cu) for v in vias),
  'minimum_mask_bbox_to_via_hole_mm':round(minimum,6),'contact_or_overlap_count':sum(r['mask_bbox_to_hole_mm']<=0 for r in near),
  'less_than_0_10_mm':near,'footprints_back_side':sum(f.GetLayer()!=p.F_Cu for f in b.GetFootprints())}

def main():
 assert gap(.5,.5,.1,(0,0,1,1))<0
 assert abs(gap(1.1,.5,.1,(0,0,1,1)))<1e-9
 assert gap(1.3,.5,.1,(0,0,1,1))>.19
 if '--native' in sys.argv:
  import check_public_order as existing
  existing.HERE=OUT;existing.main(revision='A15-COST-DFM')
 changes=json.loads((OUT/'reports/change-record.json').read_text())
 for source,digest in changes['baseline_sha256'].items():assert hashlib.sha256((HERE/source).read_bytes()).hexdigest()==digest
 rows={(r['board'],r['reference']):r for r in read(OUT/'recording-bom.csv')}
 report={'revision':'A15-COST-DFM','manufacturing_ready':False,'method':'Conservative copper pad bbox expanded by configured mask expansion versus via drill circle. Excludes intentional component PTH/NPTH. Does not model factory mask expansion/registration. Tent flags are not a guarantee of finished mask integrity.','boards':{}}
 for name in NAMES:
  base=audit(SRC,name);new=audit(OUT,name)
  assert new['contact_or_overlap_count']==0,(name,new)
  assert new['all_vias_tented_top_bottom'] and new['footprints_back_side']==0
  d=json.loads((OUT/'reports'/(name+'-drc.json')).read_text())
  e=json.loads((OUT/'reports'/(name+'-erc.json')).read_text())
  assert not any(d[k] for k in ['violations','unconnected_items','schematic_parity'])
  assert not any(sheet['violations'] for sheet in e['sheets']) and not d['ignored_checks']
  bom=read(OUT/'BOM-candidate'/(name+'-BOM.csv'));cpl=read(OUT/'BOM-candidate'/(name+'-CPL.csv'))
  refs={ref for r in bom for ref in r['Designator'].split(',')}
  assert refs=={r['Designator'] for r in cpl}
  for r in bom:
   for ref in r['Designator'].split(','):assert rows[name,ref]['mpn']==r['Manufacturer Part Number']
  assert PCBA_CONNECTORS.get(name,set()) <= refs, (name, 'Missing PCBA connectors')
  new.update({'drc':0,'erc':0,'unconnected':0,'parity':0,'pcba_components':len(refs),'pcb_sha256':hashlib.sha256((OUT/(name+'.kicad_pcb')).read_bytes()).hexdigest()})
  report['boards'][name]={'before':base,'after':new}
 assert report['boards']['PWR12']['before']['contact_or_overlap_count']==2
 (OUT/'reports/cost-dfm-checks.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({name:{k:v for k,v in r['after'].items() if k not in ('less_than_0_10_mm','pcb_sha256')} for name,r in report['boards'].items()},indent=2))

if __name__=='__main__':main()
