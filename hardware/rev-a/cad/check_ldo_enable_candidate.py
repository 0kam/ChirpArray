"""Inspect A19 even while unrouted; never convert a partial check into PASS.

Run with KiCad Python. CLI --prepare refills zones and exports router input;
without it this checker does not change source CAD.
"""
import hashlib
import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor

import pcbnew as p
import wx
from build_input_review_candidate import CLI, read
from build_ldo_enable_candidate import OUT, SRC, REV, DAUGHTERS
from check_cost_dfm import audit

NAMES = ('carrier', 'PWR12', 'PDM-mic', *DAUGHTERS)


def cli(name):
    directory = OUT / 'reports'
    for args in [
        ['sch', 'erc', '--format', 'json', '--severity-all', '-o', directory / (name+'-erc.json'), OUT / (name+'.kicad_sch')],
        ['sch', 'export', 'netlist', '--format', 'kicadxml', '-o', directory / (name+'.xml'), OUT / (name+'.kicad_sch')],
        ['pcb', 'drc', '--schematic-parity', '--severity-all', '--format', 'json', '-o', directory / (name+'-drc.json'), OUT / (name+'.kicad_pcb')]]:
        subprocess.run([str(CLI), *map(str, args)], check=True, capture_output=True)


def main():
    app = wx.App(False)
    if '--prepare' in sys.argv:
        for name in ('carrier', *DAUGHTERS):
            path = OUT / (name+'.kicad_pcb'); board = p.LoadBoard(str(path))
            p.ZONE_FILLER(board).Fill(board.Zones())
            p.SaveBoard(str(path), board)
            assert p.ExportSpecctraDSN(board, str(OUT / (name+'.dsn')))
    with ThreadPoolExecutor(max_workers=3) as pool:
        list(pool.map(cli, NAMES))
    nets = read(OUT / 'recording-nets.csv')
    report = dict(revision=REV, manufacturing_ready=False, adoption=False, boards={})
    for name in NAMES:
        doc = ET.parse(OUT / 'reports' / (name+'.xml'))
        schematic = {(n.attrib['ref'], n.attrib['pin']): net.attrib['name']
                     for net in doc.findall('./nets/net') for n in net.findall('node')}
        logical = {(n['reference'], n['pin']): n['net'] for n in nets
                   if n['board'] == name and not n['reference'].startswith('#')}
        assert set(schematic) == set(logical), name
        for key, net in logical.items():
            assert schematic[key].lstrip('/') == net or (net.startswith('NC_') and schematic[key].startswith('unconnected-')), (name, key)
        board = p.LoadBoard(str(OUT / (name+'.kicad_pcb')))
        # Carrier coordinates run from y=-14 to 80 despite its 94mm height.
        # ERC/DRC alone did not reject an initially off-board placement.
        outline = board.GetBoardEdgesBoundingBox()
        added = ('R26','R27','U25','C32') if name=='carrier' else (
            ('R8','UA3','C3') if name=='A-EM272' else ('R8','R9')) if name in DAUGHTERS else ()
        for ref in added:
            footprint = board.FindFootprintByReference(ref)
            assert footprint, (name,ref)
            for pad in footprint.Pads():
                assert outline.Contains(pad.GetBoundingBox()), (name,ref,'Pad outside board outline')
        physical = {(f.GetReference(), pad.GetNumber()): pad.GetNetname().replace('{slash}', '/')
                    for f in board.GetFootprints() if not f.GetReference().startswith('H')
                    for pad in f.Pads() if pad.GetNumber()}
        assert physical == schematic, (name, 'Pad/netlist mismatch')
        erc = json.loads((OUT / 'reports' / (name+'-erc.json')).read_text())
        drc = json.loads((OUT / 'reports' / (name+'-drc.json')).read_text())
        baseline_erc = json.loads((SRC / 'reports' / (name+'-erc.json')).read_text())
        assert erc['ignored_checks'] == baseline_erc['ignored_checks'], (name, 'Changed ERC exclusions')
        assert not drc.get('ignored_checks'), name
        dfm = audit(OUT, name)
        row = dict(erc=sum(len(sheet['violations']) for sheet in erc['sheets']),
                   drc=len(drc['violations']), unconnected=len(drc['unconnected_items']),
                   parity=len(drc['schematic_parity']), ignored_erc_checks=erc['ignored_checks'],
                   signal_tracks_on_GND_plane=sum(t.GetLayer()==p.In1_Cu for t in board.GetTracks()
                       if not isinstance(t,p.PCB_VIA)) if name=='carrier' else 0,
                   added_component_pads_inside_outline=True,
                   exact_logical_schematic_pad_match=True, dfm=dfm,
                   pcb_sha256=hashlib.sha256((OUT / (name+'.kicad_pcb')).read_bytes()).hexdigest())
        report['boards'][name] = row
    report['native_all_clear'] = all(not any(r[k] for k in ('erc', 'drc', 'unconnected', 'parity', 'signal_tracks_on_GND_plane'))
                                     for r in report['boards'].values())
    report['dfm_all_clear'] = all(not r['dfm']['contact_or_overlap_count']
                                  and not r['dfm']['footprints_back_side']
                                  and r['dfm']['all_vias_tented_top_bottom']
                                  for r in report['boards'].values())
    change = json.loads((OUT / 'reports/change-record.json').read_text())
    report['A18_unchanged'] = all(hashlib.sha256((SRC/name).read_bytes()).hexdigest() == digest
                                for name, digest in change['baseline_sha256'].items())
    assert report['A18_unchanged']
    (OUT / 'reports/candidate-checks.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({name: {k:r[k] for k in ('erc', 'drc', 'unconnected', 'parity')}
                      for name, r in report['boards'].items()}, indent=2))


if __name__ == '__main__': main()
