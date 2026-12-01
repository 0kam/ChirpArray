"""Import a local router session with native KiCad, preserving placement.

Freerouting 2.4.1 omits the quoted empty image identifier of mounting holes.
Restore that token and remove router-only parser metadata before import.
"""
import sys
from pathlib import Path

import pcbnew as p
import wx
from build_ldo_enable_candidate import OUT, s


def main():
    name, filename = sys.argv[1:]
    assert name in ('carrier', 'A-PUI', 'A-CMC', 'A-EM272')
    root = s.parse(Path(filename).read_text())
    routes = s.child(root, 'routes')
    assert s.child(routes, 'resolution')[1:] == ['um', '10']
    for node in s.children(routes, 'parser'): routes.remove(node)
    for component in s.children(s.child(root, 'placement'), 'component'):
        if isinstance(component[1], list): component.insert(1, '')
    target = OUT/'reports'/(name+'-import.ses')
    target.write_text(s.dump(root)+'\n')
    app = wx.App(False)
    board = p.LoadBoard(str(OUT/(name+'.kicad_pcb')))
    placements = {f.GetReference():(tuple(f.GetPosition()), f.GetOrientationDegrees(), f.GetLayer())
                  for f in board.GetFootprints()}
    locked = {t.m_Uuid.AsString() for t in board.GetTracks() if t.IsLocked()}
    assert p.ImportSpecctraSES(board, str(target))
    assert locked <= {t.m_Uuid.AsString() for t in board.GetTracks()}
    if name=='carrier':
        assert not any(t.GetLayer()==p.In1_Cu for t in board.GetTracks() if not isinstance(t,p.PCB_VIA)), 'In1 is the dedicated GND reference plane'
    assert placements == {f.GetReference():(tuple(f.GetPosition()), f.GetOrientationDegrees(), f.GetLayer())
                           for f in board.GetFootprints()}
    p.ZONE_FILLER(board).Fill(board.Zones())
    assert p.SaveBoard(str(OUT/(name+'.kicad_pcb')), board)
    print(name, 'imported; native DRC is still required')


if __name__ == '__main__': main()
