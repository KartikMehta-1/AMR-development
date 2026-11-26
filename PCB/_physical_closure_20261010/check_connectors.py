"""Source-only candidate parser/geometry audit; never edits canonical native files."""
from pathlib import Path
import json
import pcbnew

out = Path(__file__).resolve().parent
lib = out / 'Candidates.pretty'
board = pcbnew.BOARD()
report = {}
for i, path in enumerate(sorted(lib.glob('*.kicad_mod'))):
    fp = pcbnew.FootprintLoad(str(lib), path.stem)
    assert fp, path
    actual = []
    for pad in fp.Pads():
        actual.append((pad.GetNumber(), round(pcbnew.ToMM(pad.GetPosition().x), 3),
                       round(pcbnew.ToMM(pad.GetPosition().y), 3),
                       round(pcbnew.ToMM(pad.GetDrillSize().x), 3)))
    if 'Molex' in path.stem:
        n = 20 if '1120' in path.stem else 40
        expected = [(str(2*k+1),round(2.54*k,3),0.0,1.0) for k in range(n//2)]
        expected += [(str(2*k+2),round(2.54*k,3),2.54,1.0) for k in range(n//2)]
    else:
        expected = [(str(k+1),round(7.62*k,3),y,1.3) for k in range(2) for y in (0.0,5.08,7.62)]
        expected += [('',x,10.42,3.2) for x in (-8.06,15.68)]
    assert sorted(actual) == sorted(expected), (actual,expected)
    report[path.stem] = {'kicad_parser':'PASS','coordinates_drills_pad_counts':'PASS',
                         'pads':actual,'canonical_assignment':'NOT DONE',
                         'manufacturing':'HOLD revision/sample-fit/harness qualification'}
    fp.SetReference(('J8','J10','J2')[i])
    fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(40),pcbnew.FromMM(40+i*40)))
    board.Add(fp)
pcbnew.SaveBoard(str(out/'connectors-UNCONNECTED.kicad_pcb'),board)
(out/'candidate-check.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
