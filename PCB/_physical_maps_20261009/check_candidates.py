"""Use KiCad's own parser to check candidates and export isolated preview board."""
from pathlib import Path
import json
import pcbnew

OUT = Path(__file__).resolve().parent
LIB = OUT / 'Candidates_REVIEW_ONLY.pretty'
records = json.loads((OUT / 'candidate-map.json').read_text())
board = pcbnew.BOARD()
reports = {}
for i, (name, record) in enumerate(records.items()):
    fp = pcbnew.FootprintLoad(str(LIB), name)
    assert fp, name
    actual = []
    for p in fp.Pads():
        xy = [round(pcbnew.ToMM(p.GetPosition().x), 4),round(pcbnew.ToMM(p.GetPosition().y), 4)]
        drill = [round(pcbnew.ToMM(p.GetDrillSize().x),4),round(pcbnew.ToMM(p.GetDrillSize().y),4)]
        actual.append((p.GetNumber(), xy, drill))
    expected = [(p['pad'],p['top_kicad'],p['drill']) for p in record['pads']]
    assert sorted(actual) == sorted(expected), (actual,expected)
    fp.SetReference('K3' if i == 0 else 'K5')
    fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(40+i*35),pcbnew.FromMM(40)))
    board.Add(fp)
    reports[name] = dict(parser='PASS', coordinate_and_drill_match='PASS',
                         physical_pad_count=len(actual), electrical_pad_ids=sorted(set(p[0] for p in actual)),
                         fabrication='HOLD', live_assignment='NOT DONE')
pcbnew.SaveBoard(str(OUT / 'relay-candidates-UNCONNECTED.kicad_pcb'), board)
(OUT / 'candidate-check.json').write_text(json.dumps(reports,indent=2)+'\n',encoding='utf-8')
print(json.dumps(reports,indent=2))
