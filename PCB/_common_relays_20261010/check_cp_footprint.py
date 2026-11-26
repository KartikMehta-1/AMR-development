"""Read-only KiCad parser check of the CP candidate shared by K3/K5."""
from pathlib import Path
import json
import pcbnew

OUT = Path(__file__).resolve().parent
OLD = OUT.parent / '_physical_maps_20261009'
NAME = 'Panasonic_CP1a_ACP331_REVIEW_ONLY'
record = json.loads((OLD / 'candidate-map.json').read_text())[NAME]
fp = pcbnew.FootprintLoad(str(OLD / 'Candidates_REVIEW_ONLY.pretty'), NAME)
assert fp
actual = [(p.GetNumber(), [round(pcbnew.ToMM(p.GetPosition().x),4),
                         round(pcbnew.ToMM(p.GetPosition().y),4)],
           [round(pcbnew.ToMM(p.GetDrillSize().x),4),
            round(pcbnew.ToMM(p.GetDrillSize().y),4)]) for p in fp.Pads()]
expected = [(p['pad'], p['top_kicad'], p['drill']) for p in record['pads']]
assert len(actual) == 4 and sorted(actual) == sorted(expected)
report = dict(parser='PASS', version=pcbnew.Version(), physical_legs=4,
              pad_position_and_drill_match='PASS', selection='same candidate for K3 and K5',
              live_assignment='NOT DONE', fabrication='HOLD')
(OUT / 'footprint-check.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
print(json.dumps(report, indent=2))
