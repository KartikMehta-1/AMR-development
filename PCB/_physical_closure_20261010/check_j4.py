"""Read-only canonical J4 audit; generated report only in this work packet."""
from pathlib import Path
import json
import pcbnew

out = Path(__file__).resolve().parent
stock = pcbnew.FootprintLoad('C:/Program Files/KiCad/9.0/share/kicad/footprints/Connector_AMASS.pretty', 'AMASS_XT30PW-M_1x02_P2.50mm_Horizontal')
candidate = pcbnew.FootprintLoad(str(out / 'J4_Candidates.pretty'), 'AMASS_XT30PW-M_J4_Pos1_Neg2_MAP_HOLD')
def pads(fp):
    return sorted((p.GetNumber(), round(pcbnew.ToMM(p.GetPosition().x), 3), round(pcbnew.ToMM(p.GetPosition().y), 3), round(pcbnew.ToMM(p.GetDrillSize().x), 3)) for p in fp.Pads())
assert pads(stock) == [('', -8.0, -10.0, 1.0), ('', 3.0, -10.0, 1.0), ('1', 0.0, 0.0, 1.9), ('2', -5.0, 0.0, 1.9)]
assert pads(candidate) == [('', -8.0, -10.0, 1.0), ('', 3.0, -10.0, 1.0), ('1', -5.0, 0.0, 1.9), ('2', 0.0, 0.0, 1.9)]
result = {'parser': 'PASS KiCad 9.0.6', 'coordinate_drill_counts': 'PASS', 'stock_pads': pads(stock), 'project_candidate_pads': pads(candidate), 'manufacturer_polarity': 'HOLD: maker drawing does not label plus/minus or pin numbers', 'exact_variant': 'legacy XT30PW-M V1.2; NOT current XT30PW-M30'}
(out / 'j4-check.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(result, indent=2))
