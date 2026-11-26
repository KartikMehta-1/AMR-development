"""Read-only exact .pro/.prl metadata comparison authorized for viewer close audit.

No circuit or geometry source is parsed. This records configuration differences;
it does not qualify new settings or exempt the strict byte-preservation checks.
"""
import json
from pathlib import Path
import verify_integration as v

BACKUP = v.BASE / 'backup-before-label-repair-20261014'

def differences(old, new, path=''):
    if type(old) is not type(new):
        return [{'path': path, 'old': old, 'new': new}]
    if isinstance(old, dict):
        result = []
        for key in sorted(set(old) | set(new)):
            next_path = f'{path}/{key}'
            if key not in old or key not in new:
                result.append({'path': next_path, 'old_present': key in old,
                               'new_present': key in new,
                               'old': old.get(key), 'new': new.get(key)})
            else:
                result.extend(differences(old[key], new[key], next_path))
        return result
    return [] if old == new else [{'path': path, 'old': old, 'new': new}]

result = {'status': 'RECORDED_CONFIG_DIFF_NOT_SEMANTIC_EQUALITY', 'files': {}}
for suffix in ['kicad_pro', 'kicad_prl']:
    filename = f'AMR_Power_Safety_A.{suffix}'
    old_path, new_path = BACKUP / filename, v.CANONICAL / filename
    old = json.loads(old_path.read_text(encoding='utf-8'))
    new = json.loads(new_path.read_text(encoding='utf-8'))
    delta = differences(old, new)
    result['files'][filename] = {'old_sha256': v.digest(old_path),
                                'new_sha256': v.digest(new_path),
                                'semantic_equal': old == new, 'differences': delta}
    if suffix == 'kicad_prl':
        assert delta == [{'path': '/net_inspector_panel/col_widths',
                          'old': [66,61,41,27,41,41,41,29,41,41,41,41],
                          'new': [77,80,113,92,98,115,100,98,49,50,65,65]}]
        result['personal_view_state'] = 'EXACT_COLUMN_WIDTH_ONLY_DELTA'
    else:
        assert v.digest(new_path) == 'c738c9bc640cc6d85e2e9aa3fc19824d9cd155d71422a6e45927867e8c6b7642'
        assert old['board']['design_settings']['rules'] == new['board']['design_settings']['rules']
        old_severities = old['board']['design_settings']['rule_severities']
        new_severities = new['board']['design_settings']['rule_severities']
        assert all(new_severities[k] == value for k, value in old_severities.items())
        result['existing_global_constraints_and_severities_unchanged'] = True
        result['added_drc_severities'] = {k: value for k, value in new_severities.items()
                                         if k not in old_severities}
        result['configuration_review'] = 'COMPATIBILITY_HOLD: added schema/defaults/severities not a format-only diff'
result['board_sha256'] = v.digest(v.CANONICAL / 'AMR_Power_Safety_A.kicad_pcb')
print(json.dumps(result, indent=2))
