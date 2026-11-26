"""Emit an apply_patch diff for pin-complete, footprint-unassigned relay symbols.

Preserve all existing pin endpoints, instance UUIDs, wires and hierarchy.
Only the primary agent applies the emitted patch after editor/backup checks.
"""
from pathlib import Path
import copy
import difflib
import importlib.util
import re

OUT = Path(__file__).resolve().parent
REPO = OUT.parent.parent
spec = importlib.util.spec_from_file_location('layout', REPO / 'PCB/_readability_cleanup_20261008/layout_tools.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
BACKUP = m.PROJECT.parent / 'backup-before-relay-symbols-20261010'
Q, child, children, prop, dump = m.Quoted, m.child, m.children, m.prop, m.dump

PARTS = {
    'K1': ('01_pack_entry.kicad_sch', 'L1', 'CB1a_T_P_12V_UNQUALIFIED', 'CB1a-T-P-12V',
           'ACB36101', {'1': '30', '2': '87'}, {'1': '86', '2': '85'},
           'https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf'),
    'K3': ('03_drive_safety.kicad_sch', 'L2', 'CP1a_12V_UNQUALIFIED', 'CP1a-12V',
           'ACP331', {'1': '3', '2': '4'}, {'1': '1', '2': '2'},
           'https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v'),
    'K5': ('04_arm_safety.kicad_sch', 'L3', 'CP1a_12V_UNQUALIFIED', 'CP1a-12V',
           'ACP331', {'1': '3', '2': '4'}, {'1': '1', '2': '2'},
           'https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v')}


def extra_property(template, name, value):
    p = copy.deepcopy(template)
    p[1:3] = [Q(name), Q(value)]
    return p


def relay_definition(name, value, mpn, contact_lib, coil_lib, contacts, coils, url):
    a = ['symbol', Q(name), ['pin_names', ['offset', '0'], ['hide', 'yes']],
         ['exclude_from_sim', 'no'], ['in_bom', 'yes'], ['on_board', 'yes']]
    for name_p, value_p in (('Reference', 'K'), ('Value', value), ('Footprint', ''),
                           ('Datasheet', url), ('Description', 'Two-unit SPST-NO relay; A contact, B coil; UNQUALIFIED; footprint HOLD')):
        p = copy.deepcopy(prop(contact_lib, name_p))
        p[2] = Q(value_p)
        a.append(p)
    hidden = prop(a, 'Description')
    a += [extra_property(hidden, 'Manufacturer', 'Panasonic'), extra_property(hidden, 'MPN', mpn),
          extra_property(hidden, 'Qualification', 'UNQUALIFIED: duty, suppression, thermal and footprint release HOLD')]
    for index, source, pin_map, names in (
            (1, contact_lib, contacts, {'1': 'COM', '2': 'NO'}),
            (2, coil_lib, coils, {'1': 'COIL_PLUS_CONVENTION', '2': 'COIL_LOW_CONVENTION'})):
        unit = ['symbol', Q(f'{name}_{index}_1')]
        for sub in children(source, 'symbol'):
            for original in sub[2:]:
                node = copy.deepcopy(original)
                if node[0] == 'pin':
                    old = str(child(node, 'number')[1])
                    child(node, 'number')[1] = Q(pin_map[old])
                    child(node, 'name')[1] = Q(names[old])
                    m.font(child(node, 'number'), .762)
                unit.append(node)
        a.append(unit)
    return a


def patch(path, before, after):
    if before == after:
        return ''
    lines = list(difflib.unified_diff(before.splitlines(), after.splitlines(), n=2, lineterm=''))[2:]
    return '*** Update File: '+path.as_posix()+'\n'+'\n'.join('@@' if l.startswith('@@') else l for l in lines)+'\n'


def main():
    patches = []
    definitions = {}
    for ref, (filename, coil_ref, name, value, mpn, contact_map, coil_map, url) in PARTS.items():
        path = m.PROJECT / filename
        raw = path.read_text(encoding='utf-8')
        assert path.read_bytes() == (BACKUP / filename).read_bytes(), 'Source changed since backup'
        entries = [(node, m.parse(node)) for node in m.nodes(raw)]
        libs = m.libraries(entries)
        definition = relay_definition(name, value, mpn, libs['Switch:SW_SPST'], libs['Device:L'], contact_map, coil_map, url)
        if name in definitions:
            assert definitions[name] == definition
        definitions[name] = copy.deepcopy(definition)
        updated = raw
        for original, node in entries:
            replacement = None
            if node[0] == 'lib_symbols':
                embedded = copy.deepcopy(definition)
                embedded[1] = Q('AMR_Power:'+name)
                # Insert only; leave existing cached symbols byte-for-byte unchanged.
                end = original.rfind(')')
                replacement = original[:end]+'\n\t\t'+dump(embedded)+'\n\t'+original[end:]
            elif node[0] == 'symbol' and str(prop(node, 'Reference')[2]) in (ref, coil_ref):
                is_coil = str(prop(node, 'Reference')[2]) == coil_ref
                unit = '2' if is_coil else '1'
                mapping = coil_map if is_coil else contact_map
                child(node, 'lib_id')[1] = Q('AMR_Power:'+name)
                child(node, 'unit')[1] = unit
                child(node, 'in_bom')[1] = 'yes'
                child(node, 'on_board')[1] = 'yes'
                prop(node, 'Reference')[2] = Q(ref)
                prop(node, 'Value')[2] = Q(value)
                prop(node, 'Datasheet')[2] = Q(url)
                prop(node, 'Description')[2] = Q('Two-unit relay: A contact, B coil; UNQUALIFIED; footprint HOLD')
                for p in children(node, 'pin'):
                    p[1] = Q(mapping[str(p[1])])
                for project in children(child(node, 'instances'), 'project'):
                    for instance in children(project, 'path'):
                        child(instance, 'reference')[1] = Q(ref)
                        child(instance, 'unit')[1] = unit
                for key, val in (('Manufacturer', 'Panasonic'), ('MPN', mpn),
                                 ('Qualification', 'UNQUALIFIED: duty, suppression, thermal and footprint release HOLD')):
                    node.append(extra_property(prop(node, 'Description'), key, val))
                replacement = dump(node)
            elif node[0] == 'text' and re.search(r'\b'+coil_ref+r'\b', str(node[1])):
                text = re.sub(r'\b'+coil_ref+r'\b', ref+'B', str(node[1]))
                text = text.replace('represented coil', 'relay coil').replace('Represents the electromagnet', 'Is the electromagnet')
                text = text.replace('selection and ratings remain TBD.', 'duty/thermal/suppression remain HOLD.')
                node[1] = Q(text)
                replacement = dump(node)
            if replacement is not None:
                assert updated.count(original) == 1
                updated = updated.replace(original, replacement, 1)
        patches.append(patch(path, raw, updated))
    library = m.PROJECT / 'AMR_Power.kicad_sym'
    before = library.read_text(encoding='utf-8')
    assert library.read_bytes() == (BACKUP / library.name).read_bytes()
    end = before.rfind(')')
    after = before[:end]+'\n'+'\n'.join(dump(d) for d in definitions.values())+'\n'+before[end:]
    patches.append(patch(library, before, after))
    print('*** Begin Patch\n'+''.join(patches)+'*** End Patch')


if __name__ == '__main__':
    main()
