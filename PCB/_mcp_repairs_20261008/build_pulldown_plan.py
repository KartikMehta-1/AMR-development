"""Prepare scoped MCP requests; this planner never writes native schematics."""
import json, runpy
from pathlib import Path

out = Path(__file__).resolve().parent
h = runpy.run_path(str(out.parent / '_readability_cleanup_20261008/layout_tools.py'))
c, p = h['child'], h['prop']
sheet = '07_connectors.kicad_sch'
_, entries = h['load'](sheet)
libs = h['libraries'](entries)
syms = {p(a, 'Reference')[2]: a for _, a in entries if a[0] == 'symbol'}
ops, targets = [], {}

def point(x, y): return [round(x, 5), round(y, 5)]
def obj(q): return dict(zip(('x', 'y'), q))
def call(name, args): ops.append({'name': name, 'sheet': sheet, 'args': args})
def delete_label(q):
    matches = [a for _, a in entries if a[0] == 'label' and
               point(*map(float, c(a, 'at')[1:3])) == q]
    assert len(matches) == 1, (q, matches)
    call('delete_schematic_net_label', {'netName': matches[0][1], 'position': obj(q)})
def delete_wire(a, b):
    found = [w for _, w in entries if w[0] == 'wire' and
             {tuple(map(float, q[1:])) for q in c(w, 'pts')[1:]} == {tuple(a), tuple(b)}]
    assert len(found) == 1, (a, b, found)
    call('delete_schematic_wire', {'start': obj(a), 'end': obj(b)})
def wire(*points):
    call('add_schematic_wire', {'waypoints': points, 'snapToPins': False})

for r, q in [('R51','Q7'), ('R53','Q8'), ('R55','Q9'), ('R57','Q10'), ('R59','Q11'), ('R73','Q12')]:
    rp = h['pins'](syms[r], libs)
    qp = h['pins'](syms[q], libs)
    gate, ground = qp['1'][0], qp['2'][0]
    is_fet = q == 'Q12'
    base_y = gate[1]
    branch_x = round(gate[0] - 5.08, 5)  # Existing joined wire endpoint: no split.
    body_y = round(base_y + (12.7 if is_fet else 10.16), 5)
    return_y = round(base_y + (20.32 if is_fet else 17.78), 5)
    for pin, dx in [('1', -5.08), ('2', 5.08)]:
        end = point(rp[pin][0][0] + dx, rp[pin][0][1])
        delete_label(end)
        delete_wire(point(*rp[pin][0]), end)
    old_ground_end = point(ground[0] - 5.08, ground[1])
    delete_label(old_ground_end)
    delete_wire(point(*ground), old_ground_end)
    # Detached first: the rotate tool has no wires or labels to drag.
    call('rotate_schematic_component', {'reference': r, 'angle': 0})
    call('move_schematic_component', {'reference': r, 'position': obj(point(branch_x, body_y)), 'preserveWires': False})
    call('edit_schematic_component', {'reference': r, 'fieldPositions': {
        'Reference': {'x': round(branch_x-3.81,5), 'y': round(body_y-1.905,5), 'angle': 0, 'justify':'right'},
        'Value': {'x': round(branch_x-3.81,5), 'y': round(body_y+1.905,5), 'angle': 0, 'justify':'right'},
    }})
    wire(point(branch_x, base_y), point(branch_x, body_y-3.81))
    wire(point(branch_x, body_y+3.81), point(branch_x, return_y), point(ground[0], return_y), point(*ground))
    call('add_schematic_net_label', {'netName': 'PACK_NEG', 'position': point(ground[0], return_y), 'orientation': 0})
    targets[r] = {'transistor': q, 'position': point(branch_x, body_y), 'angle':0,
                  'branch': point(branch_x,base_y), 'ground':point(ground[0],return_y)}

# The previous vertical base label would cut across the new R59 caption.
delete_label([279.4,154.94])
call('add_schematic_net_label', {'netName':'ESTOP_LED_BASE', 'position':[279.4,154.94], 'orientation':0})
for name, bounds, size in [
    ('pulldowns-upper.png', (242,15,351,82), (1800,1100)),
    ('pulldowns-middle.png', (242,76,403,142), (2200,1000)),
    ('pulldowns-lower.png', (242,137,403,181), (2200,750)),
    ('pulldowns-opto.png', (230,212,355,263), (2100,850)),
]:
    call('get_schematic_view_region', dict(zip(('x1','y1','x2','y2','width','height'), (*bounds,*size))))
    ops[-1]['image'] = name
call('get_schematic_view', {'width':5000,'height':3500})
ops[-1]['image'] = 'pulldowns-sheet07.png'
call('export_schematic_pdf', {'outputPath':str(out/'pulldowns-after.pdf')})
ops[-1]['sheet'] = 'AMR_Power_Safety_A.kicad_sch'
(out/'pulldowns-plan.json').write_text(json.dumps({'id':'pulldowns-plan','operations':ops},indent=2))
(out/'pulldowns-targets.json').write_text(json.dumps(targets,indent=2))
print(f'Prepared {len(ops)} explicit MCP calls for {len(targets)} pull-downs.')
