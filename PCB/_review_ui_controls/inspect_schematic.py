"""Read-only KiCad S-expression inspection for the UI-control migration."""
import json
import re
import sys
from pathlib import Path

def nodes(text):
    depth = 0
    start = None
    for match in re.finditer(r'"(?:\\.|[^"\\])*"|[()]', text):
        token = match.group()
        if token == '(':
            depth += 1
            if depth == 2:
                start = match.start()
        elif token == ')':
            if depth == 2:
                yield text[start:match.end()]
            depth -= 1
    assert depth == 0

if __name__ == '__main__':
    for arg in sys.argv[1:]:
        path = Path(arg)
        print(path.name)
        for node in nodes(path.read_text(encoding='utf-8')):
            kind = re.match(r'\((\S+)', node)[1]
            if kind in ('symbol', 'text', 'no_connect', 'sheet'):
                ref = re.search(r'\(property "Reference" "([^"]+)"', node)
                at = re.search(r'\(at ([^)]+)\)', node)
                uuid = re.search(r'\(uuid "([^"]+)"', node)
                value = re.match(r'\(text ("(?:\\.|[^"\\])*")', node)
                if kind == 'symbol' and (not ref or ref[1] not in ('J8','J9','J10')):
                    continue
                print(json.dumps(dict(kind=kind, ref=ref[1] if ref else None,
                    at=at[1] if at else None, uuid=uuid[1] if uuid else None,
                    text=json.loads(value[1]) if value else None)))
