"""Reproduce read-only archive inspection and exact embedded-asset extraction."""
from pathlib import Path
import hashlib
import io
import json
import re
import struct
import zipfile
import zlib
import olefile

ROOT = Path(__file__).resolve().parent


def member(raw):
    pos = raw.index(b"PK\x03\x04")
    fields = struct.unpack_from("<4s5H3I2H", raw, pos)
    name_length, extra_length = fields[-2:]
    name = raw[pos + 30:pos + 30 + name_length].decode()
    start = pos + 30 + name_length + extra_length
    packed = raw[start:start + fields[7]]
    data = zlib.decompress(packed, -15) if fields[3] == 8 else packed
    assert len(data) == fields[8]
    assert zlib.crc32(data) == fields[6]
    return name, data


name, data = member((ROOT / "EVT010_board_zip_member.bin").read_bytes())
board = olefile.OleFileIO(io.BytesIO(data))
records = board.openstream("Models/Data").read()
index = 0
pos = 0
models = []
while pos < len(records):
    length = struct.unpack_from("<I", records, pos)[0]
    record = records[pos + 4:pos + 4 + length].rstrip(b"\x00")
    fields = dict(item.split(b"=", 1) for item in record.split(b"|") if b"=" in item)
    model_name = fields[b"NAME"].decode()
    models.append(model_name)
    if model_name == "Res_CSS4J-4026R-L500F_4026.STEP":
        packed = board.openstream(f"Models/{index}").read()
        step = zlib.decompress(packed)
        assert step.startswith(b"ISO-10303-21;")
        assert b"END-ISO-10303-21;" in step
        target = ROOT / model_name
        if target.exists():
            assert target.read_bytes() == step
        else:
            target.write_bytes(step)
        ids = re.findall(rb"(?m)^#(\d+)\s*=", step)
        refs = re.findall(rb"#(\d+)", step)
        print(json.dumps({
            "source_member": name,
            "source_member_bytes": len(data),
            "source_member_sha256": hashlib.sha256(data).hexdigest(),
            "model_index": index,
            "metadata": record.decode(),
            "compressed_bytes": len(packed),
            "compressed_sha256": hashlib.sha256(packed).hexdigest(),
            "model_bytes": len(step),
            "model_sha256": hashlib.sha256(step).hexdigest(),
            "entity_definitions": len(ids),
            "unique_entity_ids": len(set(ids)),
            "unresolved_references": len(set(refs) - set(ids)),
            "millimetres_present": b"SI_UNIT(.MILLI.,.METRE.)" in step,
            "solid_breps": step.count(b"MANIFOLD_SOLID_BREP"),
            "header": step[:step.index(b"DATA;")].decode(errors="replace"),
        }, indent=2))
    pos += 4 + length
    index += 1
print("Embedded model names:", models)
notice_name, notice = member((ROOT / "TIDM821_notice_zip_member.bin").read_bytes())
notice_path = ROOT / "TIDM821_Important_Notice_and_Disclaimer.pdf"
if notice_path.exists():
    assert notice_path.read_bytes() == notice
else:
    notice_path.write_bytes(notice)
print("Original archive notice:", notice_name)
for item in sorted(ROOT.iterdir()):
    if item.is_file() and item.name != "SOURCE_MANIFEST.md":
        print(item.name, item.stat().st_size, hashlib.sha256(item.read_bytes()).hexdigest())
