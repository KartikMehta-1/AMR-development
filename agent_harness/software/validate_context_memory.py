#!/usr/bin/env python3
"""Read-only context/reference and listed-source identity checks, never runtime.

Requires Python 3.11+ and PyYAML. Hash equality is not engineering validation.
"""

from __future__ import annotations

from datetime import date
import hashlib
from pathlib import Path
import re
import sys
import tomllib

import yaml

from validate_engineering_team import ROOT, ROSTER, local_path


def matches_snapshot(path: Path, digest: str) -> bool:
    content = path.read_bytes()
    if hashlib.sha256(content).hexdigest() == digest:
        return True
    # Allow checkout EOL conversion only for known source and documentation formats.
    # Native designs and unrecognized assets retain byte-exact identity.
    if path.suffix.lower() not in {".md", ".toml", ".yaml", ".yml", ".py", ".c", ".cpp", ".h", ".hpp"}:
        return False
    lf = content.replace(b"\r\n", b"\n")
    return any(hashlib.sha256(version).hexdigest() == digest
               for version in (lf, lf.replace(b"\n", b"\r\n")))


def validate(root: Path, roster: dict, snapshot: dict,
             handoffs: dict[str, dict] | None = None) -> list[str]:
    errors: list[str] = []

    def source(value: str) -> Path | None:
        try:
            path = local_path(root, value)
            if not path.is_file():
                errors.append(f"missing context source file: {value}")
                return None
            return path
        except (TypeError, ValueError) as exc:
            errors.append(str(exc))
            return None

    def dated(value: str, label: str) -> None:
        try:
            if not isinstance(value, str):
                raise ValueError("date must be a quoted ISO date")
            date.fromisoformat(value)
        except (TypeError, ValueError):
            errors.append(f"{label}: invalid updated_at date")

    if snapshot.get("schema_version") != 1:
        errors.append("unsupported source snapshot schema")
    dated(snapshot.get("updated_at"), "snapshot")
    hashes = snapshot.get("sources", {})
    if not isinstance(hashes, dict):
        return errors + ["snapshot sources must be a mapping"]
    shared = set(roster["shared_sources"])
    shared.update([roster["shared_context"], roster["context_protocol"]])
    expected = set(shared)
    consumers: dict[str, set[str]] = {p: {"all roles"} for p in shared}
    context_paths: set[str] = set()
    for agent in roster["agents"]:
        name = agent["name"]
        context_ref = agent["context"]
        context = source(context_ref)
        if context_ref in context_paths:
            errors.append(f"{name}: duplicate role context path")
        context_paths.add(context_ref)
        if context and context.stem != name:
            errors.append(f"{name}: context filename mismatch")
        if handoffs is not None:
            memory = handoffs.get(name, {})
        elif context:
            memory = yaml.safe_load(context.read_text(encoding="utf-8"))
        else:
            continue
        if not isinstance(memory, dict):
            errors.append(f"{name}: handoff must be a mapping")
            continue
        if memory.get("schema_version") != 1 or memory.get("agent") != name:
            errors.append(f"{name}: handoff schema/identity mismatch")
        dated(memory.get("updated_at"), name)
        if memory.get("status") not in ("orientation_only", "task_handoff"):
            errors.append(f"{name}: invalid handoff status")
        for field in ("scope_summary", "source_refs", "carry_forward",
                      "next_tasks", "open_questions"):
            if not memory.get(field):
                errors.append(f"{name}: missing {field}")
        for field in ("source_refs", "carry_forward", "next_tasks", "open_questions"):
            value = memory.get(field)
            if not isinstance(value, list) or not all(isinstance(v, str) and v for v in value):
                errors.append(f"{name}: {field} must be a list of nonempty strings")
        refs = memory.get("source_refs", [])
        if not isinstance(refs, list) or not all(isinstance(v, str) for v in refs):
            refs = []
        if len(refs) != len(set(refs)):
            errors.append(f"{name}: duplicate source references")
        if not set(agent["sources"]).issubset(refs):
            errors.append(f"{name}: roster sources missing from handoff")
        if "last_handoff" not in memory or "last_validation" not in memory:
            errors.append(f"{name}: missing task evidence fields")
        if memory.get("status") == "orientation_only" and (
                memory.get("last_handoff") is not None or memory.get("last_validation") is not None):
            errors.append(f"{name}: orientation cannot claim task evidence")
        if memory.get("status") == "task_handoff" and not memory.get("last_handoff"):
            errors.append(f"{name}: task handoff needs a task packet")
        for field in ("last_handoff", "last_validation"):
            if memory.get(field) is not None:
                source(memory[field])
        config = source(agent["config"])
        if config:
            instructions = tomllib.loads(config.read_text(encoding="utf-8")).get(
                "developer_instructions", "")
            for required in (roster["shared_context"], roster["context_protocol"], context_ref):
                if required not in instructions:
                    errors.append(f"{name}: config does not reference {required}")
        role_sources = set(refs + [agent["role"], agent["config"]] + agent["skills"])
        expected.update(role_sources)
        for ref in role_sources:
            consumers.setdefault(ref, set()).add(name)
    covered = set()
    for snapshot_ref, digest in hashes.items():
        ref = snapshot_ref
        # Preserve the identity from before the repository skill directory moved.
        if ref.startswith(".codex/skills/"):
            current_ref = ".agents/skills/" + ref.removeprefix(".codex/skills/")
            if ref == ".codex/skills/amr-test-runner/SKILL.md":
                current_ref = ".agents/skills/amr-software-validation/SKILL.md"
            if current_ref in expected and ref not in expected:
                ref = current_ref
        if ref in covered:
            errors.append(f"duplicate snapshot coverage: {ref}")
        covered.add(ref)
        path = source(ref)
        if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
            errors.append(f"invalid SHA256 for {snapshot_ref}")
            continue
        if path and not matches_snapshot(path, digest):
            affected = ", ".join(sorted(consumers.get(ref, {"snapshot only"})))
            errors.append(f"source changed: {ref} (refresh context for {affected})")
    for ref in sorted(expected - covered):
        errors.append(f"source not snapshotted: {ref}")
    return errors


def main() -> int:
    try:
        roster = yaml.safe_load(ROSTER.read_text(encoding="utf-8"))
        snapshot_path = local_path(ROOT, roster["source_snapshot"])
        snapshot = yaml.safe_load(snapshot_path.read_text(encoding="utf-8"))
        errors = validate(ROOT, roster, snapshot)
    except (KeyError, TypeError, ValueError, OSError, yaml.YAMLError) as exc:
        errors = [f"invalid context definition: {exc}"]
    if errors:
        print("AMR context memory validation: FAIL")
        for error in errors:
            print(f"- {error}")
        print("- inspect changed sources; do not blindly refresh hashes")
        return 1
    print("AMR context memory validation: PASS")
    print(f"- {len(roster['agents'])} role handoffs; {len(snapshot['sources'])} listed source identities")
    print("- references, dates, identities, boot links and SHA256 checked")
    print("- unchanged bytes do not prove memory accuracy, agent loading or hardware readiness")
    print("- no agents or robot/runtime tools launched; no sources written")
    return 0


if __name__ == "__main__":
    sys.exit(main())
