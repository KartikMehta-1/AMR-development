#!/usr/bin/env python3
"""Validate team definitions and references; never launch agents or robot tools.

Requires Python 3.11+ and PyYAML. Ownership is routing, not an ACL.
"""

from __future__ import annotations

import sys
import tomllib
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]
ROSTER = ROOT / "docs/agentic/engineering_team.yaml"
INDEX = ROOT / "docs/agentic/collateral_index.yaml"


def local_path(root: Path, value: str) -> Path:
    """Reject external/traversal references before checking existence."""
    path = Path(value)
    if path.is_absolute() or ":" in value or "\\" in value:
        raise ValueError(f"not a repository-relative reference: {value}")
    resolved = (root / path).resolve()
    if not resolved.is_relative_to(root.resolve()):
        raise ValueError(f"reference escapes repository: {value}")
    return resolved


def validate(root: Path, roster: dict, index: dict) -> list[str]:
    errors: list[str] = []

    def exists(value: str) -> Path | None:
        try:
            path = local_path(root, value)
        except (TypeError, ValueError) as exc:
            errors.append(str(exc))
            return None
        if not path.exists():
            errors.append(f"missing source: {value}")
            return None
        return path

    agents = roster.get("agents", [])
    names = [a["name"] for a in agents]
    if len(names) != len(set(names)):
        errors.append("duplicate agent names")
    if roster.get("coordinator") not in names:
        errors.append("missing configured coordinator")
    exists(roster["permission_contract"])
    for field in ("shared_context", "context_protocol", "source_snapshot", "delegation_policy"):
        value = roster.get(field)
        if not isinstance(value, str) or not value:
            errors.append(f"missing team reference: {field}")
        else:
            exists(value)
    policy = roster.get("delegation_policy")
    if policy and policy not in roster.get("shared_sources", []):
        errors.append("delegation policy must be a shared source")
    all_skills: set[str] = set()
    config_paths: set[Path] = set()
    for agent in agents:
        name = agent["name"]
        config = exists(agent["config"])
        exists(agent["role"])
        exists(agent["context"])
        if config:
            config_paths.add(config)
            data = tomllib.loads(config.read_text(encoding="utf-8"))
            for key in ("name", "description", "developer_instructions"):
                if not isinstance(data.get(key), str) or not data[key].strip():
                    errors.append(f"{name}: missing {key}")
            if policy and policy not in data.get("developer_instructions", ""):
                errors.append(f"{name}: missing delegation policy boot link")
            if data.get("name") != name:
                errors.append(f"{name}: config/roster name mismatch")
            if config.stem != name:
                errors.append(f"{name}: config filename mismatch")
            if "model" in data or "model_reasoning_effort" in data:
                errors.append(f"{name}: unexpected model override")
            if agent["mode"] == "read_only" and data.get("sandbox_mode") != "read-only":
                errors.append(f"{name}: reviewer config must request read-only")
        if not agent["skills"] or not agent["reviewers"]:
            errors.append(f"{name}: no skills or reviewers")
        for skill in agent["skills"]:
            path = exists(skill)
            all_skills.add(skill)
            if path:
                text = path.read_text(encoding="utf-8")
                if not text.startswith("---\n"):
                    errors.append(f"{skill}: missing frontmatter")
                    continue
                metadata = yaml.safe_load(text.split("---", 2)[1])
                if metadata.get("name") != path.parent.name or not metadata.get("description"):
                    errors.append(f"{skill}: invalid name/description")
        for reviewer in agent["reviewers"]:
            if reviewer not in names or reviewer == name:
                errors.append(f"{name}: invalid reviewer {reviewer}")
        for source in agent["sources"] + agent["ownership"]:
            exists(source)
    configured = {p.resolve() for p in (root / ".codex/agents").glob("*.toml")}
    if config_paths != configured:
        errors.append("roster and configured-agent file sets differ")
    discovered = {p.relative_to(root).as_posix() for directory in roster["skill_roots"]
                  for p in (root / directory).glob("*/SKILL.md")}
    if discovered != all_skills:
        errors.append("every repo skill must be routed to at least one role")
    asset_ids: set[str] = set()
    for asset in index["assets"]:
        if asset["id"] in asset_ids:
            errors.append(f"duplicate collateral id: {asset['id']}")
        asset_ids.add(asset["id"])
        if asset["owner"] not in names:
            errors.append(f"unknown collateral owner: {asset['owner']}")
        for field in ("status", "access", "use"):
            if not asset.get(field):
                errors.append(f"{asset['id']}: missing {field}")
        exists(asset["path"])
    return errors


def main() -> int:
    try:
        roster = yaml.safe_load(ROSTER.read_text(encoding="utf-8"))
        index = yaml.safe_load(INDEX.read_text(encoding="utf-8"))
        errors = validate(ROOT, roster, index)
    except (KeyError, TypeError, ValueError, OSError, yaml.YAMLError) as exc:
        errors = [f"invalid team definition: {exc}"]
    if errors:
        print("Engineering team validation: FAIL")
        for error in errors:
            print(f"- {error}")
        return 1
    print("Engineering team validation: PASS")
    print(f"- {len(roster['agents'])} agent definitions; {len(index['assets'])} collateral entries")
    print("- TOML/YAML structure, local references, reviewer routing and skill coverage checked")
    print("- no agents, ROS, Docker, CAD tools or hardware were launched")
    print("- client discovery, actual access enforcement and behavior remain unverified")
    return 0


if __name__ == "__main__":
    sys.exit(main())
