"""Check a local Konnect registration without opening or changing a design."""

import json
import os
from pathlib import Path
import subprocess
import tomllib


def main():
    root = Path(__file__).resolve().parents[2]
    with (root / ".codex/config.toml").open("rb") as config:
        server = tomllib.load(config)["mcp_servers"]["konnect"]
    requests = [
        {"id": 1, "method": "initialize", "params": {
            "protocolVersion": "2025-06-18", "capabilities": {},
            "clientInfo": {"name": "amr-setup-check", "version": "1"},
        }},
        {"method": "notifications/initialized"},
        {"id": 2, "method": "tools/list"},
        {"id": 3, "method": "tools/call", "params": {
            "name": "get_installation_info", "arguments": {},
        }},
    ]
    stdin = "".join(json.dumps({"jsonrpc": "2.0", **r}) + "\n" for r in requests)
    result = subprocess.run(
        [server["command"], *server.get("args", [])],
        cwd=server.get("cwd", root), env={**os.environ, **server.get("env", {})},
        input=stdin, capture_output=True, encoding="utf-8", timeout=60, check=True,
    )
    replies = {r["id"]: r for line in result.stdout.splitlines()
               if "id" in (r := json.loads(line))}
    print("Server:", replies[1]["result"]["serverInfo"])
    tools = replies[2]["result"]["tools"]
    if not any(t["name"] == "get_installation_info" for t in tools):
        raise RuntimeError("Missing get_installation_info")
    info = replies[3]["result"]
    if info.get("isError"):
        raise RuntimeError(info["content"])
    print("Advertised tools:", len(tools))
    print(json.dumps(info["content"], indent=2))


if __name__ == "__main__":
    main()
