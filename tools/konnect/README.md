# Konnect for AMR PCB development

Build from the portable project source in this directory. It contains Konnect 0.13.0, the AMR identity and custom-pad repairs, fixtures, and upstream licenses. The upstream base is `6bbe3e4f890ba1d37c0e5d5f38ccd03d90958c9e`. The adjacent JSON manifest records each file and the archive hash. Both artifacts come from transfer commit `7299c76f633c3a4585887e20a6eff3e21c9a2408`.

## Windows build and installation

Install Rustup, Visual Studio C++ Build Tools with the Windows SDK, CMake, and protoc with its standard includes. Use a Developer PowerShell with these tools on PATH. Build in a fresh directory from the repository root.

```powershell
$archive = Resolve-Path tools/konnect/konnect-source-portable.zip
$manifest = Get-Content tools/konnect/konnect-source-portable.json -Raw | ConvertFrom-Json
if ((Get-FileHash $archive).Hash -ne $manifest.archive_sha256) { throw 'Source archive hash mismatch' }
$source = Join-Path $env:TEMP ("konnect-amr-" + [guid]::NewGuid())
Expand-Archive -LiteralPath $archive -DestinationPath $source
Push-Location $source
try {
    cargo build --release --locked -p konnect
    if ($LASTEXITCODE) { throw 'Konnect build failed' }
    $installDir = Join-Path $env:LOCALAPPDATA 'AMR-Tools/Konnect'
    New-Item -ItemType Directory -Force $installDir | Out-Null
    Copy-Item target/release/konnect.exe $installDir -ErrorAction Stop
} finally { Pop-Location }
```

The archive pins Rust 1.96.0. Set `PROTOC` to the absolute compiler path if your package manager exposes a shim, and `PROTOC_INCLUDE` to the directory containing `google/protobuf/any.proto`.

## Project registration

Merge the following entry into the local project `.codex/config.toml`. Substitute this laptop's absolute paths. Use forward slashes in TOML strings.

```toml
[mcp_servers.konnect]
command = "C:/Users/YOUR_USER/AppData/Local/AMR-Tools/Konnect/konnect.exe"
args = ["--client", "codex"]

[mcp_servers.konnect.env]
KICAD_CLI = "C:/Program Files/KiCad/10.0/bin/kicad-cli.exe"
KICAD_CLI_PATH = "C:/Program Files/KiCad/10.0/bin/kicad-cli.exe"
```

Confirm registration with `codex mcp get konnect`. Run `python tools/konnect/check_stdio.py` with Python 3.11 or later to verify initialization, tool discovery, and a read-only `get_installation_info` call through the registered executable. In a project session that has loaded the connector, the same tool reports the serving executable, CLI discovery, and IPC status. An editor connection requires a running compatible KiCad editor with its IPC API enabled. The original workstation used KiCad 10.0.6. Use the [PCB entry point](../../PCB/README.md) for the saved project.
