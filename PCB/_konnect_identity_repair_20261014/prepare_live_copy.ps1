param()
$ErrorActionPreference = 'Stop'
$evidenceRoot = $PSScriptRoot
$repoRoot = [IO.Path]::GetFullPath((Join-Path $evidenceRoot '../..'))
$copyRoot = Join-Path $evidenceRoot 'live-copy/PCB'
if (Test-Path -LiteralPath $copyRoot) {
    throw "Live-copy target already exists; inspect it rather than replacing: $copyRoot"
}
$nativeSource = Join-Path $repoRoot 'PCB/AMR_Power_Safety_A/AMR_Power_Safety_A'
$nativeTarget = Join-Path $copyRoot 'AMR_Power_Safety_A/AMR_Power_Safety_A'
New-Item -ItemType Directory -Path $nativeTarget | Out-Null
$records = [System.Collections.Generic.List[object]]::new()
function Copy-VerifiedFile([string]$Source, [string]$Destination) {
    if (Test-Path -LiteralPath $Destination) { throw "Refusing overwrite: $Destination" }
    $targetParent = Split-Path -Parent $Destination
    if (-not (Test-Path -LiteralPath $targetParent)) {
        New-Item -ItemType Directory -Path $targetParent | Out-Null
    }
    $before = (Get-FileHash -Algorithm SHA256 -LiteralPath $Source).Hash.ToLowerInvariant()
    Copy-Item -LiteralPath $Source -Destination $Destination
    $copied = (Get-FileHash -Algorithm SHA256 -LiteralPath $Destination).Hash.ToLowerInvariant()
    $after = (Get-FileHash -Algorithm SHA256 -LiteralPath $Source).Hash.ToLowerInvariant()
    if ($before -ne $copied -or $before -ne $after) { throw "Unstable or differing copy: $Source" }
    $records.Add([ordered]@{ source = $Source; copy = $Destination; sha256 = $copied })
}
# Keep the native project/library relative directory structure. Do not copy
# locks, automatic histories or old backups, and do not edit any native bytes.
Get-ChildItem -LiteralPath $nativeSource -File -Recurse | Where-Object {
    $_.FullName -notmatch '[\\/]AMR_Power_Safety_A-backups[\\/]|[\\/]\.history[\\/]' -and
    $_.Name -notmatch '\.lck$|\.bak$'
} | ForEach-Object {
    $relative = [IO.Path]::GetRelativePath($nativeSource, $_.FullName)
    Copy-VerifiedFile $_.FullName (Join-Path $nativeTarget $relative)
}
foreach ($module in @('Orin', 'USB')) {
    $moduleSource = Join-Path $repoRoot "PCB/AMR_${module}_Converter"
    $moduleTarget = Join-Path $copyRoot "AMR_${module}_Converter"
    $libraryName = "${module}_Candidates"
    Copy-VerifiedFile (Join-Path $moduleSource "$libraryName.kicad_sym") (Join-Path $moduleTarget "$libraryName.kicad_sym")
    $librarySource = Join-Path $moduleSource "$libraryName.pretty"
    Get-ChildItem -LiteralPath $librarySource -File -Recurse | ForEach-Object {
        $relative = [IO.Path]::GetRelativePath($librarySource, $_.FullName)
        Copy-VerifiedFile $_.FullName (Join-Path $moduleTarget "$libraryName.pretty/$relative")
    }
}
$manifest = [ordered]@{
    status = 'PASS_BYTE_IDENTICAL_COPY'
    purpose = 'Isolated live sync reproduction, never the canonical board'
    count = $records.Count
    source_project = $nativeSource
    copy_project = $nativeTarget
    files = $records
}
$manifest | ConvertTo-Json -Depth 6 | Set-Content -LiteralPath (Join-Path $evidenceRoot 'live-copy-manifest.json') -Encoding utf8
[pscustomobject]$manifest | Select-Object status,count,copy_project | ConvertTo-Json
