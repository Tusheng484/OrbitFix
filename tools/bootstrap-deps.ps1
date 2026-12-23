[CmdletBinding()]
param([switch]$Offline)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$cache = Join-Path $projectRoot 'work/downloads'
$destination = Join-Path $projectRoot 'third_party'
New-Item -ItemType Directory -Force -Path $cache | Out-Null
$lock = Get-Content -Raw -LiteralPath (Join-Path $destination 'dependencies.lock.json') | ConvertFrom-Json
foreach ($dependency in $lock.dependencies) {
    $archive = Join-Path $cache $dependency.archive
    if (-not (Test-Path -LiteralPath $archive)) {
        if ($Offline) { throw "Offline archive missing: $archive" }
        $partial = "$archive.partial"
        Invoke-WebRequest -Uri $dependency.url -OutFile $partial
        if ((Get-FileHash -LiteralPath $partial -Algorithm SHA256).Hash -ne $dependency.sha256) {
            throw "SHA256 mismatch: $($dependency.name); archive was not installed."
        }
        Move-Item -LiteralPath $partial -Destination $archive
    }
    if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne $dependency.sha256) {
        throw "SHA256 mismatch: $archive"
    }
    $tree = Join-Path $destination $dependency.directory
    $required = Join-Path $tree $dependency.required_file
    if (-not (Test-Path -LiteralPath $required -PathType Leaf)) {
        if ((Test-Path -LiteralPath $tree) -and
            (Get-ChildItem -LiteralPath $tree -Force | Select-Object -First 1)) {
            throw "Incomplete dependency tree, missing $required. Back up the existing directory before reinstalling."
        }
        & tar -xf $archive -C $destination
        if ($LASTEXITCODE -ne 0) { throw "Extraction failed: $archive" }
        if (-not (Test-Path -LiteralPath $required -PathType Leaf)) {
            throw "Archive did not provide $required"
        }
    }
    Write-Host "$($dependency.name) $($dependency.version): archive SHA256 verified; source at $tree"
}
