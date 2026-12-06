param(
    [Parameter(Mandatory = $true)]
    [ValidateSet("gimbal", "chassis", "legacy")]
    [string]$Role,

    [ValidateSet("Debug", "Release")]
    [string]$Preset = "Release"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot

$YamlMap = @{
    "gimbal"  = "User/sentry_gimbal.yaml"
    "chassis" = "User/sentry_chassis.yaml"
    "legacy"  = "User/xrobot.yaml"
}
$OutNameMap = @{
    "gimbal"  = "mc02_sentry_gimbal.elf"
    "chassis" = "mc02_sentry_chassis.elf"
    "legacy"  = "mc02_legacy.elf"
}

$YamlPath = $YamlMap[$Role]
$BuildDir = Join-Path $RepoRoot "build/$Preset"
$RawElf = Join-Path $BuildDir "CtrBoard-H7_ALL.elf"
$RawBin = Join-Path $BuildDir "CtrBoard-H7_ALL.bin"
$OutElf = Join-Path $BuildDir $OutNameMap[$Role]
$OutBin = Join-Path $BuildDir ([System.IO.Path]::ChangeExtension($OutNameMap[$Role], ".bin"))
$RawMap = Join-Path $BuildDir "CtrBoard-H7_ALL.map"
$OutMap = Join-Path $BuildDir ([System.IO.Path]::ChangeExtension($OutNameMap[$Role], ".map"))

Push-Location $RepoRoot
try {
    Write-Host "[1/3] xrobot gen -c $YamlPath"
    xrobot gen -c $YamlPath
    if ($LASTEXITCODE -ne 0) {
        throw "xrobot gen failed with exit code $LASTEXITCODE"
    }

    if (-not (Test-Path (Join-Path $BuildDir "build.ninja"))) {
        Write-Host "[2/3] cmake --preset $Preset"
        cmake --preset $Preset
        if ($LASTEXITCODE -ne 0) {
            throw "cmake configure failed with exit code $LASTEXITCODE"
        }
    }

    Write-Host "[2/3] cmake --build --preset $Preset"
    cmake --build --preset $Preset
    if ($LASTEXITCODE -ne 0) {
        throw "cmake build failed with exit code $LASTEXITCODE"
    }

    Write-Host "[3/3] Copy verified firmware for role '$Role'"
    Copy-Item -Force $RawElf $OutElf
    if (Test-Path $RawBin) { Copy-Item -Force $RawBin $OutBin }
    if (Test-Path $RawMap) { Copy-Item -Force $RawMap $OutMap }
    Write-Host "OK: $OutElf"
}
finally {
    Pop-Location
}
