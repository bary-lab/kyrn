# Kyrn — Pure-Rust True B-Rep / NURBS CAD Engine
# One-command verified Windows PowerShell installer (x86_64).
# Usage:
#   irm https://raw.githubusercontent.com/bary-lab/kyrn/main/install.ps1 | iex
# Options:
#   $env:KYRN_INSTALL_DIR = "C:\custom\bin"   (default: $env:USERPROFILE\.local\bin)
#   $env:KYRN_VERSION     = "v4.7.0"          (default: latest GitHub release)

$ErrorActionPreference = "Stop"

$Repo = "bary-lab/kyrn"
$InstallDir = if ($env:KYRN_INSTALL_DIR) { $env:KYRN_INSTALL_DIR } else { Join-Path $env:USERPROFILE ".local\bin" }

if ($env:KYRN_VERSION) {
    $Tag = $env:KYRN_VERSION
} else {
    $Release = Invoke-RestMethod -Uri "https://api.github.com/repos/$Repo/releases/latest" -Headers @{ "User-Agent" = "kyrn-installer" }
    $Tag = $Release.tag_name
    if (-not $Tag) {
        throw "Failed to resolve latest Kyrn release tag from GitHub."
    }
}

$Stage = "kyrn-$Tag-windows-x86_64"
$Archive = "$Stage.zip"
$BaseUrl = "https://github.com/$Repo/releases/download/$Tag"

$TmpDir = Join-Path ([System.IO.Path]::GetTempPath()) ("kyrn_install_" + [System.Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Force -Path $TmpDir | Out-Null

try {
    $ZipPath = Join-Path $TmpDir $Archive
    $SumsPath = Join-Path $TmpDir "SHA256SUMS.txt"

    Write-Host "Downloading Kyrn $Tag (windows-x86_64)..."
    Invoke-WebRequest -Uri "$BaseUrl/$Archive" -OutFile $ZipPath
    Invoke-WebRequest -Uri "$BaseUrl/SHA256SUMS.txt" -OutFile $SumsPath

    $ExpectedSha = $null
    foreach ($Line in Get-Content -Path $SumsPath) {
        $Parts = ($Line.Trim() -split "\s+")
        if ($Parts.Count -ge 2 -and $Parts[1] -eq $Archive) {
            $ExpectedSha = $Parts[0].ToLowerInvariant()
            break
        }
    }
    if (-not $ExpectedSha) {
        throw "$Archive not found in SHA256SUMS.txt"
    }

    $ActualSha = (Get-FileHash -Path $ZipPath -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($ActualSha -ne $ExpectedSha) {
        throw "SHA-256 verification failed! Expected $ExpectedSha, got $ActualSha"
    }
    Write-Host "Verified SHA-256: $ActualSha"

    Expand-Archive -Path $ZipPath -DestinationPath $TmpDir -Force
    New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null

    Copy-Item -Path (Join-Path $TmpDir "$Stage\kyrn.exe") -Destination (Join-Path $InstallDir "kyrn.exe") -Force
    $LiteSrc = Join-Path $TmpDir "$Stage\kyrn-lite.exe"
    if (Test-Path $LiteSrc) {
        Copy-Item -Path $LiteSrc -Destination (Join-Path $InstallDir "kyrn-lite.exe") -Force
    }

    Write-Host "Installed kyrn.exe and kyrn-lite.exe to $InstallDir"
    & (Join-Path $InstallDir "kyrn.exe") --version

    if (-not ($env:PATH -split ";" | Where-Object { $_ -eq $InstallDir })) {
        Write-Host ""
        Write-Host "Note: add $InstallDir to your User PATH:"
        Write-Host "  [Environment]::SetEnvironmentVariable('Path', `$env:Path + ';$InstallDir', 'User')"
    }
} finally {
    Remove-Item -Path $TmpDir -Recurse -Force -ErrorAction SilentlyContinue
}
