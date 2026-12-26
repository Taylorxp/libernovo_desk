[CmdletBinding()]
param(
    [Parameter(Position=0)]
    [ValidateSet("help","static","format","format-check","build","size","host","check")]
    [string]$Command="help",
    [ValidateSet("6.0.3")]
    [string]$IdfVer="6.0.3",
    [string]$IdfToolsPath="C:\Espressif",
    [string]$BuildDir="build"
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$env:PYTHONDONTWRITEBYTECODE = "1"
$env:PYTHONUTF8 = "1"
function Invoke-Checked([string]$Exe, [string[]]$Arguments) {
    & $Exe @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Exe returned $LASTEXITCODE" }
}
function Get-Formatter {
    $found = Get-Item (Join-Path $IdfToolsPath "tools\esp-clang\esp-19.*\esp-clang\bin\clang-format.exe") -ErrorAction SilentlyContinue |
             Sort-Object FullName -Descending | Select-Object -First 1
    $exe = if ($found) { $found.FullName } else { (Get-Command clang-format -ErrorAction Stop).Source }
    $version = & $exe --version
    if ($LASTEXITCODE -ne 0 -or "$version" -notmatch '\bversion 19\.') {
        throw "Expected B formatter major version 19; got: $version ($exe)"
    }
    Write-Host "[format] $version ($exe)"
    return $exe
}
function Invoke-Style([bool]$Apply) {
    $exe = Get-Formatter
    $paths = @(& python tools/py/project_sources.py)
    if ($LASTEXITCODE -ne 0 -or $paths.Count -eq 0) { throw "Source inventory failed" }
    if ($Apply) {
        Invoke-Checked python @("tools/py/add_endif_comments.py")
    }
    $opts = if ($Apply) { @("-i") } else { @("--dry-run", "--Werror") }
    for ($i=0; $i -lt $paths.Count; $i+=16) {
        $end = [Math]::Min($i+15, $paths.Count-1)
        Invoke-Checked $exe (@($opts) + @($paths[$i..$end]))
    }
    Write-Host "[format] $($paths.Count) owned .c/.h files"
}
function Invoke-Static {
    Invoke-Checked python @("tools/py/check_style_contracts.py")
    Invoke-Checked python @("tools/py/add_endif_comments.py","--check")
    Invoke-Checked python @("tools/py/check_code_structure.py")
}
function Invoke-Firmware([string]$Action) {
    # EIM profile chooses one consistent CMake, Ninja, Python and Xtensa installation.
    $profilePath = Join-Path $IdfToolsPath "tools\Microsoft.v$IdfVer.PowerShell_profile.ps1"
    if (Test-Path -LiteralPath $profilePath) { . $profilePath }
    if (-not $env:IDF_PATH -or -not $env:IDF_PYTHON_ENV_PATH) {
        throw "Activate ESP-IDF $IdfVer or install its EIM profile under $IdfToolsPath"
    }
    $idfpy = Join-Path $env:IDF_PATH "tools\idf.py"
    $idfPython = Join-Path $env:IDF_PYTHON_ENV_PATH "Scripts\python.exe"
    $versionFile = Get-Content -Raw -LiteralPath (Join-Path $env:IDF_PATH "tools\cmake\version.cmake")
    $parts = foreach ($part in @("MAJOR","MINOR","PATCH")) {
        if ($versionFile -notmatch ("set\(IDF_VERSION_" + $part + "\s+(\d+)\)")) { throw "Cannot read IDF version" }
        $Matches[1]
    }
    if (($parts -join ".") -ne $IdfVer) { throw "Unexpected IDF $($parts -join '.') at $env:IDF_PATH" }
    Write-Host "[build] ESP-IDF $IdfVer; $env:IDF_PATH; $BuildDir"
    Invoke-Checked $idfPython @($idfpy,"-B",$BuildDir,"-DIDF_TARGET=esp32s3",$Action)
    $description = Get-Content -Raw -LiteralPath (Join-Path $BuildDir "project_description.json") | ConvertFrom-Json
    if ($description.target -ne "esp32s3" -or $description.project_name -ne "od2_new") {
        throw "Built an unexpected firmware target: $($description.project_name) / $($description.target)"
    }
}
Push-Location -LiteralPath $Root
try {
    switch ($Command) {
        "static" { Invoke-Static }
        "format" { Invoke-Style $true }
        "format-check" { Invoke-Style $false }
        "build" { Invoke-Firmware "build" }
        "size" { Invoke-Firmware "size" }
        "host" {
            $scripts = @(Get-ChildItem -LiteralPath (Join-Path $Root "tools/verification") -Filter "check_*.py" -File | Sort-Object Name)
            if ($scripts.Count -eq 0) { throw "No host verification scripts found" }
            foreach ($script in $scripts) { Invoke-Checked python @($script.FullName) }
            Write-Host "[host] $($scripts.Count) suites passed; SDK, on-target timing and hardware not tested."
        }
        "check" {
            Invoke-Static
            Invoke-Style $false
            Invoke-Firmware "build"
            Invoke-Checked git @("diff","--check")
            Invoke-Checked git @("diff","--cached","--check")
            Write-Host "[check] Passed. Hardware, OTA and on-target timing have not been tested."
        }
        "help" { Write-Host "dev.cmd [-IdfVer 6.0.3] [-BuildDir build] static|format|format-check|build|size|host|check" }
    }
} catch { Write-Error -ErrorAction Continue $_; exit 1 }
finally { Pop-Location }
exit 0
