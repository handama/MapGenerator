# ============================================================================
# preview.ps1 - one-stop build / generate / render workflow for the RMG terrain
# generator preview harness (build output only, source tree untouched).
#
#   # rebuild generator objects + PreviewMaps.cpp + link (run this after any
#   # change under MapGenerator/MapGenerator/)
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -BuildOnly
#
#   # rebuild if sources changed, generate ONE fixed map, render the PNGs
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -Seed 1003 -Water 60
#
#   # extra options: -Cliffs 100 -Width 80 -Height 120 -Connectivity 100
#   #                -Land inland|mountainous -Theater temperate|snow
#   #                -Roads 0 -Veg 50 -Stages -Label mylabel -Out <dir>
#   #                -Mode framework|normal
#
#   # rendering mode: framework (default) draws the fa2extra overlay plus
#   # NewMarbleMadness / HeightBase / MMRampBase framework art; normal draws the
#   # original theatre TMP art of every tile with the plain RampBase ramps.
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -Seed 1003 -Mode normal
#
#   # batch: one map per line, same --options as the CLI
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -Batch cases.txt
#
#   # render an existing state only (no generation)
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -Render out/demo.state
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -Render out/demo.state -Crop 120,100,25
#   ./MapGenerator/Tools/PreviewHarness/preview.ps1 -Render out/demo.state -Mode normal
#
# Build: the generator is MapGenerator/MapGeneratorCli.vcxproj (Release, the
# shipped tool) and the preview harness is PreviewHarness.vcxproj (QA). Both are
# ordinary MSBuild projects; this script only runs them.
#
# Incremental behaviour: a hash of every MapGenerator/*.cpp/.h/.inl/.vcxproj,
# PreviewMaps.cpp and this script is stored in PreviewHarness/build.sha256. Any
# change (e.g. an edit to MapGen.h) triggers the two MSBuild builds first, so the
# generate command above is always "rebuild+run".
#
# Requires: Visual Studio with the x86 MSVC toolchain (vswhere), Python 3 +
# Pillow for rendering.
# ============================================================================
param(
    [switch]$Build,
    [switch]$BuildOnly,
    [switch]$Force,
    [switch]$NoBuild,
    [uint32]$Seed,
    [int]$Water = 50,
    [int]$Cliffs = 100,
    [int]$Width = 80,
    [int]$Height = 120,
    [int]$Connectivity = 100,
    [string]$Land = 'inland',
    [string]$Theater = 'temperate',
    [int]$Roads = 0,
    [int]$Highways = 0,
    [ValidateRange(0,8)][int]$Players = 2,
    [int]$StartingArea = 400,
    [int]$Veg = 50,
    [int]$Ore = 50,
    [int]$Slopes = 50,
    [ValidateSet(0, 1)][int]$Tech = 1,
    [switch]$Stages,
    [switch]$SaveMap,
    [string]$Label,
    [string]$Out,
    [string]$Batch,
    [string]$Render,
    [string]$Png,
    [string]$Crop,
    [string]$Title,
    [ValidateSet('framework', 'normal')][string]$Mode = 'framework',
    [switch]$NoRender
)

$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../../..'))
$harnessProject = Join-Path $root 'MapGenerator/MapGenerator/PreviewHarness.vcxproj'
$cliProject = Join-Path $root 'MapGenerator/MapGenerator/MapGeneratorCli.vcxproj'
# QA build of the harness: same sources as the shipped tool, diagnostics on.
$exe = Join-Path $root 'MapGenerator/Release/PreviewHarness/PreviewHarness.exe'
$cliExe = Join-Path $root 'MapGenerator/Release/MapGeneratorCli.exe'
$harness = Join-Path $root 'MapGenerator/Release/PreviewHarness'
$driverSrc = Join-Path $PSScriptRoot 'PreviewMaps.cpp'
$signatureFile = Join-Path $harness 'build.sha256'
$renderer = Join-Path $PSScriptRoot 'preview_render.py'

function Get-BuildSignature {
    $inputs = @()
    $inputs += Get-ChildItem -LiteralPath (Join-Path $root 'MapGenerator/MapGenerator') -File -Recurse |
        Where-Object { $_.Extension -in '.cpp', '.h', '.inl', '.vcxproj', '.props' }
    $inputs += Get-Item -LiteralPath $driverSrc
    $inputs += Get-Item -LiteralPath $PSCommandPath
    ($inputs | Sort-Object FullName -Unique | ForEach-Object {
        "$($_.FullName):$((Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash)"
    }) -join "`n"
}

function Get-MSBuild {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    if (!(Test-Path $vswhere)) { throw 'vswhere.exe not found; install Visual Studio with the x86 C++ toolchain.' }
    $vs = & $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
    if (!$vs) { throw 'Visual Studio with MSBuild was not found.' }
    return Join-Path $vs 'MSBuild/Current/Bin/MSBuild.exe'
}

function Build-Driver([bool]$force) {
    New-Item -ItemType Directory -Path $harness -Force | Out-Null
    $signature = "preview-msbuild-v2`n" + (Get-BuildSignature)
    if (!$force -and (Test-Path $exe) -and (Test-Path $cliExe) -and (Test-Path $signatureFile) -and
        [IO.File]::ReadAllText($signatureFile) -eq $signature) {
        Write-Output 'The generator and the preview harness are up to date.'
        return
    }
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $msbuild = Get-MSBuild
    Write-Output '--- MSBuild MapGeneratorCli (Release)'
    & $msbuild $cliProject /m /p:Configuration=Release /p:Platform=Win32 /v:minimal /nologo
    if ($LASTEXITCODE) { throw 'Release build of MapGeneratorCli failed.' }
    Write-Output '--- MSBuild PreviewHarness (QA)'
    & $msbuild $harnessProject /m /p:Configuration=QA /p:Platform=Win32 /v:minimal /nologo
    if ($LASTEXITCODE) { throw 'Preview harness build failed.' }
    [IO.File]::WriteAllText($signatureFile, $signature, [Text.UTF8Encoding]::new($false))
    Write-Output ("Preview tools built: {0:N2}s" -f $timer.Elapsed.TotalSeconds)
}

function Invoke-Preview([string[]]$arguments) {
    if (!$NoBuild) { Build-Driver $false }
    if (!(Test-Path -LiteralPath $exe)) { throw "Build the preview harness first: $exe" }
    Write-Output ("> PreviewHarness.exe " + ($arguments -join ' '))
    & $exe @arguments
    if ($LASTEXITCODE) { throw "PreviewHarness.exe failed with exit code $LASTEXITCODE" }
}

function Invoke-Render([string]$state, [string]$png, [string]$crop, [string]$title, [string]$mode) {
    if (!(Test-Path $renderer)) { throw "Renderer missing: $renderer" }
    if ($crop) {
        # Accept both "x,y,r" and the unquoted x,y,r PowerShell arrays.
        $crop = (($crop -split '[,\s]+') | Where-Object { $_ }) -join ','
    }
    $arguments = @($state, '--mode', $mode)
    if ($png) { $arguments += @('--png', $png) }
    if ($crop) { $arguments += @('--crop', $crop) }
    if ($title) { $arguments += @('--title', $title) }
    Write-Output ("> python preview_render.py " + ($arguments -join ' '))
    & python $renderer @arguments
    if ($LASTEXITCODE) { throw "preview_render.py failed with exit code $LASTEXITCODE" }
}

# ---- build only ------------------------------------------------------------
if ($Build -or $BuildOnly) {
    Build-Driver ($Force -or $BuildOnly)
    if ($BuildOnly -or (!$Seed -and !$Batch -and !$Render)) { return }
}

# ---- render only -----------------------------------------------------------
if ($Render) {
    $state = if (Test-Path -LiteralPath $Render) { (Resolve-Path -LiteralPath $Render).Path }
             else { Join-Path $harness (Join-Path 'out' $Render) }
    if (!(Test-Path -LiteralPath $state) -and (Test-Path -LiteralPath "$state.state")) { $state = "$state.state" }
    if (!(Test-Path -LiteralPath $state)) { throw "State file not found: $Render" }
    Invoke-Render $state $Png $Crop $Title $Mode
    return
}

# ---- build only ------------------------------------------------------------
if ($Build -and !$PSBoundParameters.ContainsKey('Seed') -and !$Batch -and !$Render) {
    Build-Driver ([bool]$Force)
    return
}

# ---- generate (single or batch) -------------------------------------------
$useBatch = [bool]$Batch
$useSingle = $PSBoundParameters.ContainsKey('Seed') -and !$useBatch
if (!$useBatch -and !$useSingle) { return }

$outDir = if ($Out) { $Out } else { Join-Path $harness 'out' }
$arguments = @('--out', $outDir)
if ($Stages) { $arguments += '--stages' }
if ($SaveMap) { $arguments += '--save-map' }
if ($useBatch) {
    $arguments += @('--batch', $Batch)
}
else {
    $arguments += @(
        '--seed', "$Seed", '--water', "$Water", '--cliffs', "$Cliffs",
        '--width', "$Width", '--height', "$Height", '--connectivity', "$Connectivity",
        '--land', $Land, '--theater', $Theater, '--roads', "$Roads", '--veg', "$Veg",
        '--ore', "$Ore", '--slopes', "$Slopes", '--highways', "$Highways", '--tech', "$Tech",
        '--players', "$Players", '--start-area', "$StartingArea"
    )
    if ($Label) { $arguments += @('--label', $Label) }
}
Invoke-Preview $arguments

if (!$NoRender) {
    $renderTimer = [Diagnostics.Stopwatch]::StartNew()
    if ($useBatch) {
        foreach ($state in (Get-ChildItem -LiteralPath $outDir -Filter '*.state' |
                            Where-Object { $_.BaseName -notmatch '-stage|-rejected$' })) {
            Invoke-Render $state.FullName $null $Crop $Title $Mode
        }
    }
    else {
        $labelValue = if ($Label) { $Label } else { "s$Seed-w$Water" }
        Invoke-Render (Join-Path $outDir "$labelValue.state") $Png $Crop $Title $Mode
    }
    Write-Output ("Render: {0:N2}s" -f $renderTimer.Elapsed.TotalSeconds)
}
