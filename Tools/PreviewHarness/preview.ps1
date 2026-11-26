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
# Incremental behaviour: a hash of every MapGenerator/*.cpp/.h/.inl/.vcxproj,
# PreviewMaps.cpp and this script is stored in PreviewHarness/build.sha256. Any
# change (e.g. an edit to MapGen.h) triggers the MSBuild ClCompile + cl + link
# chain automatically, so the generate command above is always "rebuild+run".
# If PreviewMaps.exe is currently running (locked), the link step retries.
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
$harness = Join-Path $root 'MapGenerator/Release/PreviewHarness'
$exe = Join-Path $harness 'PreviewMaps.exe'
$objDir = Join-Path $harness 'obj'
$driverObj = Join-Path $harness 'PreviewMaps.obj'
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

function Build-Driver([bool]$force) {
    New-Item -ItemType Directory -Path $harness -Force | Out-Null
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $lock = $null
    while (!$lock) {
        try {
            $lock = [IO.File]::Open((Join-Path $harness 'build.lock'), 'OpenOrCreate', 'ReadWrite', 'None')
        } catch [IO.IOException] {
            if ($timer.Elapsed.TotalSeconds -gt 180) { throw 'Another preview build has not released its lock.' }
            Start-Sleep -Milliseconds 250
        }
    }
    try { Build-DriverUnderLock $force }
    finally { $lock.Dispose() }
}

function Build-DriverUnderLock([bool]$force) {
    $signature = "preview-native-o2-v1`n" + (Get-BuildSignature)
    if (!$force -and (Test-Path $exe) -and (Test-Path $signatureFile) -and
        [IO.File]::ReadAllText($signatureFile) -eq $signature) {
        Write-Output 'PreviewMaps.exe is up to date (generator sources unchanged).'
        return
    }
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    if (!(Test-Path $vswhere)) { throw 'vswhere.exe not found; install Visual Studio with the x86 C++ toolchain.' }
    $vs = & $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
    if (!$vs) { throw 'Visual Studio with MSBuild was not found.' }

    New-Item -ItemType Directory -Force -Path $objDir | Out-Null
    # Only the object files: ClCompile skips the GUI executable's link step.
    Write-Output '--- MSBuild ClCompile (generator objects)'
    & "$vs/MSBuild/Current/Bin/MSBuild.exe" (Join-Path $root 'MapGenerator/MapGenerator/MapGenerator.vcxproj') `
        /t:ClCompile /m /p:Configuration=Release /p:Platform=Win32 /p:WholeProgramOptimization=false `
        "/p:IntDir=$objDir/" /v:minimal /nologo
    if ($LASTEXITCODE) { throw 'Generator compilation failed.' }

    Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x86 -host_arch=x64' | Out-Null
    Push-Location $root
    try {
        Write-Output '--- cl PreviewMaps.cpp'
        & cl /nologo /c /EHsc /std:c++17 /utf-8 /MD /O2 /W4 /IMapGenerator/MapGenerator `
            $driverSrc "/Fo$driverObj"
        if ($LASTEXITCODE) { throw 'Preview driver compilation failed.' }
        $projectPath = Join-Path $root 'MapGenerator/MapGenerator/MapGenerator.vcxproj'
        $compileItems = Select-Xml -LiteralPath $projectPath -XPath '/msb:Project/msb:ItemGroup/msb:ClCompile[@Include]' -Namespace @{ msb = 'http://schemas.microsoft.com/developer/msbuild/2003' }
        $objects = @(foreach ($item in $compileItems) {
            $name = [IO.Path]::GetFileNameWithoutExtension($item.Node.GetAttribute('Include'))
            if ($name -ne 'WinMain') { Join-Path $objDir "$name.obj" }
        })
        if ($objects.Count -lt 10) { throw 'Generator objects are missing; run the MSBuild step again.' }
        Write-Output '--- link PreviewMaps.exe'
        $linked = $false
        for ($attempt = 1; $attempt -le 20 -and !$linked; ++$attempt) {
            & link /nologo /INCREMENTAL:NO /OPT:REF /OPT:ICF "/OUT:$exe" $driverObj @objects `
                gdiplus.lib ole32.lib user32.lib gdi32.lib
            if ($LASTEXITCODE -eq 0) { $linked = $true }
            else {
                # A running PreviewMaps.exe keeps the image locked: wait for it.
                Write-Output "link attempt $attempt failed (exe busy?), retrying in 3s..."
                Start-Sleep -Seconds 3
            }
        }
        if (!$linked) { throw 'Preview driver link failed (is PreviewMaps.exe still running?).' }
    }
    finally { Pop-Location }
    [IO.File]::WriteAllText($signatureFile, $signature, [Text.UTF8Encoding]::new($false))
    Write-Output ("Preview driver build: {0:N2}s" -f $timer.Elapsed.TotalSeconds)
}

function Invoke-Preview([string[]]$arguments) {
    if (!$NoBuild) { Build-Driver $false }
    if (!(Test-Path -LiteralPath $exe)) { throw "Build the preview driver first: $exe" }
    Write-Output ("> PreviewMaps.exe " + ($arguments -join ' '))
    & $exe @arguments
    if ($LASTEXITCODE) { throw "PreviewMaps.exe failed with exit code $LASTEXITCODE" }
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
