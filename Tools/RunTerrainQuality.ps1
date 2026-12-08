param(
    [string[]]$Case = @(),
    [ValidateRange(-1, 3)][int]$Shard = -1,
    [string]$State,
    [switch]$Explore,
    [switch]$Build,
    [switch]$BuildOnly,
    [switch]$Quick,
    [switch]$Parallel,
    [ValidateRange(-1, 63)][int]$LogicalCpu = -1,
    [switch]$SkipProof
)
$ErrorActionPreference = 'Stop'
$Case = $Case -join ','
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
$out = Join-Path $root 'MapGenerator/Release/TerrainQuality'
New-Item -ItemType Directory -Path $out -Force | Out-Null
$sourcePath = Join-Path $root 'MapGenerator/Tests/TerrainTests.cpp'
$source = [IO.File]::ReadAllText($sourcePath)
$source += (Get-ChildItem MapGenerator/Tests -Filter '*.inl' -File -Recurse | ForEach-Object { [IO.File]::ReadAllText($_.FullName) }) -join "`n"
$directories = @('TerrainGeometryQA', 'RampLatencyFeedback', 'RampJoinFeedback', 'CliffHeightFeedback')
$directories += @([regex]::Matches($source, '"MapGenerator/Release/([^/"\\]+)') | ForEach-Object { $_.Groups[1].Value })
$directories += @([regex]::Matches($source, '"MapGenerator"\s*/\s*"Release"\s*/\s*"([^"/]+)"') | ForEach-Object { $_.Groups[1].Value })
foreach ($directory in ($directories | Sort-Object -Unique)) {
    New-Item -ItemType Directory -Path (Join-Path $root "MapGenerator/Release/$directory") -Force | Out-Null
}
$projectPath = Join-Path $root 'MapGenerator/MapGenerator/PreviewHarness.vcxproj'
$generatorInputs = @(Get-ChildItem MapGenerator/MapGenerator -File |
    Where-Object { $_.Name -like 'MapGen*' -and $_.Extension -in '.cpp', '.h', '.inl' })
$generatorInputs += Get-Item $projectPath, MapGenerator/MapGenerator/pch.h, MapGenerator/MapGenerator/pch.cpp, MapGenerator/MapGenerator/PropertySheet.props
$testInputs = @((Get-Item $sourcePath)) + @($generatorInputs | Where-Object { $_.Extension -eq '.h' })
$testInputs += Get-ChildItem MapGenerator/Tests -File -Recurse | Where-Object { $_.Extension -in '.inl', '.h' }
function Get-SourceSignature($Files) {
    ($Files | Sort-Object FullName -Unique | ForEach-Object { "$($_.FullName):$((Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash)" }) -join "`n"
}
$testSignature = "native-o2-v1`n" + (Get-SourceSignature $testInputs)
$inputs = $testInputs + @((Get-Item $PSCommandPath)) + $generatorInputs
$signature = Get-SourceSignature $inputs
$signaturePath = Join-Path $out 'sources.sha256'
$testSignaturePath = Join-Path $out 'tests.sha256'
$driver = Join-Path $out 'TerrainQuality.exe'
$testObject = Join-Path $out 'TerrainQuality.obj'
$buildLock = $null
$lockTimer = [Diagnostics.Stopwatch]::StartNew()
while (!$buildLock) {
    try { $buildLock = [IO.File]::Open((Join-Path $out 'build.lock'), [IO.FileMode]::OpenOrCreate, [IO.FileAccess]::Write, [IO.FileShare]::None) }
    catch [IO.IOException] {
        if ($lockTimer.Elapsed.TotalSeconds -gt 180) { throw 'Another terrain QA build has not released its lock.' }
        Start-Sleep -Milliseconds 250
    }
}
try {
if ($Build -or !(Test-Path $driver) -or !(Test-Path $signaturePath) -or [IO.File]::ReadAllText($signaturePath) -ne $signature) {
    $buildTimer = [Diagnostics.Stopwatch]::StartNew()
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    $vs = & $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
    if (!$vs) { throw 'Visual Studio 2022 with the x86 C++ toolchain is required.' }
    # Keep optimized QA objects separate from the release application's /GL
    # objects. Ordinary native objects link in seconds without whole-program
    # code generation. The harness has its own intermediates and needs no link step.
    $objectDir = Join-Path $out 'preview-harness-obj/'
    & "$vs/MSBuild/Current/Bin/MSBuild.exe" $projectPath /t:ClCompile /m /p:Configuration=QA /p:Platform=Win32 /p:WholeProgramOptimization=false "/p:IntDir=$objectDir" /v:minimal /nologo
    if ($LASTEXITCODE) { throw 'Generator compilation failed.' }
    Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x86 -host_arch=x64' | Out-Null
    # Incremental builds can leave objects for sources removed from the project.
    $compileItems = Select-Xml -LiteralPath $projectPath -XPath '/msb:Project/msb:ItemGroup/msb:ClCompile[@Include]' -Namespace @{ msb = 'http://schemas.microsoft.com/developer/msbuild/2003' }
    $objects = @(foreach ($item in $compileItems) {
        $name = [IO.Path]::GetFileNameWithoutExtension($item.Node.GetAttribute('Include'))
        if ($name -ne 'PreviewMaps') { Join-Path $objectDir "$name.obj" }
    })
    if ($Build -or !(Test-Path $testObject) -or !(Test-Path $testSignaturePath) -or [IO.File]::ReadAllText($testSignaturePath) -ne $testSignature) {
        & cl /nologo /c /EHsc /std:c++17 /utf-8 /MD /O2 /W4 /DRMG_DIAGNOSTICS /IMapGenerator/MapGenerator $sourcePath "/Fo$testObject"
        if ($LASTEXITCODE) { throw 'Terrain test compilation failed.' }
        [IO.File]::WriteAllText($testSignaturePath, $testSignature, [Text.UTF8Encoding]::new($false))
    } else { Write-Output 'Reusing compiled terrain tests (only generator implementation changed).' }
    & link /nologo /INCREMENTAL:NO /OPT:REF /OPT:ICF "/OUT:$driver" $testObject @objects gdiplus.lib ole32.lib user32.lib gdi32.lib
    if ($LASTEXITCODE) { throw 'Terrain test linking failed.' }
    [IO.File]::WriteAllText($signaturePath, $signature, [Text.UTF8Encoding]::new($false))
    Write-Output ("Terrain QA build: {0:N2}s" -f $buildTimer.Elapsed.TotalSeconds)
}
} finally { $buildLock.Dispose() }
if ($BuildOnly) { exit 0 }
if ($Quick) {
    if ($Case -or $State -or $Explore -or $Shard -ge 0) { throw 'Use -Quick by itself, or -Case with comma-separated case names.' }
    $Case = 'WaterCliffReference,WaterCliffIslands,WaterCliffWoodBridges,WaterCliffWoodSpan,WaterCliffNaturalCoast,WaterCliffHighWater,WaterCliffSeaCoastReplay,WaterCliffSeaLayouts,WaterCliffZeroConnectivity,WaterCliffFrozenCoast'
}
if ($Parallel -and ($Case -or $State -or $Explore -or $Shard -ge 0 -or $LogicalCpu -ge 0)) { throw 'Use -Parallel by itself to run every registered case in four processes.' }
Remove-Item Env:RMG_LATENCY_CAPTURE, Env:RMG_LATENCY_BENCHMARK, Env:RMG_HEIGHT_CAPTURE, Env:RMG_HEIGHT_CAPTURE_REFINEMENT, Env:RMG_GEOMETRY_CAPTURE, Env:RMG_TOPOLOGY_CAPTURE, Env:RMG_WATERFALL_BASELINE, Env:RMG_REPLAY_WITHOUT_LOCKS, Env:RMG_PROFILE_CONNECTIONS -ErrorAction SilentlyContinue
$env:RMG_DIAG = ''
$env:RMG_QA_VERIFY_CONNECTIONS = if ($SkipProof) { '' } else { '1' }
if ($SkipProof) { Remove-Item Env:RMG_QA_VERIFY_CONNECTIONS -ErrorAction SilentlyContinue }
$env:RMG_TEST_CASE = $Case
$env:RMG_TEST_SHARD = if ($Shard -ge 0) { "$Shard/4" } else { '' }
if ($Explore) {
    if ($Case -or $State -or $Shard -ge 0) { throw 'Use -Explore by itself to run the next exploration batch.' }
    $explorationPath = Join-Path $out 'exploration.json'
    $exploration = if (Test-Path $explorationPath) { Get-Content -LiteralPath $explorationPath -Raw | ConvertFrom-Json } else { [pscustomobject]@{ next_batch = 4; pending_batch = $null; last_passed_batch = $null } }
    $batch = if ($null -ne $exploration.pending_batch) { [int]$exploration.pending_batch } else { [int]$exploration.next_batch }
    $exploration.pending_batch = $batch
    [IO.File]::WriteAllText($explorationPath, ($exploration | ConvertTo-Json) + "`r`n", [Text.UTF8Encoding]::new($false))
    $env:RMG_TEST_CASE = "autonomous-sweep-$batch"
    Write-Output "Exploration batch $batch is fixed until it passes; failed original layouts are retained in Tests/Fixtures/AutonomousTerrainQA."
}
if ($State) {
    $env:RMG_REPLAY_STATE = (Resolve-Path -LiteralPath $State).Path
    $env:RMG_TEST_CASE = 'replay-state'
}
$iniDir = Get-ChildItem MapGenerator -Directory | Where-Object { Test-Path (Join-Path $_.FullName 'temperatmd.ini') } | Select-Object -First 1 -ExpandProperty FullName
if (!$iniDir) { throw 'The local game INI fixtures are missing.' }
$testTimer = [Diagnostics.Stopwatch]::StartNew()
if ($Parallel) {
    $jobs = @()
    try {
        foreach ($index in 0..3) {
            $env:RMG_TEST_SHARD = "$index/4"
            $log = Join-Path $out "shard-$index.log"
            $errors = Join-Path $out "shard-$index.err"
            $process = Start-Process -FilePath $driver -ArgumentList @(('"' + $iniDir + '/"'), ('"' + $root + '/Release/Resources/HighPriority"')) -WorkingDirectory $root -WindowStyle Hidden -PassThru -RedirectStandardOutput $log -RedirectStandardError $errors
            $jobs += [pscustomobject]@{ Process = $process; Log = $log; Errors = $errors; Index = $index; Reported = $false }
        }
        while (@($jobs | Where-Object { !$_.Process.HasExited }).Count) {
            foreach ($job in $jobs) {
                if ($job.Process.HasExited -and !$job.Reported) {
                    $job.Reported = $true
                    Write-Output "Terrain shard $($job.Index)/4 completed: $($job.Log)"
                }
            }
            Start-Sleep -Milliseconds 250
        }
        $testExit = 0
        foreach ($job in $jobs) {
            $job.Process.WaitForExit()
            Write-Output "Shard $($job.Index)/4 exit=$($job.Process.ExitCode)"
            Get-Content -LiteralPath $job.Log -Tail 3
            if ($job.Process.ExitCode -ne 0) {
                $testExit = 1
                Select-String -LiteralPath $job.Log -Pattern '^FAIL|Unknown terrain case'
                Get-Content -LiteralPath $job.Errors
            }
        }
    } finally { $env:RMG_TEST_SHARD = '' }
} else {
    $testController = [Diagnostics.Process]::GetCurrentProcess()
    $originalAffinity = $testController.ProcessorAffinity
    if ($LogicalCpu -ge 0) {
        # The test executable inherits affinity from this controller at launch.
        $testController.ProcessorAffinity = [IntPtr]::new(([long]1 -shl $LogicalCpu))
        Write-Output "Terrain QA logical CPU: $LogicalCpu"
    }
    try {
        & $driver ($iniDir + '/') "$root/Release/Resources/HighPriority"
        $testExit = $LASTEXITCODE
    } finally {
        if ($LogicalCpu -ge 0) { $testController.ProcessorAffinity = $originalAffinity }
        $testController.Dispose()
    }
}
Write-Output ("Terrain QA run: {0:N2}s" -f $testTimer.Elapsed.TotalSeconds)
if ($Explore -and $testExit -eq 0) {
    $exploration.next_batch = $batch + 1
    $exploration.last_passed_batch = $batch
    $exploration.pending_batch = $null
    [IO.File]::WriteAllText($explorationPath, ($exploration | ConvertTo-Json) + "`r`n", [Text.UTF8Encoding]::new($false))
}
exit $testExit
