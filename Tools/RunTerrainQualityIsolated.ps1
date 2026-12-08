param(
    [string]$Label = 'Validation-20261030',
    [ValidateRange(1, 8)][int]$Workers = 4,
    [ValidateRange(0, 63)][int[]]$LogicalCpus = @(),
    [string[]]$Case = @(),
    [switch]$PrepareOnly,
    [switch]$SkipBuild,
    [switch]$Greedy,
    [string]$TimingLogDirectory,
    [switch]$PlanOnly
)
$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$output = Join-Path $root "MapGenerator/Release/$Label/Isolated"
if ($Label -notmatch '^[A-Za-z0-9_-]+$') { throw 'Use a simple output label.' }
New-Item -ItemType Directory -Path $output -Force | Out-Null
Set-Location $root
$source = [IO.File]::ReadAllText((Join-Path $root 'MapGenerator/Tests/TerrainTests.cpp'))
$cases = @([regex]::Matches($source, 'run\(&TerrainTests::\w+,"([^"]+)"\)') | ForEach-Object { $_.Groups[1].Value })
if (!$cases.Count -or @($cases | Sort-Object -Unique).Count -ne $cases.Count) { throw 'Missing or duplicate registered terrain cases.' }
$selectedCases = @($Case -join ',' -split ',' | Where-Object { $_ })
if ($selectedCases.Count) {
    $unknownCases = @($selectedCases | Where-Object { $_ -notin $cases })
    if ($unknownCases.Count) { throw ('Unknown terrain cases: ' + ($unknownCases -join ', ')) }
    $cases = @($cases | Where-Object { $_ -in $selectedCases })
}
if ($LogicalCpus.Count) {
    if (@($LogicalCpus | Sort-Object -Unique).Count -ne $LogicalCpus.Count) { throw 'Each worker requires a distinct logical CPU.' }
    if (!$PSBoundParameters.ContainsKey('Workers')) { $Workers = $LogicalCpus.Count }
    if ($Workers -ne $LogicalCpus.Count -or $Workers -gt 8) { throw 'Provide one logical CPU for each of up to eight workers.' }
}
$Workers = [Math]::Min($Workers,$cases.Count)
$explicitDispatch = $Greedy -or $selectedCases.Count -gt 0
$workerPlans = @(foreach ($index in 0..($Workers - 1)) {
    [pscustomobject]@{ Index = $index; LogicalCpu = $(if ($LogicalCpus.Count) { $LogicalCpus[$index] }); EstimatedMilliseconds = [long]0; Cases = [Collections.Generic.List[string]]::new() }
})
$historyFiles = @()
$defaultWeight = [long]0
if ($Greedy) {
    if (!$TimingLogDirectory) { $TimingLogDirectory = Join-Path $root 'MapGenerator/Release/Validation-20261030/Isolated' }
    $TimingLogDirectory = [IO.Path]::GetFullPath($TimingLogDirectory)
    $historyFiles = @(Get-ChildItem -LiteralPath $TimingLogDirectory -Filter 'worker-*.log' -File)
    if (!$historyFiles.Count) { throw "No completed case timings found in $TimingLogDirectory" }
    $weights = @{}
    foreach ($file in $historyFiles) {
        foreach ($match in [regex]::Matches([IO.File]::ReadAllText($file.FullName), '(?m)^CASE END (\S+) ms=(\d+)')) {
            $name = $match.Groups[1].Value
            $duration = [long]$match.Groups[2].Value
            if (!$weights.ContainsKey($name) -or $duration -gt $weights[$name]) { $weights[$name] = $duration }
        }
    }
    if (!$weights.Count) { throw 'Timing logs do not contain completed terrain cases.' }
    $sortedWeights = @($weights.Values | Sort-Object)
    $defaultWeight = [long]$sortedWeights[[int][Math]::Floor($sortedWeights.Count / 2)]
    $weightedCases = @(for ($index = 0; $index -lt $cases.Count; ++$index) {
        $name = $cases[$index]
        $weight = if ($weights.ContainsKey($name)) { [long]$weights[$name] } else { $defaultWeight }
        [pscustomobject]@{ Name = $name; Index = $index; Milliseconds = $weight }
    })
    foreach ($weightedCase in ($weightedCases | Sort-Object @{ Expression = 'Milliseconds'; Descending = $true }, Index)) {
        $plan = $workerPlans | Sort-Object EstimatedMilliseconds, Index | Select-Object -First 1
        $plan.Cases.Add($weightedCase.Name)
        $plan.EstimatedMilliseconds += $weightedCase.Milliseconds
    }
} else {
    if ($TimingLogDirectory) { throw 'Use -TimingLogDirectory together with -Greedy.' }
    for ($index = 0; $index -lt $cases.Count; ++$index) { $workerPlans[$index % $Workers].Cases.Add($cases[$index]) }
}
$planned = @($workerPlans | ForEach-Object { $_.Cases })
if ($planned.Count -ne $cases.Count -or @($planned | Sort-Object -Unique).Count -ne $cases.Count -or @($planned | Where-Object { $_ -notin $cases }).Count) { throw 'The dispatch plan does not cover every registered case exactly once.' }
foreach ($plan in $workerPlans) {
    if ($explicitDispatch -and [Text.Encoding]::ASCII.GetByteCount(($plan.Cases -join ',')) -ge 8192) { throw 'The selected case list exceeds the native driver filter limit.' }
}
$dispatch = @{ mode = $(if ($Greedy) { 'greedy-history' } elseif ($explicitDispatch) { 'selected-round-robin' } else { 'native-round-robin' }); registered_cases = $cases.Count; history_logs = @($historyFiles | ForEach-Object FullName); default_unknown_case_weight_ms = $defaultWeight; workers = $workerPlans }
[IO.File]::WriteAllText((Join-Path $output 'dispatch-plan.json'), ($dispatch | ConvertTo-Json -Depth 6), [Text.UTF8Encoding]::new($false))
if ($PlanOnly) {
    Write-Output "Validated dispatch plan: $($cases.Count) cases exactly once; mode=$($dispatch.mode)."
    $workerPlans | Select-Object Index, EstimatedMilliseconds, @{ Name = 'CaseCount'; Expression = { $_.Cases.Count } }
    exit 0
}
$allSource = $source + ((Get-ChildItem (Join-Path $root 'MapGenerator/Tests') -Filter '*.inl' -File | ForEach-Object { [IO.File]::ReadAllText($_.FullName) }) -join "`n")
$directories = @('TerrainGeometryQA', 'RampLatencyFeedback', 'RampJoinFeedback', 'CliffHeightFeedback')
$directories += @([regex]::Matches($allSource, '"MapGenerator/Release/([^/"\\]+)') | ForEach-Object { $_.Groups[1].Value })
$directories += @([regex]::Matches($allSource, '"MapGenerator"\s*/\s*"Release"\s*/\s*"([^"/]+)"') | ForEach-Object { $_.Groups[1].Value })
$fixtureRoot = Join-Path $root 'MapGenerator/Tests/Fixtures'
$fixtures = @(Get-ChildItem -LiteralPath $fixtureRoot -File -Recurse)
$fixtureHashes = @{}
foreach ($file in $fixtures) { $fixtureHashes[$file.FullName.Substring($fixtureRoot.Length + 1)] = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash }
function Link-Resource([string]$Path, [string]$Target, [bool]$Directory) {
    if (Test-Path -LiteralPath $Path) {
        $item = Get-Item -LiteralPath $Path
        if (!$item.LinkType) { throw "Expected an existing resource link: $Path" }
        return
    }
    New-Item -ItemType Directory -Path ([IO.Path]::GetDirectoryName($Path)) -Force | Out-Null
    if ($Directory) { New-Item -ItemType Junction -Path $Path -Target $Target | Out-Null }
    else { New-Item -ItemType HardLink -Path $Path -Target $Target | Out-Null }
}
$workspaces = @()
foreach ($index in 0..($Workers - 1)) {
    $workspace = Join-Path $output "worker-$index"
    $workspaces += $workspace
    New-Item -ItemType Directory -Path "$workspace/MapGenerator/Release", "$workspace/MapGenerator/Tests/Fixtures", "$workspace/Release" -Force | Out-Null
    Link-Resource "$workspace/Release/Resources" "$root/Release/Resources" $true
    Link-Resource "$workspace/Release/MapGenerator-master" "$root/Release/MapGenerator-master" $true
    Link-Resource "$workspace/Release/ConnectedTileDrawer.ini" "$root/Release/ConnectedTileDrawer.ini" $false
    Link-Resource "$workspace/Release/fa2extra.mix" "$root/Release/fa2extra.mix" $false
    foreach ($directory in ($directories | Sort-Object -Unique)) {
        New-Item -ItemType Directory -Path "$workspace/MapGenerator/Release/$directory" -Force | Out-Null
    }
    foreach ($file in $fixtures) {
        $relative = $file.FullName.Substring($fixtureRoot.Length + 1)
        $target = Join-Path "$workspace/MapGenerator/Tests/Fixtures" $relative
        if (Test-Path -LiteralPath $target) {
            if ((Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash -ne $fixtureHashes[$relative]) {
                throw "Existing isolated fixture differs; preserve it and choose a new label: $target"
            }
        } else {
            New-Item -ItemType Directory -Path ([IO.Path]::GetDirectoryName($target)) -Force | Out-Null
            [IO.File]::Copy($file.FullName, $target, $false)
        }
    }
}
[IO.File]::WriteAllText((Join-Path $output 'fixture-inputs.json'), ($fixtureHashes | ConvertTo-Json -Depth 4), [Text.UTF8Encoding]::new($false))
Write-Output "Prepared $Workers isolated workspaces for $($cases.Count) cases; fixtures and generated outputs have separate paths."
if ($PrepareOnly) { exit 0 }
if (!$SkipBuild) {
    & (Join-Path $PSScriptRoot 'RunTerrainQuality.ps1') -BuildOnly
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}
$driver = Join-Path $root 'MapGenerator/Release/TerrainQuality/TerrainQuality.exe'
$iniDir = Get-ChildItem (Join-Path $root 'MapGenerator') -Directory | Where-Object { Test-Path (Join-Path $_.FullName 'temperatmd.ini') } | Select-Object -First 1 -ExpandProperty FullName
if (!$iniDir -or !(Test-Path -LiteralPath $driver)) { throw 'Build the terrain driver and provide real game INI fixtures first.' }
$manifest = @{ driver_sha256 = (Get-FileHash -LiteralPath $driver -Algorithm SHA256).Hash; registered_cases = $cases; workers = $Workers; dispatch_mode = $dispatch.mode; source_signature = [IO.File]::ReadAllText((Join-Path $root 'MapGenerator/Release/TerrainQuality/sources.sha256')) }
[IO.File]::WriteAllText((Join-Path $output 'execution-manifest.json'), ($manifest | ConvertTo-Json -Depth 4), [Text.UTF8Encoding]::new($false))
$savedRmg = @{}
Get-ChildItem Env:RMG_* -ErrorAction SilentlyContinue | ForEach-Object { $savedRmg[$_.Name] = $_.Value; Remove-Item "Env:$($_.Name)" }
$jobs = @()
$timer = [Diagnostics.Stopwatch]::StartNew()
$controller = [Diagnostics.Process]::GetCurrentProcess()
$controllerAffinity = $controller.ProcessorAffinity
try {
    $env:RMG_QA_VERIFY_CONNECTIONS = '1'
    foreach ($index in 0..($Workers - 1)) {
        $workspace = $workspaces[$index]
        $localDriver = Join-Path $workspace 'TerrainQuality.exe'
        Copy-Item -LiteralPath $driver -Destination $localDriver
        if ($explicitDispatch) {
            $env:RMG_TEST_SHARD = ''
            $env:RMG_TEST_CASE = $workerPlans[$index].Cases -join ','
        } else {
            $env:RMG_TEST_CASE = ''
            $env:RMG_TEST_SHARD = "$index/$Workers"
        }
        $log = Join-Path $output "worker-$index.log"
        $errors = Join-Path $output "worker-$index.err"
        try {
            # Set the controller's affinity briefly, so each child begins
            # on its own CPU and keeps that affinity for the entire test.
            if ($LogicalCpus.Count) { $controller.ProcessorAffinity = [IntPtr]::new(([long]1 -shl $LogicalCpus[$index])) }
            $process = Start-Process -FilePath $localDriver -ArgumentList @(('"' + $iniDir + '/"'), ('"' + $workspace + '/Release/Resources/HighPriority"')) -WorkingDirectory $workspace -WindowStyle Hidden -PassThru -RedirectStandardOutput $log -RedirectStandardError $errors
        } finally {
            if ($LogicalCpus.Count) { $controller.ProcessorAffinity = $controllerAffinity }
        }
        $jobs += [pscustomobject]@{ Process = $process; Log = $log; Errors = $errors; Index = $index; Reported = $false }
    }
    while (@($jobs | Where-Object { !$_.Process.HasExited }).Count) {
        foreach ($job in $jobs) {
            if ($job.Process.HasExited -and !$job.Reported) {
                $job.Reported = $true
                Write-Output "Isolated worker $($job.Index)/$Workers completed."
            }
        }
        Start-Sleep -Milliseconds 250
    }
    $executed = @()
    $testExit = 0
    foreach ($job in $jobs) {
        $job.Process.WaitForExit()
        $text = [IO.File]::ReadAllText($job.Log)
        $executed += @([regex]::Matches($text, '(?m)^CASE END (\S+) ms=') | ForEach-Object { $_.Groups[1].Value })
        Write-Output "Worker $($job.Index) exit=$($job.Process.ExitCode)"
        Get-Content -LiteralPath $job.Log -Tail 3
        if ($job.Process.ExitCode -ne 0) {
            $testExit = 1
            Select-String -LiteralPath $job.Log -Pattern '^FAIL|Unknown terrain case'
            Get-Content -LiteralPath $job.Errors
        }
    }
    $missing = @($cases | Where-Object { $_ -notin $executed })
    $duplicates = @($executed | Group-Object | Where-Object Count -ne 1 | ForEach-Object Name)
    $unknown = @($executed | Where-Object { $_ -notin $cases })
    if ($missing.Count -or $duplicates.Count -or $unknown.Count) { $testExit = 1 }
    $newFixtures = @()
    foreach ($workspace in $workspaces) {
        $localFixtures = Join-Path $workspace 'MapGenerator/Tests/Fixtures'
        foreach ($file in (Get-ChildItem -LiteralPath $localFixtures -File -Recurse)) {
            $relative = $file.FullName.Substring($localFixtures.Length + 1)
            if (!$fixtureHashes.ContainsKey($relative)) { $newFixtures += $file.FullName }
            elseif ((Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash -ne $fixtureHashes[$relative]) {
                Write-Output "FAIL: immutable fixture changed in isolated run: $($file.FullName)"
                $testExit = 1
            }
        }
    }
    $summary = @{ exit = $testExit; expected_cases = $cases.Count; executed_cases = $executed.Count; missing = $missing; duplicates = $duplicates; unknown = $unknown; new_failure_fixtures = $newFixtures; elapsed_seconds = $timer.Elapsed.TotalSeconds }
    [IO.File]::WriteAllText((Join-Path $output 'summary.json'), ($summary | ConvertTo-Json -Depth 4), [Text.UTF8Encoding]::new($false))
    Write-Output ("Isolated terrain QA: {0}/{1} cases; {2:N2}s; exit={3}" -f $executed.Count, $cases.Count, $timer.Elapsed.TotalSeconds, $testExit)
} finally {
    $controller.Dispose()
    Get-ChildItem Env:RMG_* -ErrorAction SilentlyContinue | ForEach-Object { Remove-Item "Env:$($_.Name)" }
    foreach ($name in $savedRmg.Keys) { Set-Item "Env:$name" $savedRmg[$name] }
}
exit $testExit
