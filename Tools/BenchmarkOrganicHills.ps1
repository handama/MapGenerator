param()
$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
$out = Join-Path $root 'MapGenerator/Release/OrganicHillsQA'
$legacy = Join-Path $out 'LegacyHills.exe'
$current = Join-Path $root 'MapGenerator/Release/TerrainQuality/TerrainQuality.exe'
if (!(Test-Path $legacy) -or !(Test-Path $current)) {
    throw 'Build and preserve both hill drivers before benchmarking.'
}
$otherWork = Get-CimInstance Win32_Process | Where-Object {
    $_.Name -in @('TerrainQuality.exe', 'LegacyHills.exe', 'cl.exe', 'link.exe') -or
    ($_.Name -eq 'MSBuild.exe' -and $_.CommandLine -notmatch '/nodemode:')
}
if ($otherWork) {
    throw 'Finish the other terrain tests/builds before the isolated benchmark.'
}
$iniDir = Get-ChildItem MapGenerator -Directory | Where-Object {
    Test-Path (Join-Path $_.FullName 'temperatmd.ini')
} | Select-Object -First 1 -ExpandProperty FullName
$frozen = @{}
Get-ChildItem (Join-Path $root 'MapGenerator/Tests/Fixtures/OrganicHills/*.bin'),
    (Join-Path $out '*-input.txt'), (Join-Path $out '*-before.txt') | ForEach-Object {
    $frozen[$_.FullName] = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash
}
$variables = @('RMG_TEST_CASE', 'RMG_TEST_SHARD', 'RMG_HILLS_BASELINE', 'RMG_DIAG', 'RMG_QA_VERIFY_CONNECTIONS')
$previous = @{}
foreach ($key in $variables) { $previous[$key] = [Environment]::GetEnvironmentVariable($key, 'Process') }
try {
    $env:RMG_TEST_CASE = 'organic-hills'
    Remove-Item Env:RMG_TEST_SHARD, Env:RMG_DIAG, Env:RMG_QA_VERIFY_CONNECTIONS -ErrorAction SilentlyContinue
    $env:RMG_HILLS_BASELINE = '1'
    & $legacy ($iniDir + '/') "$root/Release/Resources/HighPriority" *> (Join-Path $out 'Performance-before.log')
    if ($LASTEXITCODE) { throw 'The preserved baseline driver failed.' }
    Remove-Item Env:RMG_HILLS_BASELINE -ErrorAction SilentlyContinue
    & $current ($iniDir + '/') "$root/Release/Resources/HighPriority" *> (Join-Path $out 'Performance-after.log')
    if ($LASTEXITCODE) { throw 'The final hill driver failed.' }
} finally {
    foreach ($key in $variables) { [Environment]::SetEnvironmentVariable($key, $previous[$key], 'Process') }
}
foreach ($path in $frozen.Keys) {
    if ((Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash -ne $frozen[$path]) {
        throw "Benchmark changed the original input or reference terrain: $path"
    }
}
$records = @(Get-ChildItem (Join-Path $out '*-before-metrics.json') | Sort-Object Name | ForEach-Object {
    $before = Get-Content -LiteralPath $_.FullName -Raw | ConvertFrom-Json
    $afterPath = $_.FullName.Replace('-before-metrics.json', '-after-metrics.json')
    $after = Get-Content -LiteralPath $afterPath -Raw | ConvertFrom-Json
    [pscustomobject]@{
        sample = $_.Name.Replace('-before-metrics.json', '')
        before_median_ms = $before.median_ms
        after_median_ms = $after.median_ms
        ratio = [math]::Round($after.median_ms / [double]$before.median_ms, 4)
        hard_errors = $after.hard_errors
    }
})
$beforeTotal = ($records | Measure-Object before_median_ms -Sum).Sum
$afterTotal = ($records | Measure-Object after_median_ms -Sum).Sum
$passed = @($records | Where-Object { $_.ratio -gt 1.2 -or $_.hard_errors -ne 0 }).Count -eq 0
$summary = [ordered]@{
    method = 'Same immutable input; single process; median of three hill-stage runs; no proof/IO timed.'
    passed = $passed
    before_total_ms = $beforeTotal
    after_total_ms = $afterTotal
    aggregate_ratio = [math]::Round($afterTotal / [double]$beforeTotal, 4)
    legacy_exe_sha256 = (Get-FileHash -LiteralPath $legacy -Algorithm SHA256).Hash
    candidate_exe_sha256 = (Get-FileHash -LiteralPath $current -Algorithm SHA256).Hash
    records = $records
}
[IO.File]::WriteAllText((Join-Path $out 'performance.json'), ($summary | ConvertTo-Json -Depth 5) + "`r`n", [Text.UTF8Encoding]::new($false))
$records | Format-Table
Write-Output "Hill-stage total median: $beforeTotal -> $afterTotal ms; ratio=$($summary.aggregate_ratio); passed=$passed"
if (!$passed) { exit 1 }
