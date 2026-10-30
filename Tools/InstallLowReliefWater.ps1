param()
$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
& python MapGenerator/Tools/VerifyLowReliefWater.py --preflight
if ($LASTEXITCODE) { throw 'Delivery preflight failed; no installed file was changed.' }
$release = Join-Path $root 'Release'
$stage = Join-Path $release 'RMGLowReliefWaterVerified'
$backup = Join-Path $release ('RMGLowReliefWaterBackup-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
if (Test-Path -LiteralPath $backup) { throw 'The backup destination already exists.' }
$files = @('FA2sp.dll', 'FA2sp.pdb', 'FA2sp.UnitTest.dll', 'FA2sp.UnitTest.pdb')
$records = @()
foreach ($name in $files) {
    $current = Join-Path $release $name
    $verified = Join-Path $stage $name
    $records += [pscustomobject]@{
        file = $name
        before = (Get-FileHash -LiteralPath $current -Algorithm SHA256).Hash
        after = (Get-FileHash -LiteralPath $verified -Algorithm SHA256).Hash
    }
}
New-Item -ItemType Directory -Path $backup | Out-Null
$moved = @()
try {
    foreach ($item in $records) {
        $current = Join-Path $release $item.file
        $saved = Join-Path $backup $item.file
        $temporary = Join-Path $release ($item.file + '.rmg-verified')
        if (Test-Path -LiteralPath $temporary) { throw "Temporary destination already exists: $temporary" }
        Copy-Item -LiteralPath (Join-Path $stage $item.file) -Destination $temporary
        if ((Get-FileHash -LiteralPath $temporary -Algorithm SHA256).Hash -ne $item.after) {
            throw "Staged file changed during installation: $($item.file)"
        }
        # Renaming preserves an already loaded DLL until the editor restarts.
        Move-Item -LiteralPath $current -Destination $saved
        $moved += $item
        Move-Item -LiteralPath $temporary -Destination $current
        if ((Get-FileHash -LiteralPath $current -Algorithm SHA256).Hash -ne $item.after) {
            throw "Installed hash mismatch: $($item.file)"
        }
    }
} catch {
    foreach ($item in $moved) {
        $current = Join-Path $release $item.file
        if (Test-Path -LiteralPath $current) {
            Move-Item -LiteralPath $current -Destination (Join-Path $backup ('Failed-new-' + $item.file))
        }
        Move-Item -LiteralPath (Join-Path $backup $item.file) -Destination $current
    }
    throw
}
foreach ($item in $records) {
    if ((Get-FileHash -LiteralPath (Join-Path $backup $item.file) -Algorithm SHA256).Hash -ne $item.before) {
        throw "Backup hash mismatch: $($item.file)"
    }
}
$installation = [ordered]@{
    date = (Get-Date).ToString('o')
    backup = $backup
    stage = $stage
    requires_editor_restart = $true
    files = $records
}
$recordPath = Join-Path $root 'MapGenerator/Release/LowReliefLegacyWaterQA/installation.json'
[IO.File]::WriteAllText($recordPath, ($installation | ConvertTo-Json -Depth 5) + "`r`n", [Text.UTF8Encoding]::new($false))
& python MapGenerator/Tools/VerifyLowReliefWater.py
if ($LASTEXITCODE) { throw 'Installed files were preserved, but the final evidence check failed.' }
