param(
    [string]$EvidenceDirectory='TrailsContourOreQA',
    [string]$Verifier='VerifyTrailsDelivery.py',
    [string]$StageDirectory='RMGTrailsContourOreVerified',
    [string]$BackupPrefix='RMGTrailsContourOreBackup-'
)
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
& python (Join-Path $PSScriptRoot $Verifier) --preflight
if($LASTEXITCODE){throw 'Final verification failed. Installed editor files were not changed.'}
$release=Join-Path $root 'Release'
$stage=Join-Path $release $StageDirectory
$backup=Join-Path $release ($BackupPrefix+(Get-Date -Format 'yyyyMMdd-HHmmss'))
if(Test-Path -LiteralPath $backup){throw 'Backup directory already exists.'}
$records=@()
foreach($name in @('FA2sp.dll','FA2sp.pdb','FA2sp.UnitTest.dll','FA2sp.UnitTest.pdb')){
    $records+=[pscustomobject]@{file=$name;before=(Get-FileHash -LiteralPath (Join-Path $release $name) -Algorithm SHA256).Hash;after=(Get-FileHash -LiteralPath (Join-Path $stage $name) -Algorithm SHA256).Hash}
}
New-Item -ItemType Directory -Path $backup | Out-Null
$moved=@()
try{
    foreach($item in $records){
        $current=Join-Path $release $item.file
        $temporary=Join-Path $release ($item.file+'.trails-verified')
        if(Test-Path -LiteralPath $temporary){throw "Temporary file already exists: $temporary"}
        Copy-Item -LiteralPath (Join-Path $stage $item.file) -Destination $temporary
        if((Get-FileHash -LiteralPath $temporary -Algorithm SHA256).Hash -ne $item.after){throw 'Staged hash mismatch.'}
        Move-Item -LiteralPath $current -Destination (Join-Path $backup $item.file)
        $moved+=$item
        Move-Item -LiteralPath $temporary -Destination $current
        if((Get-FileHash -LiteralPath $current -Algorithm SHA256).Hash -ne $item.after){throw 'Installed hash mismatch.'}
    }
}catch{
    foreach($item in $moved){
        $current=Join-Path $release $item.file
        if(Test-Path -LiteralPath $current){Move-Item -LiteralPath $current -Destination (Join-Path $backup ('Failed-new-'+$item.file))}
        Move-Item -LiteralPath (Join-Path $backup $item.file) -Destination $current
    }
    throw
}
foreach($item in $records){
    if((Get-FileHash -LiteralPath (Join-Path $backup $item.file) -Algorithm SHA256).Hash -ne $item.before){throw 'Backup hash mismatch.'}
}
$record=[ordered]@{date=(Get-Date).ToString('o');backup=$backup;stage=$stage;requires_editor_restart=$true;files=$records}
$output=Join-Path $root ('MapGenerator/Release/'+$EvidenceDirectory+'/installation.json')
[IO.File]::WriteAllText($output,($record|ConvertTo-Json -Depth 5)+"`r`n",[Text.UTF8Encoding]::new($false))
& python (Join-Path $PSScriptRoot $Verifier)
if($LASTEXITCODE){throw 'Installed files were retained, but evidence verification failed.'}
