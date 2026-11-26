param([switch]$SkipBuild, [ValidateSet('x64', 'Win32')][string]$Platform = 'Win32')
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
if (-not $vs) { throw 'Visual Studio MSBuild not found' }
$solutionPlatform = if ($Platform -eq 'Win32') { 'x86' } else { 'x64' }
if (-not $SkipBuild) {
    # The generator is compiled by the CLI project; its QA configuration keeps
    # the development switches and the optimized objects the tests expect.
    & "$vs/MSBuild/Current/Bin/MSBuild.exe" "$root/MapGenerator/MapGeneratorCli.vcxproj" /m /p:Configuration=QA "/p:Platform=$solutionPlatform" /v:minimal /nologo
    if ($LASTEXITCODE) { throw "MapGenerator build failed (exit $LASTEXITCODE)" }
}
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
$arch = if ($Platform -eq 'Win32') { 'x86' } else { 'x64' }
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments "-arch=$arch -host_arch=x64" | Out-Null
$out = if ($Platform -eq 'Win32') { "$root/Release/Tests" } else { "$root/x64/Release/Tests" }
New-Item $out -ItemType Directory -Force | Out-Null
$intDir = "$root/MapGenerator/QA-cli/$Platform"
$objects = Get-ChildItem "$intDir/*.obj" | Where-Object { $_.BaseName -ne 'CliMain' } | ForEach-Object FullName
& cl /nologo /EHsc /std:c++17 /utf-8 /MD /W4 /DRMG_DIAGNOSTICS "/I$root/MapGenerator" "$PSScriptRoot/TerrainTests.cpp" "/Fo$out/TerrainTests.obj" "/Fe$out/TerrainTests.exe" @objects /link /LTCG gdiplus.lib ole32.lib user32.lib gdi32.lib
if ($LASTEXITCODE) { throw "Terrain test compilation failed (exit $LASTEXITCODE)" }
$iniDir = Get-ChildItem $root -Directory | Where-Object { Test-Path (Join-Path $_.FullName 'temperatmd.ini') } | Select-Object -First 1 -ExpandProperty FullName
if (-not $iniDir) { throw 'Theater INI directory not found' }
$rampDir = Join-Path (Split-Path $root -Parent) 'Release/Resources/HighPriority'
& "$out/TerrainTests.exe" ($iniDir + '/') $rampDir
$testExitCode = $LASTEXITCODE
if ($testExitCode) { throw "Terrain tests failed (exit $testExitCode)" }
exit 0
