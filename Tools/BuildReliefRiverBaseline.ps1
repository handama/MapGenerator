param([string]$OutputRoot='MapGenerator/Release/ReliefRiverQA')
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
$out=Join-Path $root $OutputRoot
$source=Join-Path $out 'LegacySource'
New-Item -ItemType Directory -Path $source -Force | Out-Null
# Keep the current class ABI while compiling the preserved implementations.
$env:RMG_BASELINE_OUTPUT=$out
@'
from pathlib import Path
import os
root=Path.cwd();out=Path(os.environ['RMG_BASELINE_OUTPUT']);source=out/'LegacySource'
original=root/'MapGenerator/Release/ReliefRiverQA/BeforeSource/MapGenerator/MapGenerator'
for name in ['MapGen','MapGenOrganicHills','MapGenRiver','MapGenTerrainShape']:
    raw=(original/f'{name}.cpp').read_bytes()
    try:text=raw.decode('utf-8')
    except UnicodeDecodeError:text=raw.decode('gb18030')
    if name=='MapGenTerrainShape':text=text.replace('MapGenContours::','LegacyMapGenContours::')
    if name=='MapGen':text=text.replace('++rivers;', '++rivers; ++plannedRiverPaths_;').replace('++lakes;', '++lakes; ++plannedLakes_;')
    (source/f'{name}.cpp').write_text(text.replace('\r',''),encoding='utf-8')
header=(original/'MapGenContourPath.h').read_text(encoding='utf-8')
(source/'MapGenContourPath.h').write_text(header.replace('namespace MapGenContours','namespace LegacyMapGenContours'),encoding='utf-8')
'@ | python -
if($LASTEXITCODE){throw 'Baseline source preparation failed'}
$vswhere=Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs=& $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x86 -host_arch=x64' | Out-Null
$names=@('MapGen','MapGenOrganicHills','MapGenRiver','MapGenTerrainShape')
foreach($name in $names) {
    & cl /nologo /EHsc /std:c++17 /utf-8 /MD /O2 /W4 /IMapGenerator/MapGenerator /c "$source/$name.cpp" "/Fo$out/Legacy$name.obj"
    if($LASTEXITCODE){throw "Baseline compilation failed: $name"}
}
$objects=@(Get-ChildItem MapGenerator/MapGenerator/QA-cli/Win32/*.obj | Where-Object {$_.BaseName -ne 'CliMain' -and $_.BaseName -notin $names} | ForEach-Object FullName)
$legacy=@($names | ForEach-Object {Join-Path $out "Legacy$_.obj"})
& link /nologo /LTCG "/OUT:$out/Legacy.exe" "$root/MapGenerator/Release/TerrainQuality/TerrainQuality.obj" @legacy @objects gdiplus.lib ole32.lib user32.lib gdi32.lib
if($LASTEXITCODE){throw 'Baseline linking failed'}
