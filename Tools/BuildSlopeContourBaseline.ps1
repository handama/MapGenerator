param()
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
$out=Join-Path $root 'MapGenerator/Release/SlopeContourQA'
$sourceDir=Join-Path $out 'LegacySource'
New-Item -ItemType Directory -Path $sourceDir -Force | Out-Null
# Compile old implementations against the same current class layout as all
# other objects. The preserved old header must never shadow current headers.
@'
from pathlib import Path
root=Path.cwd();out=root/'MapGenerator/Release/SlopeContourQA'
for name in ['MapGenOrganicHills','MapGenTerrainShape']:
    raw=(out/'BeforeSource/MapGenerator/MapGenerator'/f'{name}.cpp').read_bytes()
    try:text=raw.decode('utf-8')
    except UnicodeDecodeError:text=raw.decode('gb18030')
    (out/'LegacySource'/f'{name}.cpp').write_text(text.replace('\r',''),encoding='utf-8')
'@ | python -
if($LASTEXITCODE){throw 'Baseline source conversion failed'}
$vswhere=Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs=& $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x86 -host_arch=x64' | Out-Null
foreach($name in @('MapGenOrganicHills','MapGenTerrainShape')) {
    & cl /nologo /EHsc /std:c++17 /utf-8 /MD /O2 /W4 /IMapGenerator/MapGenerator /c "$sourceDir/$name.cpp" "/Fo$out/Legacy$name.obj"
    if($LASTEXITCODE){throw "Baseline compilation failed: $name"}
}
$objects=@(Get-ChildItem MapGenerator/MapGenerator/QA-cli/Win32/*.obj | Where-Object {$_.BaseName -notin @('CliMain','MapGenOrganicHills','MapGenTerrainShape')} | ForEach-Object FullName)
$driver=Join-Path $root 'MapGenerator/Release/TerrainQuality/TerrainQuality.obj'
& link /nologo /LTCG "/OUT:$out/Legacy.exe" $driver "$out/LegacyMapGenOrganicHills.obj" "$out/LegacyMapGenTerrainShape.obj" @objects gdiplus.lib ole32.lib user32.lib gdi32.lib
if($LASTEXITCODE){throw 'Baseline linking failed'}
