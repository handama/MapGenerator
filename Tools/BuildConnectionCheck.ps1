param([switch]$SkipBuild)
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
$vswhere=Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs=& $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
if(-not $vs){throw 'Visual Studio not found'}
if(-not $SkipBuild) {
    & "$PSScriptRoot/RunTerrainQuality.ps1" -BuildOnly
    if($LASTEXITCODE){throw 'Generator build failed'}
}
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x86 -host_arch=x64' | Out-Null
$out=Join-Path $root 'MapGenerator/Release/Tests'
$objectDir=Join-Path $out 'TerrainQuality/obj'
if(!(Test-Path $objectDir)){throw 'Run RunTerrainQuality.ps1 -BuildOnly first.'}
$projectPath=Join-Path $root 'MapGenerator/MapGenerator/MapGeneratorCli.vcxproj'
$compileItems=Select-Xml -LiteralPath $projectPath -XPath '/msb:Project/msb:ItemGroup/msb:ClCompile[@Include]' -Namespace @{ msb = 'http://schemas.microsoft.com/developer/msbuild/2003' }
$objs=@(foreach ($item in $compileItems) {
    $name=[IO.Path]::GetFileNameWithoutExtension($item.Node.GetAttribute('Include'))
    if ($name -ne 'CliMain') { Join-Path $objectDir "$name.obj" }
})
& cl /nologo /EHsc /std:c++17 /utf-8 /MD /O2 /W4 /IMapGenerator/MapGenerator MapGenerator/Tools/TerrainConnectionCheck.cpp "/Fo$out/TerrainConnectionCheck.obj" "/Fe$out/TerrainConnectionCheck.exe" @objs /link /INCREMENTAL:NO /OPT:REF /OPT:ICF gdiplus.lib ole32.lib user32.lib gdi32.lib
if($LASTEXITCODE){throw 'Checker build failed'}
