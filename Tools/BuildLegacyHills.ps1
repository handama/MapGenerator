param()
$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
Set-Location $root
$out = Join-Path $root 'MapGenerator/Release/OrganicHillsQA'
$original = Join-Path $out 'BeforeSource/MapGenHills.cpp'
if (!(Test-Path $original)) { throw 'The original hill source was not preserved.' }
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products '*' -requires Microsoft.Component.MSBuild -property installationPath
if (!$vs) { throw 'The x86 MSVC toolchain is required.' }
Import-Module "$vs/Common7/Tools/Microsoft.VisualStudio.DevShell.dll"
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x86 -host_arch=x64' | Out-Null
# A copy beside the preserved old MapGen.h would compile against the wrong
# class layout. Keep only the old implementation here and use current headers
# consistently with the test driver and every other linked translation unit.
$temporarySource = Join-Path $out 'LegacySource'
New-Item -ItemType Directory -Path $temporarySource -Force | Out-Null
$source = Join-Path $temporarySource 'LegacyMapGenHills.cpp'
Copy-Item -LiteralPath $original -Destination $source -Force
& cl /nologo /EHsc /std:c++17 /utf-8 /MD /O2 /W4 /IMapGenerator/MapGenerator /c $source "/Fo$out/LegacyMapGenHills.obj"
if ($LASTEXITCODE) { throw 'Original hill implementation compilation failed.' }
$objects = @(Get-ChildItem MapGenerator/MapGenerator/QA-cli/Win32/*.obj |
    Where-Object { $_.BaseName -notin @('CliMain', 'MapGenHills') } | ForEach-Object FullName)
$driver = Join-Path $root 'MapGenerator/Release/TerrainQuality/TerrainQuality.obj'
& link /nologo /LTCG "/OUT:$out/LegacyHills.exe" $driver "$out/LegacyMapGenHills.obj" @objects gdiplus.lib ole32.lib user32.lib gdi32.lib
if ($LASTEXITCODE) { throw 'Original hill driver linking failed.' }
