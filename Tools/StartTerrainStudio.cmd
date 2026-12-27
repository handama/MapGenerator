@echo off
setlocal
pushd "%~dp0.."
if exist "Release\NewGenerator\Win32\Release\NewGeneratorCli.exe" goto studio
set "BUILDER="
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" goto missing
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.Component.MSBuild -find MSBuild\**\Bin\MSBuild.exe`) do if not defined BUILDER set "BUILDER=%%i"
if not defined BUILDER goto missing
"%BUILDER%" NewGenerator\NewGenerator.vcxproj /m /p:Configuration=Release /p:Platform=Win32 /v:minimal /nologo
if errorlevel 1 goto failed
:studio
python -B -X utf8 Tools\TerrainStudio\server.py %*
if errorlevel 1 goto failed
popd
exit /b 0
:missing
echo Build NewGenerator\NewGenerator.vcxproj in Release Win32 first.
:failed
popd
pause
exit /b 1
