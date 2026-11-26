@echo off
rem 地图生成器 - opens the generator window. Needs Python 3 with Pillow; the
rem first run also builds PreviewMaps.exe through preview.ps1, so it wants the
rem x86 MSVC toolchain once.
setlocal
cd /d "%~dp0"
where pythonw.exe >nul 2>&1
if not errorlevel 1 (
    start "地图生成器" pythonw.exe "%~dp0map_review.py"
    exit /b
)
where python.exe >nul 2>&1
if errorlevel 1 (
    echo Python 3 was not found on PATH.
    pause
    exit /b 1
)
python.exe "%~dp0map_review.py"
if errorlevel 1 pause
