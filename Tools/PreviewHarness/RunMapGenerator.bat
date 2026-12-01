@echo off
rem Opens the map review window. Requires Python 3 with Pillow and x86 MSVC
rem to build PreviewHarness.exe through preview.ps1.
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
