@echo off
setlocal
where pythonw.exe >nul 2>&1
if not errorlevel 1 (
    start "" pythonw.exe "%~dp0map_review.py"
    exit /b
)
python.exe "%~dp0map_review.py"
if errorlevel 1 pause
