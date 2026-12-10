@echo off
REM ===========================================================================
REM  DB358999 Teach-Trajectory Capture - launcher (Windows)
REM  ASCII-only messages: Chinese text in .bat garbles under cp936.
REM ===========================================================================
setlocal
cd /d "%~dp0"

where python >nul 2>&1
if errorlevel 1 (
    echo [error] "python" not found in PATH.
    echo         Install Python 3.10+ x64 from https://www.python.org/downloads/windows/
    echo         and tick "Add python.exe to PATH".
    pause
    exit /b 1
)

if not exist "settings.json" (
    echo [note] settings.json not found - built-in defaults will be used.
    echo        To pin your own IPs / extrinsics:  copy settings.example.json settings.json
    echo.
)

REM Pre-flight is optional but saves a lot of guessing; the GUI still opens
REM and shows an actionable dialog when something is missing.
if exist "tools\check_env.py" (
    python tools\check_env.py --offline >nul 2>&1
    if errorlevel 1 (
        echo [warn] Some prerequisites are missing.
        echo        Run this to see the details:  python tools\check_env.py
        echo.
    )
)

python collector.pyw
if errorlevel 1 (
    echo.
    echo [error] The GUI exited with an error.
    echo         Re-run in a console to see the traceback:
    echo             python collector.pyw
    echo         Environment check:
    echo             python tools\check_env.py
    pause
)
endlocal
