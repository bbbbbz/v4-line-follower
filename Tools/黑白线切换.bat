@echo off
rem ============================================================
rem  Double-click me: toggle black/white line mode -> rebuild -> flash.
rem  Same as:  python line_switch.py
rem  With options, run from cmd:  黑白线切换.bat white --no-flash
rem
rem  No args = swap. Also: black | white | status | flash
rem  --no-build / --no-flash / --run / --wait N
rem ============================================================
cd /d "%~dp0.."

set "PY="
where python >nul 2>nul && set "PY=python"
if not defined PY (
    where py >nul 2>nul && set "PY=py -3"
)
if not defined PY (
    echo [ERR] python not found in PATH.
    pause
    exit /b 1
)

%PY% "%~dp0Tools\line_switch.py" %*

echo.
pause
