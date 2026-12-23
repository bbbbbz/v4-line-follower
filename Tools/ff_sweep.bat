@echo off
setlocal EnableExtensions
cd /d "%~dp0.."

where python >nul 2>nul
if errorlevel 1 (
    echo [错误] 找不到 python，请确认 Python 已加入 PATH。
    pause
    exit /b 1
)

set "PORT=%~1"
if not "%PORT%"=="" goto :port_ok
set /p PORT=串口号（直接回车=COM8）: 
if "%PORT%"=="" set "PORT=COM8"
:port_ok

set "LAPS=%~2"
if not "%LAPS%"=="" goto :laps_ok
set /p LAPS=每档跑几趟（直接回车=2）: 
if "%LAPS%"=="" set "LAPS=2"
:laps_ok

echo.
echo 即将占用串口 %PORT% 自动扫描。请先关掉串口助手/日志程序。
echo 每趟提示时按 PA0 发车，跑完会自动识别 >> stop。
echo.
python "Tools\ff_sweep.py" --port %PORT% --laps %LAPS%
echo.
pause
