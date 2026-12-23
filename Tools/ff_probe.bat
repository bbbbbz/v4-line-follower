@echo off
setlocal EnableExtensions
cd /d "%~dp0.."

where python >nul 2>nul
if errorlevel 1 (
    echo [错误] 找不到 python，请确认 Python 已加入 PATH。
    pause
    exit /b 1
)

set "LOG=%~1"
if not "%LOG%"=="" goto :run

rem 没拖文件进来：自动取 Docs 下最新的 run_*.log
for /f "delims=" %%F in ('dir /b /o-d "Docs\archive\run_logs\run_*.log" 2^>nul') do (
    if not defined LOG set "LOG=Docs\archive\run_logs\%%F"
)

if not defined LOG (
    echo 没有找到 Docs\archive\run_logs\run_*.log。
    set /p LOG=请把跑车日志拖到本图标上，或在此输入日志完整路径: 
)
if not defined LOG (
    echo 没给日志，退出。
    pause
    exit /b 1
)

:run
echo.
echo 正在分析日志: %LOG%
echo.
python "Tools\ff_probe.py" "%LOG%"
echo.
pause
