@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\pythonw.exe" (
    echo 未找到独立虚拟环境。
    echo 请先运行：python -m venv .venv
    echo 然后运行：.venv\Scripts\python.exe -m pip install -r requirements.txt
    pause
    exit /b 1
)
start "" ".venv\Scripts\pythonw.exe" "main.py"
endlocal
