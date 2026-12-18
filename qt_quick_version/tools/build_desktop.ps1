$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$VenvPy = Join-Path $Root ".venv\Scripts\python.exe"
if (-not (Test-Path $VenvPy)) {
    throw "Virtual environment python not found: $VenvPy"
}

& $VenvPy -m PyInstaller `
    --noconfirm `
    --clean `
    --onedir `
    --noconsole `
    --name TraceLine `
    --icon (Join-Path $Root "assets\app_icon.ico") `
    --add-data ((Join-Path $Root "qml") + ";qml") `
    --add-data ((Join-Path $Root "assets") + ";assets") `
    --distpath (Join-Path $Root "dist") `
    --workpath (Join-Path $Root "build") `
    (Join-Path $Root "main.py")

if ($LASTEXITCODE -ne 0) {
    throw "PyInstaller build failed with exit code $LASTEXITCODE"
}

Write-Host "Build completed:" (Join-Path $Root "dist\TraceLine\TraceLine.exe")
