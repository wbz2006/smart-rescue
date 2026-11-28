$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot

python -m pip install -r requirements-build.txt
if ($LASTEXITCODE -ne 0) { throw "Failed to install build requirements" }
python -m PyInstaller --noconfirm --clean --onefile --windowed `
    --name RescueKeyboardControllerSmoothStop `
    --distpath "$PSScriptRoot\dist" `
    --workpath "$env:TEMP\RescueKeyboardController-pyinstaller" `
    --specpath "$env:TEMP" `
    rescue_keyboard_controller.py
if ($LASTEXITCODE -ne 0) { throw "Failed to build the Windows executable" }

Write-Host "Built host_controller/dist/RescueKeyboardControllerSmoothStop.exe"
