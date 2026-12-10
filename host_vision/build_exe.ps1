# Builds Mosquito_Turret_ARMOR.exe into %TEMP%\turret_build\dist (outside OneDrive).
$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot
$out = "$env:TEMP\turret_build"
New-Item -ItemType Directory -Force $out | Out-Null
$fw = "$root\esp32_firmware"
g++ -std=c++17 -static "-I$fw\main" "$fw\main\turret_core.cpp" "$fw\sim\sim_main.cpp" -o "$out\sim.exe"
if ($LASTEXITCODE) { throw "simulator build failed" }
python -B -m PyInstaller --noconfirm --clean --onefile --windowed --name Mosquito_Turret_ARMOR `
    --add-binary "$out\sim.exe;." --paths "$PSScriptRoot" `
    --exclude-module torch --exclude-module ultralytics --exclude-module torchvision --exclude-module scipy --exclude-module matplotlib `
    --distpath "$out\dist" --workpath "$out\work" --specpath "$out" "$PSScriptRoot\app.py"
if ($LASTEXITCODE) { throw "PyInstaller failed" }
