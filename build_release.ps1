# Build Polaris.exe and Polaris-Setup.exe
$ErrorActionPreference = "Stop"

Write-Host "[1/3] Building Rust core (polaris_core.exe)..."
cargo build --release --manifest-path core_rust\Cargo.toml
if ($LASTEXITCODE -ne 0) { throw "Cargo build failed" }

Write-Host "[2/3] Building Polaris.exe (PySide6 + Python + Rust Core)..."
.\.venv\Scripts\pyinstaller.exe `
    --noconfirm `
    --clean `
    --onefile `
    --windowed `
    --name "Polaris" `
    --add-binary "core_rust\target\release\polaris_core.exe;." `
    --add-data "data;data" `
    polaris_py\app.py
if ($LASTEXITCODE -ne 0) { throw "PyInstaller Polaris.exe failed" }

Write-Host "[3/3] Building Polaris-Setup.exe (Self-contained KiCad Installer)..."
.\.venv\Scripts\pyinstaller.exe `
    --noconfirm `
    --clean `
    --onefile `
    --windowed `
    --name "Polaris-Setup" `
    --add-binary "dist\Polaris.exe;." `
    --add-data "kicad_plugin;kicad_plugin" `
    installer\setup_installer.py
if ($LASTEXITCODE -ne 0) { throw "PyInstaller Polaris-Setup.exe failed" }

Copy-Item "dist\Polaris.exe" "dist\Polaris-v1.0.exe" -Force
Copy-Item "dist\Polaris-Setup.exe" "dist\Polaris-Setup-v1.0.exe" -Force

Write-Host "DONE! Artifacts in dist\:"
Get-ChildItem dist\*.exe | Select-Object Name, Length, LastWriteTime
