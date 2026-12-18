@echo off
chcp 65001 >nul
cd /d "%~dp0"

echo ==================================================
echo   Polaris - Build EXE (Rust Core + PyInstaller)
echo ==================================================
echo.

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_release.ps1"

if %errorlevel% neq 0 (
    echo.
    echo [LOI] Build that bai! Kiem tra thong bao loi o tren.
    pause
    exit /b %errorlevel%
)

echo.
echo [THANH CONG] Da build xong cac file .exe trong thu muc dist\
echo   - dist\Polaris.exe
echo   - dist\Polaris-Setup.exe
echo.
pause
