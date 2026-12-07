@echo off
setlocal enabledelayedexpansion
cd /d "%~dp0"

set "PATH=%LOCALAPPDATA%\Android\Sdk\platform-tools;C:\platform-tools;D:\platform-tools;%PATH%"

where fastboot >nul 2>nul
if errorlevel 1 (
    echo [ERROR] fastboot.exe not found in PATH or standard platform-tools folders.
    pause
    exit /b 1
)

where python >nul 2>nul
if errorlevel 1 (
    echo [ERROR] python.exe not found in PATH.
    pause
    exit /b 1
)

if not exist "out\lynx.img" (
    echo [ERROR] Missing out\lynx.img
    pause
    exit /b 1
)
if not exist "out\system.apfs" (
    echo [ERROR] Missing out\system.apfs
    pause
    exit /b 1
)

echo [1/4] Checking device state...
set "FB_FOUND="
for /f "tokens=1" %%a in ('fastboot devices 2^>nul') do set "FB_FOUND=%%a"

if not defined FB_FOUND (
    where adb >nul 2>nul
    if not errorlevel 1 (
        for /f "skip=1 tokens=1,2" %%a in ('adb devices 2^>nul') do (
            if "%%b"=="device" (
                echo       Android device detected ^(%%a^). Rebooting to bootloader...
                adb reboot bootloader
                goto :wait_fastboot
            )
        )
    )
    echo       Waiting for Pixel 7a in Fastboot mode ^(Hold Volume Down + Power^)...
)

:wait_fastboot
for /f "tokens=1" %%a in ('fastboot devices 2^>nul') do set "FB_FOUND=%%a"
if not defined FB_FOUND (
    timeout /t 1 /nobreak >nul
    goto :wait_fastboot
)
echo       Fastboot ready: %FB_FOUND%

echo [2/4] Booting out\lynx.img into RAM...
fastboot boot "out\lynx.img"
if errorlevel 1 (
    echo [ERROR] fastboot boot failed.
    pause
    exit /b 1
)

echo [3/4] Waiting for lynxld serial loader and streaming out\system.apfs...
python "tools\lynxrun_win.py" "out\system.apfs"
if errorlevel 1 (
    echo [ERROR] lynxrun_win.py failed.
    pause
    exit /b 1
)

if exist "out\var_data.hfs" (
    set "HAKIOS_BLK_IMAGE=%CD%\out\var_data.hfs"
)

echo [4/4] Starting USB network / storage bridge ^(Ctrl+C to stop^)...
python "tools\usb_net_win.py"
pause
