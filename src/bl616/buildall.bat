@echo off
setlocal enabledelayedexpansion

REM Create buildall directory if it doesn't exist
if not exist buildall mkdir buildall
del /Q buildall\*

REM List of boards to build
set "boards=m0sdock nano20k nano20k_v3923 console60k mega60k mega138kpro primer25k"
if not "%~1"=="" set "boards=%*"

for %%b in (%boards%) do (
    echo Building for board: %%b
    
    REM Clean previous build
    make clean
    
    REM Set board environment variable and build
    set "TANG_BOARD=%%b"
    REM make for new SDK
    make
    if !errorlevel! equ 0 (
        echo Build successful for %%b
        
        REM Copy and rename the binary files
        copy /Y build\build_out\fpga_companion_bl616.bin buildall\fpga_companion_%%b.bin

        REM Select partner firmware, firmware address, and flash configuration
        set "partner_file="
        set "firmware_address=0x40000"
        set "flash_config=buildall\flash_%%b.ini"
        if "%%b"=="m0sdock" (
            set "firmware_address=0x0"
            set "flash_config=buildall\flash_m0sdock_cfg.ini"
        ) else if "%%b"=="console60k" (
            set "partner_file=bl616_fpga_partner_Console.bin"
            set "firmware_address=0x40000"
        ) else if "%%b"=="nano20k" (
            set "partner_file=tang_debugger_nano20k_tangdbg-v1.0_full.bin"
            set "firmware_address=0x130000"
        ) else if "%%b"=="nano20k_v3923" (
            set "partner_file=tang_debugger_nano20k_tangdbg-v1.0_full.bin"
            set "firmware_address=0x130000"
        ) else if "%%b"=="mega60k" (
            set "partner_file=bl616_fpga_partner_NeoDock.bin"
            set "firmware_address=0x40000"
        ) else if "%%b"=="mega138kpro" (
            set "partner_file=tang_debugger_mega138kpro_tangdbg-v1.0_full.bin"
            set "firmware_address=0x130000"
        ) else if "%%b"=="primer25k" (
            set "partner_file=tang_debugger_primer25k_tangdbg-v1.0_full.bin"
            set "firmware_address=0x130000"
        ) else (
            echo No flash configuration for %%b
            exit /b 1
        )

        if defined partner_file (
            copy /Y "bl616_fpga_partner\!partner_file!" buildall\
            if errorlevel 1 exit /b 1
        )
        powershell -NoProfile -Command "$content = Get-Content -Raw 'flash.ini'; if ('!partner_file!' -eq '') { $content = [regex]::Replace($content, '(?ms)^\[FW\]\r?\n.*?(?=^\[|\z)', '') }; $content = $content.Replace('bl616_fpga_partner.bin', '!partner_file!').Replace('fpga_companion.bin', 'fpga_companion_%%b.bin').Replace('address = 0x40000', 'address = !firmware_address!'); [IO.File]::WriteAllText('!flash_config!', $content, [Text.Encoding]::ASCII)"
        if errorlevel 1 exit /b 1
    ) else (
        echo Build failed for %%b
    )
)

REM List contents of buildall directory
echo.
echo Contents of buildall directory:
dir /B buildall\

endlocal

