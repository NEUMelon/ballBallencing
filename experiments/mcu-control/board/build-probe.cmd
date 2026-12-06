@echo off
setlocal
set "CFLAGS=-DTRIAL_BIAS=0.47f"
if "%~1"=="full" set "CFLAGS=-DTRIAL_BIAS=1.0f"
if "%~1"=="baseline" set "CFLAGS="
cd /d "%~dp0"
if not defined ARMCLANG_BIN (echo Set ARMCLANG_BIN to the ARM Compiler 6 bin directory. & exit /b 1)
set "K=%ARMCLANG_BIN%"
set "I=..\..\..\firmware\Drivers\CMSIS"
"%K%\armclang.exe" --target=arm-arm-none-eabi -mcpu=cortex-m3 -mfloat-abi=soft -ffreestanding -Oz -Wall -Werror -Wdouble-promotion -I"%I%\Include" -I"%I%\Device\ST\STM32F1xx\Include" -DPROBE_MODE %CFLAGS% -c board.c -o probe.o || exit /b 1
"%K%\armlink.exe" --cpu=Cortex-M3 --entry=reset --scatter=probe.sct --no_remove --info=sizes --map --list=probe.map probe.o -o probe.elf || exit /b 1
"%K%\fromelf.exe" --bin --output=probe.bin probe.elf || exit /b 1

