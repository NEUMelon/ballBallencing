@echo off
setlocal
cd /d "%~dp0"
if not defined ARMCLANG_BIN (echo Set ARMCLANG_BIN to the ARM Compiler 6 bin directory. & exit /b 1)
set "K=%ARMCLANG_BIN%"
set "I=..\..\..\firmware\Drivers\CMSIS"
"%K%\armclang.exe" --target=arm-arm-none-eabi -mcpu=cortex-m3 -mfloat-abi=soft -ffreestanding -Oz -Wall -Werror -Wdouble-promotion -I"%I%\Include" -I"%I%\Device\ST\STM32F1xx\Include" -c board.c -o board.o || exit /b 1
"%K%\armlink.exe" --cpu=Cortex-M3 --entry=reset --scatter=ram.sct --no_remove --info=sizes --map --list=ram.map board.o -o ram.elf || exit /b 1
"%K%\fromelf.exe" --bin --output=ram.bin ram.elf || exit /b 1
