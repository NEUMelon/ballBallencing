@echo off
setlocal
cd /d "%~dp0"
if not defined ARMCLANG_BIN (echo Set ARMCLANG_BIN to the ARM Compiler 6 bin directory. & exit /b 1)
set "K=%ARMCLANG_BIN%"
set "I=..\..\..\firmware\Drivers\CMSIS"
"%K%\armclang.exe" --target=arm-arm-none-eabi -mcpu=cortex-m3 -mfloat-abi=soft -ffreestanding -Oz -Wall -Werror -Wdouble-promotion -I"%I%\Include" -I"%I%\Device\ST\STM32F1xx\Include" -DON_CHIP_REPLAY -DNROUTE=400 -c board.c -o chip.o || exit /b 1
"%K%\armlink.exe" --cpu=Cortex-M3 --entry=reset --scatter=chip.sct --no_remove --info=sizes --map --list=chip.map chip.o -o chip.elf || exit /b 1
"%K%\fromelf.exe" --bin --output=chip.bin chip.elf || exit /b 1

