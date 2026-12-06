@echo off
setlocal
cd /d "%~dp0"
if not defined ARMCLANG_BIN (echo Set ARMCLANG_BIN to the ARM Compiler 6 bin directory. & exit /b 1)
set "K=%ARMCLANG_BIN%"
if not defined PYTHON_EXE set "PYTHON_EXE=python"
set "PY=%PYTHON_EXE%"
"%K%\armclang.exe" --target=arm-arm-none-eabi -mcpu=cortex-m3 -mfloat-abi=soft -ffreestanding -O2 -Wall -Werror -Wdouble-promotion -c core.c -o core.o || exit /b 1
"%K%\armlink.exe" --cpu=Cortex-M3 --entry=step --no_remove --ro_base=0x08000000 --rw_base=0x20000000 --info=sizes core.o -o shadow.elf || exit /b 1
"%PY%" -X utf8 replay.py a0cb7e69 f84c9906 ab58619e 12af3dda %* || exit /b 1
"%PY%" -X utf8 plant.py
