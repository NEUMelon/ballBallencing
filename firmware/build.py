"""Build both SeniorX52 hardware targets without editing the upstream tree."""

import argparse
from pathlib import Path
import os
import re
import subprocess


def build(toolchain, firmware, output, target, flash_kib):
    directory = output / target
    directory.mkdir(parents=True, exist_ok=True)
    original_linker = firmware / "STM32F103C8TX_FLASH.ld"
    linker = directory / "flash.ld"
    script, replacements = re.subn(
        r"(FLASH\s*\(rx\)\s*:[^\n]*LENGTH\s*=\s*)64K",
        lambda match: f"{match[1]}{flash_kib}K",
        original_linker.read_text(),
    )
    if replacements != 1:
        raise ValueError("Expected exactly one 64 KiB FLASH declaration")
    linker.write_text(script)

    executable_suffix = ".exe" if os.name == "nt" else ""

    def run(tool, *arguments):
        subprocess.run([str(toolchain / f"arm-none-eabi-{tool}{executable_suffix}"), *map(str, arguments)], check=True)

    architecture = ["-mcpu=cortex-m3", "-mthumb", "-mfloat-abi=soft"]
    rtos = firmware / "Middlewares/Third_Party/FreeRTOS/Source"
    includes = [
        firmware / "Core/Inc",
        firmware / "Drivers/STM32F1xx_HAL_Driver/Inc",
        firmware / "Drivers/STM32F1xx_HAL_Driver/Inc/Legacy",
        firmware / "Drivers/CMSIS/Device/ST/STM32F1xx/Include",
        firmware / "Drivers/CMSIS/Include",
        rtos / "include",
        rtos / "CMSIS_RTOS",
        rtos / "portable/GCC/ARM_CM3",
    ]
    objects = []
    for entry in (firmware / "objects.list").read_text().splitlines():
        if not entry.strip():
            continue
        relative = Path(entry.strip().strip('"'))
        source = (firmware / relative).with_suffix(".c")
        if not source.is_file():
            # Both medium-density variants use the same vector table.
            source = source.with_suffix(".s")
        obj = directory / relative
        obj.parent.mkdir(parents=True, exist_ok=True)
        run("gcc", *architecture, "-DDEBUG", "-DUSE_HAL_DRIVER", "-DSTM32F103xB",
            "-O0", "-g3", "-ffunction-sections", "-fdata-sections", "-Wall",
            *(f"-I{path}" for path in includes), "--specs=nano.specs", "-c", source, "-o", obj)
        objects.append(obj)

    elf = directory / f"{target}.elf"
    run("gcc", *architecture, *objects, "-T", linker, "--specs=nano.specs",
        "--specs=nosys.specs", "-Wl,--gc-sections", f"-Wl,-Map={elf.with_suffix('.map')}",
        "-static", "-u", "_printf_float", "-Wl,--start-group", "-lc", "-lm",
        "-Wl,--end-group", "-o", elf)
    run("objcopy", "-O", "ihex", elf, elf.with_suffix(".hex"))
    run("size", elf)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("toolchain_bin", type=Path, help="Arm GNU Toolchain bin directory")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "build")
    args = parser.parse_args()
    firmware = Path(__file__).resolve().parent
    for target, flash_kib in [("nucleo-f103rb", 128), ("bare-f103c8", 64)]:
        build(args.toolchain_bin.resolve(), firmware, args.output.resolve(), target, flash_kib)


if __name__ == "__main__":
    main()
