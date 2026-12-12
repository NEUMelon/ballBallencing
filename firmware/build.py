"""Build the STM32F103C8T6 demo and verify the HEX against the recorded baseline."""

import argparse
import hashlib
from pathlib import Path
import os
import subprocess


def build(toolchain, firmware, output):
    target = "bare-f103c8"
    directory = output / target
    directory.mkdir(parents=True, exist_ok=True)
    linker = firmware / "STM32F103C8TX_FLASH.ld"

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
        rtos / "portable/GCC/ARM_CM3",
    ]
    objects = []
    for entry in (firmware / "objects.list").read_text().splitlines():
        if not entry.strip():
            continue
        relative = Path(entry.strip().strip('"'))
        source = (firmware / relative).with_suffix(".c")
        if not source.is_file():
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
    build(args.toolchain_bin.resolve(), firmware, args.output.resolve())
    built = args.output / 'bare-f103c8' / 'bare-f103c8.hex'
    digest = hashlib.sha256(built.read_bytes()).hexdigest()
    print("HEX SHA-256:", digest)
    if digest != "601c9ed38054577e1dccd76fef44951836a8d958643ac419d191ad6ba27d51fb":
        raise SystemExit("HEX differs from the demo. Check the source and toolchain version.")
    print("Verified: identical to the recorded C8T6 demo.")


if __name__ == "__main__":
    main()
