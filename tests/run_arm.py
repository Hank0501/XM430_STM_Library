"""Build the mock-HAL tests for Cortex-M4 and run them without a board."""

import argparse
from pathlib import Path
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB
from unicorn.arm_const import (
    UC_ARM_REG_C1_C0_2, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
    UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4,
)

ROOT = Path(__file__).resolve().parents[1]
PORT = ["dxl_protocol2.c", "dxl_bus.c", "dxl_port_stm32.c", "tests/hal/fake.c"]
BUS = PORT + ["dxl_instruction.c", "xm430.c"]
SUITES = {"protocol": ["dxl_protocol2.c"], "port": PORT, "objects": PORT, "bus": BUS, "feedback": BUS,
          "xm430": BUS, "capacity": [*BUS, "-DDXL_MAX_DEVICES=16", "-DDXL_MAX_DATA=255"]}


def execute(path):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    cpu.mem_map(0, 0x400000)
    cpu.mem_map(0x20000000, 0x200000)
    cpu.mem_map(0xE000E000, 0x2000)
    with path.open("rb") as binary:
        elf = ELFFile(binary)
        for segment in elf.iter_segments():
            if segment["p_type"] == "PT_LOAD":
                cpu.mem_write(segment["p_vaddr"], segment.data())
        main = elf.get_section_by_name(".symtab").get_symbol_by_name("main")[0]["st_value"]
    # No C runtime startup. RAM starts zeroed and test main returns to a sentinel.
    cpu.reg_write(UC_ARM_REG_SP, 0x201FFF00)
    cpu.reg_write(UC_ARM_REG_LR, 0x300001)
    cpu.reg_write(UC_ARM_REG_C1_C0_2, 0xF00000)
    cpu.emu_start(main | 1, 0x300000, count=70000000)
    if cpu.reg_read(UC_ARM_REG_PC) != 0x300000:
        raise RuntimeError(f"{path.stem} did not finish within the instruction budget")
    line = cpu.reg_read(UC_ARM_REG_R0)
    if line:
        raise RuntimeError(f"CHECK failed at tests/test_{path.stem}.c:{line}")
    print(f"PASS {path.stem}")


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="arm-none-eabi-gcc")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="xm430-") as directory:
        for suite, sources in SUITES.items():
            target = Path(directory) / (suite + ".elf")
            subprocess.run([
                args.cc, "-std=c11", "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=hard",
                "-mfpu=fpv4-sp-d16", "-O2", "-Wall", "-Wextra", "-Werror",
                "-ffunction-sections", "-fdata-sections", "-I.", "-Itests/hal",
                *sources, f"tests/test_{suite}.c", "-nostartfiles", "-Wl,--gc-sections,-e,main",
                "-specs=nosys.specs", "-lm", "-lc", "-lgcc", "-o", str(target),
            ], cwd=ROOT, check=True)
            execute(target)


if __name__ == "__main__":
    run()
