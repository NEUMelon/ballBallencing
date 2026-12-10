"""用两个真实 Cortex-M3 ELF 对照启动寄存器、串口回报和 PWM 比较值。"""
import argparse
import math
import struct
from functools import reduce
from operator import xor
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_CPU_ARM_CORTEX_M3, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP

FLASH, RAM = 0x08000000, 0x20000000
RCC, USART2, TIM2, PORT_A = 0x40021000, 0x40004400, 0x40000000, 0x40010800
SYSTICK, NVIC = 0xE000E010, 0xE000E100
RETURN = RAM + 0x4FF0


class Target:
    def __init__(self, path, step):
        self.u = u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M3)
        for base, length in ((FLASH, 0x20000), (RAM, 0x5000), (TIM2, 0x24000), (0x42420000, 0x1000), (0xE0001000, 0x1000), (0xE000E000, 0x2000)):
            u.mem_map(base, length)
        with Path(path).open("rb") as stream:
            elf = ELFFile(stream)
            self.symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
            for segment in elf.iter_segments(type="PT_LOAD"):
                if segment["p_filesz"]:
                    u.mem_write(segment["p_paddr"], segment.data())
        self.step_name = step
        self.tx = bytearray()
        self.rx_flags = 0
        self.pending_byte = 0
        self.put(RCC, 0x83)
        for addr in (RCC, RCC + 4, USART2, USART2 + 4, SYSTICK):
            u.hook_add(UC_HOOK_MEM_READ, self.read_io, begin=addr, end=addr)
        u.hook_add(UC_HOOK_MEM_WRITE, self.write_bit_alias, begin=0x42420000, end=0x42420FFF)
        if "uwTick" in self.symbols:
            tick = self.symbols["uwTick"]
            u.hook_add(UC_HOOK_MEM_READ, self.read_io, begin=tick, end=tick)
        u.hook_add(UC_HOOK_MEM_WRITE, self.write_uart, begin=USART2 + 4, end=USART2 + 4)
        # 与实机复位一样从向量表取初始栈和入口，运行到第一轮控制。外设就绪时间用模型代替。
        sp, reset = struct.unpack("<II", u.mem_read(FLASH, 8))
        u.reg_write(UC_ARM_REG_SP, sp)
        entry = self.symbols[step] & ~1
        u.emu_start(reset, entry, count=2000000)
        assert u.reg_read(UC_ARM_REG_PC) == entry, f"初始化未完成：{u.reg_read(UC_ARM_REG_PC):#x}"

    def get(self, addr):
        return int.from_bytes(self.u.mem_read(addr, 4), "little")

    def put(self, addr, value):
        self.u.mem_write(addr, struct.pack("<I", value))

    def read_io(self, u, access, addr, size, value, user):
        if addr == RCC:
            self.put(addr, self.get(addr) | ((self.get(addr) & 0x01000001) << 1))
        elif addr == RCC + 4:
            self.put(addr, (self.get(addr) & ~12) | ((self.get(addr) & 3) << 2))
        elif addr == USART2:
            self.put(addr, 0xC0 | self.rx_flags)
        elif addr == USART2 + 4:
            self.put(addr, self.pending_byte)
            self.rx_flags = 0
        elif addr == SYSTICK:
            self.put(addr, self.get(addr) | (1 << 16))
        else:
            self.put(addr, self.get(addr) + 1)

    def write_bit_alias(self, u, access, addr, size, value, user):
        # 原版 HAL 通过位带别名启停 PLL 等 RCC 开关。
        offset = addr - 0x42000000
        word = 0x40000000 + (offset // 32 & ~3)
        bit = 1 << ((offset // 4) % 32)
        self.put(word, (self.get(word) & ~bit) | (bit if value else 0))

    def write_uart(self, u, access, addr, size, value, user):
        self.tx.append(value & 255)

    def call(self, name):
        u = self.u
        u.reg_write(UC_ARM_REG_SP, RAM + 0x4F00)
        u.reg_write(UC_ARM_REG_LR, RETURN | 1)
        u.emu_start(self.symbols[name] | 1, RETURN, count=1000000)
        assert u.reg_read(UC_ARM_REG_PC) == RETURN, name

    def byte(self, value, errors=0):
        self.pending_byte = value
        self.rx_flags = 0x20 | errors
        self.call("USART2_IRQHandler")
        assert self.rx_flags == 0

    def step(self):
        self.tx.clear()
        self.call(self.step_name)
        return self.get(TIM2 + 0x34), self.get(TIM2 + 0x38), bytes(self.tx)

    def check_setup(self):
        assert self.get(RCC + 4) & 0x003F3FFF == 0x0038040A
        assert self.get(USART2 + 8) == 35
        assert self.get(USART2 + 12) & 0x202C == 0x202C
        assert self.get(PORT_A) & 0xFFFF == 0x4BAA
        assert self.get(NVIC + 4) & (1 << 6)
        assert self.get(TIM2 + 0x28) == 63 and self.get(TIM2 + 0x2C) == 19999
        assert self.get(TIM2 + 0x18) & 0x7878 == 0x6868
        assert self.get(TIM2 + 0x20) & 0x11 == 0x11 and self.get(TIM2) & 1


def packet(mode, n=0, detected=True):
    payload = bytearray(97)
    payload[36] = mode
    if mode == 1:
        struct.pack_into("<2f", payload, 40, -29 if n == 0 else 50, -18 if n == 0 else -50)
    if mode == 3:
        x, y = 8 * math.cos(n / 3), 6 * math.sin(n / 3)
        struct.pack_into("<5f", payload, 0, .04 if n % 3 else 10, x-18, y-15, x, y)
        struct.pack_into("<2f", payload, 48, x / 2, y / 2)
        struct.pack_into("<6f", payload, 56, .6 if n % 4 else -1, 0 if n % 7 else .2,
                         .8, .75755102, 1.2, .22 if n % 2 else .78)
        struct.pack_into("<f", payload, 92, .032)
        payload[96] = int(detected)
    return b"\xaa\x55" + payload + bytes([reduce(xor, payload, 0)])


def verify(original, candidate):
    old = Target(original, "updateController_noUpdate")
    new = Target(candidate, "Control_Step")
    for target in (old, new):
        target.check_setup()
    steps = 0

    def check():
        nonlocal steps
        steps += 1
        a, b = old.step(), new.step()
        assert a == b, (steps, a, b)
        return a

    def feed(data):
        for byte in data:
            old.byte(byte)
            new.byte(byte)

    assert check()[2] == b""
    feed(packet(1))
    level = check()
    assert level[0] == 1237 and b'"Servo_X":-29.00' in level[2]
    feed(packet(1, 1))
    limited = check()
    assert limited[:2] != level[:2]
    # 噪声、坏校验、半帧、AA AA 55 重叠包头。
    feed(b"\0\x12\xaa\x18")
    corrupt = bytearray(packet(3))
    corrupt[-1] ^= 1
    feed(corrupt)
    assert check() == limited
    valid = packet(3, 2)
    feed(b"\xaa" + valid[:45])
    assert check() == limited
    feed(valid[45:])
    assert b'"kp_x"' in check()[2]
    for n in range(48):
        feed(packet(3, n, n != 21))
        for _ in range(3):
            result = check()
            if n == 21:
                assert b'"Servo_X":0.00' in result[2]
        if n in (12, 34):
            feed(packet(1))
            check()
    feed(packet(0))
    assert check()[2] == b""
    # 硬件错误为候选版单独的恢复用例。清部分帧后，应能接收下一条有效指令。
    for flag in (1, 2, 4, 8):
        for byte in valid[:20]:
            new.byte(byte)
        new.byte(0xFF, flag)
        for byte in packet(1):
            new.byte(byte)
        assert new.step() == level
    print(f"两版通过启动配置检查。{steps} 次主循环的两路 PWM 与串口回报一致。4 类接收错误恢复通过。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    verify(args.original, args.candidate)
