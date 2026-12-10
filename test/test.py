# SPDX-License-Identifier: Apache-2.0
"""cocotb test of the protocol emulator through its host SPI link, for RTL and
gate-level simulation (make / make GATES=yes). Standalone: the cycle-exact
comparison against the reference model lives in the main repository
(tb/test_top.py, tb/test_core_lockstep.py); this checks the link, both
memories, the FIFOs, an engine program and a GPIO output on the hardened chip.
"""
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, Timer

HALF_NS = 80                 # SCK 6.25 MHz (R2 allows up to 8 MHz)

# assembled with sw/asm in the main repository
ECHO = [0x80050000, 0x60008000, 0x40010000, 0x80010000]   # pull; out x,32; in x,32; push
ECHO_WRAP = 0 | 3 << 8                                     # EXECCTRL wrap bottom 0, top 3
BLINK = [0xE0030001, 0xE3000001, 0xE5000000]               # set pindirs,1; set pins,1 [3]; set pins,0 [5]
BLINK_WRAP = 65 | 66 << 8


class Spi:
    def __init__(self, dut):
        self.dut = dut
        self.ui = 0b010                                    # CS_n high, SCK low

    def _pins(self, sck=None, cs_n=None, mosi=None):
        for bit, v in ((0, sck), (1, cs_n), (2, mosi)):
            if v is not None:
                self.ui = (self.ui & ~(1 << bit)) | (v << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, tx):
        rx = []
        self._pins(cs_n=0)
        await Timer(HALF_NS, unit="ns")
        for byte in tx:
            v = 0
            for i in range(7, -1, -1):
                self._pins(mosi=(byte >> i) & 1)
                await Timer(HALF_NS, unit="ns")
                self._pins(sck=1)
                await Timer(1, unit="ns")
                v = v << 1 | (int(self.dut.uo_out.value) & 1)
                await Timer(HALF_NS - 1, unit="ns")
                self._pins(sck=0)
            rx.append(v)
        await Timer(HALF_NS, unit="ns")
        self._pins(cs_n=1)
        await Timer(200, unit="ns")
        return rx

    @staticmethod
    def words(ws):
        return [b for w in ws for b in w.to_bytes(4, "big")]

    @staticmethod
    def unpack(bs):
        return [int.from_bytes(bytes(bs[i:i + 4]), "big") for i in range(0, len(bs), 4)]

    async def write_reg(self, addr, *ws):
        await self.xfer([0x01, addr] + self.words(ws))

    async def read_reg(self, addr, n=1):
        return self.unpack((await self.xfer([0x02, addr, 0] + [0] * 4 * n))[3:])

    async def write_imem(self, addr, ws):
        await self.xfer([0x03, addr] + self.words(ws))

    async def read_imem(self, addr, n):
        return self.unpack((await self.xfer([0x04, addr, 0] + [0] * 4 * n))[3:])

    async def write_dmem(self, addr, ws):
        await self.xfer([0x05, addr >> 8, addr & 0xFF] + self.words(ws))

    async def read_dmem(self, addr, n):
        return self.unpack((await self.xfer([0x06, addr >> 8, addr & 0xFF, 0] + [0] * 4 * n))[4:])

    async def tx_push(self, e, ws):
        await self.xfer([0x10 + e] + self.words(ws))

    async def rx_pop(self, e, n):
        return self.unpack((await self.xfer([0x20 + e, 0] + [0] * 4 * n))[2:])


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())   # 50 MHz
    dut.ena.value = 1
    dut.ui_in.value = 0b010
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    assert int(dut.uo_out.value) == 0 and int(dut.uio_oe.value) == 0, "R1: outputs 0 after reset"
    return Spi(dut)


@cocotb.test()
async def test_registers(dut):
    """R2: register write and read-back; the cycle counter runs."""
    spi = await reset(dut)
    await spi.write_reg(0x03, 0x00F0_5A00)
    assert (await spi.read_reg(0x03))[0] == 0x00F0_5A00
    c0, c1 = (await spi.read_reg(0x04))[0], (await spi.read_reg(0x04))[0]
    assert c1 > c0, f"CYCLE {c0} then {c1}"
    await spi.write_reg(0x06, 0o1234567, 0o12345)               # GPIO_OWN, auto-increment
    assert await spi.read_reg(0x06, 2) == [0o1234567, 0o12345]


@cocotb.test()
async def test_memories(dut):
    """R3, R36: IMEM across banks and DMEM across its bank boundary."""
    spi = await reset(dut)
    rng = random.Random(1)
    iw = [rng.getrandbits(32) for _ in range(8)]
    await spi.write_imem(60, iw)
    assert await spi.read_imem(60, 8) == iw
    dw = [rng.getrandbits(32) for _ in range(6)]
    await spi.write_dmem(509, dw)
    assert await spi.read_dmem(509, 6) == dw


@cocotb.test()
async def test_engines(dut):
    """R4, R10: an echo program returns the pushed words; a second engine
    blinks GPIO0 with period 20 clks (4 + 6 instructions of 2 clks)."""
    spi = await reset(dut)
    await spi.write_imem(0, ECHO)
    await spi.write_imem(64, BLINK)
    await spi.write_reg(0x11, ECHO_WRAP)                          # engine 0 EXECCTRL
    await spi.write_reg(0x21, BLINK_WRAP)                         # engine 1 EXECCTRL
    await spi.write_reg(0x23, 1 << 16)                            # engine 1 SET_BASE 0, SET_COUNT 1
    await spi.write_reg(0x24, 64)                                 # engine 1 PC
    await spi.write_reg(0x06, 2)                                  # GPIO0 -> engine 1
    words = [0x12345678, 0xDEADBEEF, 0x0F0F0F0F]
    await spi.tx_push(0, words)
    await spi.write_reg(0x00, 0x3)                                # enable engines 0, 1
    await ClockCycles(dut.clk, 20)
    assert await spi.rx_pop(0, 3) == words
    assert int(dut.uio_oe.value) & 1, "GPIO0 driven"
    levels = []
    for _ in range(100):
        await ClockCycles(dut.clk, 1)
        levels.append(int(dut.uio_out.value) & 1)
    rises = [i for i in range(1, 100) if levels[i] and not levels[i - 1]]
    assert len(rises) >= 4 and all(b - a == 20 for a, b in zip(rises, rises[1:])), rises
