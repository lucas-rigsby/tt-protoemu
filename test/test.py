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

# sw/protocols/{uart_tx, spi_controller, i2c_controller}, assembled at addresses 0, 64 and 128:
# (words, EXECCTRL)
UART_TX = ([
    0xE0000001, 0xE0020007, 0x80050000, 0xA0048400, 0xE0010007, 0x20068000, 0xE0000000,
    0x20068000, 0x60000001, 0x00010007, 0x20068000, 0xE0000001, 0x20068000], 0x00000C02)
SPI_CTRL = ([
    0xE0030003, 0x60000001, 0x40080001], 0x00204241)
I2C_CTRL = ([
    0x80050000, 0x60008001, 0x0000808A, 0xA0048600, 0xE0830000, 0x20068000, 0x20068000,
    0xE0030001, 0x20068000, 0x20068000, 0x60010001, 0xA003AC00, 0xE0010007, 0x608A0001,
    0x20068000, 0xA0810400, 0x20068000, 0x20068000, 0xA0890400, 0x20068000, 0x0001008D,
    0xE0030000, 0x20068000, 0xA0810400, 0x20068000, 0x40000001, 0x80010000, 0x20068000,
    0xA0890400, 0x20068000, 0x00018080, 0xE0030001, 0x20068000, 0xA0810400, 0x20068000,
    0x20068000, 0xE0030000, 0x20068000, 0x00000080], 0x0320A680)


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
    blinks GPIO0 with a period of 10 instructions = 40 clks (16 high, 24 low)."""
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
    for _ in range(400):
        await ClockCycles(dut.clk, 1)
        levels.append(int(dut.uio_out.value) & 1)
    rises = [i for i in range(1, 400) if levels[i] and not levels[i - 1]]
    assert len(rises) >= 9 and all(b - a == 40 for a, b in zip(rises, rises[1:])), rises


class I2CTarget:
    """Open-drain target at address 0x50 that ACKs, clocked once per clk."""
    def __init__(self):
        self.scl = self.sda = 1
        self.low = False                     # target pulls SDA low
        self.n = None                        # bits seen in this byte (None: bus idle)
        self.byte = 0
        self.log = []

    def step(self, scl, sda):
        if self.scl and scl and self.sda != sda:
            self.log.append("STOP" if sda else "START")
            self.n, self.byte = (None if sda else 0), 0
        elif self.n is not None and scl and not self.scl:
            if self.n < 8:
                self.byte = self.byte << 1 | sda
            self.n += 1
        elif self.n is not None and self.scl and not scl:
            if self.n == 8:
                self.log.append(self.byte)
                self.low = len(self.log) != 2 or self.byte == 0x50 << 1
            elif self.n == 9:
                self.low, self.n, self.byte = False, 0, 0
        self.scl, self.sda = scl, sda


@cocotb.test()
async def test_protocols(dut):
    """T4, R15, R16, R18, R20: UART TX, SPI controller and I2C controller run at the
    same time on engines 0-2, and each is decoded at the pins."""
    spi = await reset(dut)
    # GPIO8 UART TX; GPIO9 MOSI, GPIO10 SCK, GPIO14 MISO (looped to MOSI); GPIO0 SDA, GPIO1 SCL
    autoshift = 0b11 | 8 << 4 | 8 << 10      # SPI: autopush, autopull, MSB first, 8 bits
    for e, (prog, period, shift, pins) in enumerate((
            (UART_TX, 434 << 8 | 7, 0x0C, 8 | 1 << 5 | 8 << 11 | 1 << 16),
            (SPI_CTRL, 0, autoshift, 9 | 1 << 5 | 9 << 11 | 2 << 16 | 14 << 20 | 10 << 25),
            (I2C_CTRL, 125 << 8, 0, 0 | 1 << 5 | 0 << 11 | 1 << 16 | 0 << 20 | 1 << 25))):
        words, execctrl = prog
        await spi.write_imem(64 * e, words)
        await spi.write_reg(0x11 + 16 * e, execctrl, shift, pins, 64 * e)   # EXECCTRL .. PC
        await spi.write_reg(0x1C + 16 * e, period)
    await spi.write_reg(0x06, 3 | 3 << 3 | 1 << 24 | 2 << 27, 2)            # GPIO_OWN0, GPIO_OWN1
    uart, i2c, sck, bits = [], I2CTarget(), 0, []
    done = False

    async def pins_monitor():
        nonlocal sck
        while not done:
            await ClockCycles(dut.clk, 1)
            await Timer(5, unit="ns")
            o, oe = int(dut.uo_out.value), int(dut.uio_oe.value)
            uart.append(o >> 2 & 1)
            mosi, s = o >> 3 & 1, o >> 4 & 1
            if s and not sck:
                bits.append((len(uart), mosi))
            sck = s
            spi.ui = spi.ui & ~8 | mosi << 3                                 # MISO = MOSI
            dut.ui_in.value = spi.ui
            assert not int(dut.uio_out.value) & 3, "open drain: only ever driven low"
            scl = not oe & 2
            i2c.step(int(scl), int(not oe & 1 and not i2c.low))
            dut.uio_in.value = int(scl) << 1 | int(not oe & 1 and not i2c.low)

    dut.uio_in.value = 3
    mon = cocotb.start_soon(pins_monitor())
    await spi.write_reg(0x00, 0x7)
    await ClockCycles(dut.clk, 40)                                           # outputs idle
    uart.clear()
    bits.clear()
    i2c.log.clear()
    await spi.tx_push(2, [1 << 31 | 0xA0 << 22, 1 << 30 | 0x12 << 22])       # START 0x50+W; 0x12 STOP
    await spi.tx_push(0, [0x55])
    await spi.tx_push(1, [0xA5 << 24])
    await ClockCycles(dut.clk, 11500)
    done = True
    await mon

    # UART: 115 200 baud, 8N1, every edge less than one turn (4 clks) from ideal
    start = uart.index(0)
    edges = [i - start for i in range(start, len(uart)) if uart[i] != uart[i - 1]]
    assert len(edges) == 10, edges
    assert all(abs(t - k * 434.027) < 4 for k, t in enumerate(edges)), edges
    # SPI: 0xA5 MSB first, SCK period 8 clks, looped back into the RX FIFO
    assert [b for _, b in bits] == [1, 0, 1, 0, 0, 1, 0, 1], bits
    assert {b[0] - a[0] for a, b in zip(bits, bits[1:])} == {8}, bits
    assert [w & 0xFF for w in await spi.rx_pop(1, 1)] == [0xA5]
    # I2C: START, address + W, data, STOP, and both bytes ACKed
    assert i2c.log == ["START", 0xA0, 0x12, "STOP"], i2c.log
    assert await spi.rx_pop(2, 2) == [0, 0]
