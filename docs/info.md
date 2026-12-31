## How it works

Chimera is a programmable protocol emulator. Four engines run small programs
(a 32-bit, PIO-like instruction set with deadlines, CRC, bit stuffing and
pattern waits) out of SRAM instruction memory: 4 banks of 64 instructions, each
bank two `RM_IHPSG13_1P_64x16_c2` macros. Each engine has a 4-word TX and a
4-word RX FIFO (or one of 8 words), and two `RM_IHPSG13_1P_512x32_c2_bm_bist` macros hold 1024 words of data
memory for recording and replay. Engines drive and sample 19 GPIOs with
cycle-exact timing. They share one datapath: each runs one instruction every 4
clocks, or two of them every 2 clocks in fast mode. The same chip speaks UART, SPI, I2C, CAN, LIN, JTAG,
SWD, PS/2, 1-Wire, WS2812, DMX, DALI, IR, I2S, MIDI, CEC and more, depending
on the program loaded.

A host loads programs and moves data over an SPI target link (mode 0, MSB
first, up to 8 MHz):

| Command | Bytes |
|---------|-------|
| WRITE_REG | `01 addr d0..d3 [...]` |
| READ_REG | `02 addr dummy` then 4 bytes per word |
| WRITE_IMEM | `03 addr i0..i3 [...]` |
| READ_IMEM | `04 addr dummy` then 4 bytes per word |
| WRITE_DMEM | `05 addr_hi addr_lo w0..w3 [...]` |
| READ_DMEM | `06 addr_hi addr_lo dummy` then 4 bytes per word |
| TX_PUSH | `10+e w0..w3 [...]` |
| RX_POP | `20+e dummy` then 4 bytes per word |

Addresses increment after each word. The register map, instruction set and
specification are in the project repository.

## How to test

Reset, then over SPI: write a program to instruction memory, configure the
engine (wrap, pins, clock divider), give it pins with GPIO_OWN, push data and
enable it with CTRL. For example, `01 03 00 F0 5A 00` writes register 0x03,
and `02 04 00` followed by 4 bytes reads the cycle counter.

## External hardware

A microcontroller (for example the demo board's RP2350) as the SPI host. The
GPIOs connect to whatever device the loaded program talks to.
