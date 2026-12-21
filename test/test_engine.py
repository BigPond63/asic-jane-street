# SPDX-License-Identifier: Apache-2.0
# Smoke tests for the VLIW engine: UART TX, SPI (all 4 modes, full duplex),
# the single-pulse "9th clock" for I2C ACK, LJMP and IRQ/ack.
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

from asm import word, cfg0, cfg1, LUT_F1, LUT_NOT_F1, LUT_NOT_F2, LUT_TRUE

LOAD_EN, LOAD_DATA, TX_EN, TX_DATA, IRQ_ACK, RX_EN = (1 << i for i in range(6))
SELF_LOOP = word(lut=LUT_TRUE, rel=0)


async def reset(dut):
    dut._log.info("reset")
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1


async def load(dut, program, c0, c1):
    words = list(program) + [SELF_LOOP] * (32 - len(program)) + [c0, c1]
    for w in words:
        for i in range(31, -1, -1):
            dut.ui_in.value = LOAD_EN | (LOAD_DATA if (w >> i) & 1 else 0)
            await ClockCycles(dut.clk, 1)
    dut.ui_in.value = 0          # engine starts at PC 0


async def send_tx(dut, byte):
    for i in range(7, -1, -1):
        dut.ui_in.value = TX_EN | (TX_DATA if (byte >> i) & 1 else 0)
        await ClockCycles(dut.clk, 1)
    dut.ui_in.value = 0


async def read_rx(dut, timeout=2000):
    for _ in range(timeout):
        await FallingEdge(dut.clk)
        if int(dut.uo_out.value) & 0b100:      # rx_not_empty
            break
    else:
        raise AssertionError("RX FIFO stayed empty")
    dut.ui_in.value = RX_EN
    await ClockCycles(dut.clk, 1)
    dut.ui_in.value = 0
    bits = []
    while len(bits) < 8:
        await FallingEdge(dut.clk)
        uo = int(dut.uo_out.value)
        if uo & 0b10000:                        # rx_valid
            bits.append((uo >> 3) & 1)
    return int("".join(map(str, bits)), 2)


def rev8(x):
    return int(f"{x:08b}"[::-1], 2)


@cocotb.test()
async def test_uart_tx(dut):
    """UART TX 8N1 on uio[0]: 1-word bit loop using the "if F1" predicate."""
    DIV = 4
    prog = [
        word("SET", 0, f1="TX_EMPTY", lut=LUT_F1, rel=0),            # 0: idle high, wait for data
        word(b="PULL"),                                              # 1: shifter <- byte, cnt <- 8
        word("CLR", 0, "TIMER_SET", 1),                              # 2: start bit, start timer
        word("OUT_SHIFT", 0, f1="TICK", f2="CNT_ZERO",               # 3: on tick send a bit,
             lut=LUT_NOT_F2, pa="IF_F1", rel=0),                     #    loop while cnt != 0
        word("SET", 0, f1="TICK", lut=LUT_NOT_F1, pa="IF_F1", rel=0),  # 4: stop bit on next tick
        word(f1="TICK", lut=LUT_NOT_F1, rel=0),                      # 5: hold stop bit one period
        word("LJMP", 0, "TIMER_SET", 0, lut=LUT_TRUE, rel=0),        # 6: stop timer, back to 0
    ]
    await reset(dut)
    await load(dut, prog, cfg0(oe=0x01, width=8), cfg1(DIV))
    await ClockCycles(dut.clk, 5)
    byte = 0xA5
    await send_tx(dut, rev8(byte))      # shifter is MSB-first, UART is LSB-first

    line = []
    for _ in range(200):
        await FallingEdge(dut.clk)
        line.append(int(dut.uio_out.value) & 1)
    start = line.index(0)
    # every bit lasts exactly DIV clocks
    sample = [line[start + DIV * k + DIV // 2] for k in range(10)]
    assert sample[0] == 0, "start bit"
    data = sum(b << i for i, b in enumerate(sample[1:9]))
    assert data == byte, f"got {data:#04x}"
    assert sample[9] == 1, "stop bit"
    assert all(line[start + k] == 0 for k in range(DIV)), "start bit length"


async def spi_slave(dut, cpol, cpha, tx_byte, result):
    """Behavioural SPI target: SCLK uio[0], MOSI uio[1], CS uio[2], MISO uio_in[3]."""
    def pins():
        v = int(dut.uio_out.value)
        return v & 1, (v >> 1) & 1, (v >> 2) & 1

    def drive(bit):
        dut.uio_in.value = bit << 3

    sclk, _, cs = pins()
    rx, out_idx, edges = 0, 0, 0
    while True:
        await FallingEdge(dut.clk)
        new_sclk, mosi, new_cs = pins()
        if cs and not new_cs:                      # CS fell
            out_idx = 0
            if cpha == 0:
                drive((tx_byte >> 7) & 1); out_idx = 1
        if not new_cs and new_sclk != sclk:
            edges += 1
            leading = (sclk == cpol)
            if leading != bool(cpha):              # sample edge
                rx = ((rx << 1) | mosi) & 0xFF
            elif out_idx < 8:                      # shift edge
                drive((tx_byte >> (7 - out_idx)) & 1); out_idx += 1
        if not cs and new_cs:                      # CS rose: done
            result.update(rx=rx, edges=edges, idle=new_sclk)
            return
        sclk, cs = new_sclk, new_cs


async def run_spi(dut, cpol, cpha):
    prog = [
        word("SET" if cpol else "CLR", 0),                           # 0: SCLK to idle level
        word("SET", 2, f1="TX_EMPTY", lut=LUT_F1, rel=0),            # 1: CS high, wait for data
        word("CLR", 2, "PULL"),                                      # 2: CS low, load byte, cnt=8
        # 3: CPHA 0 presents bit 7 before the first edge (pre-shift)
        word("OUT_SHIFT" if cpha == 0 else "NOP", 1, "TIMER_SET", 3),
        word("OUT_SHIFT", 1, f1="SHIFT_EDGE", f2="CNT_ZERO",          # 4: 1 word per bit
             lut=LUT_NOT_F2, pa="IF_F1", rel=0),
        word("OUT_SHIFT", 1, f1="TIMER_RUN", lut=LUT_F1, pa="IF_F", rel=0),  # 5: when clock stops,
                                                                     #    shift in the last sample
        word("SET", 2, "PUSH", lut=LUT_TRUE, rel=-5),                # 6: CS high, push, back to 1
    ]
    await reset(dut)
    await load(dut, prog, cfg0(oe=0b0111, width=8, sclk_pin=0, cpol=cpol, cpha=cpha,
                               sample_pin=3), cfg1(8))
    result = {}
    slave = cocotb.start_soon(spi_slave(dut, cpol, cpha, 0x3C, result))
    await ClockCycles(dut.clk, 10)
    await send_tx(dut, 0xA6)
    got = await read_rx(dut)
    await slave
    assert result["rx"] == 0xA6, f"target got {result['rx']:#04x}"
    assert got == 0x3C, f"host got {got:#04x}"
    assert result["edges"] == 16, f"{result['edges']} SCLK edges"
    assert result["idle"] == cpol, "SCLK not idle at end"


@cocotb.test()
async def test_spi_mode0(dut):
    await run_spi(dut, 0, 0)


@cocotb.test()
async def test_spi_mode1(dut):
    await run_spi(dut, 0, 1)


@cocotb.test()
async def test_spi_mode2(dut):
    await run_spi(dut, 1, 0)


@cocotb.test()
async def test_spi_mode3(dut):
    await run_spi(dut, 1, 1)


@cocotb.test()
async def test_single_pulse_ljmp_irq(dut):
    """cnt == 0 + TIMER_SET clock gives one open-drain SCL pulse (I2C 9th clock)."""
    prog = [
        word("LJMP", 2, lut=LUT_TRUE, rel=1),                        # 0: jump to 9 = {2, 01}
    ] + [SELF_LOOP] * 8 + [
        word("SET", 0),                                              # 9: release SCL (idle high)
        word(b="TIMER_SET", b_arg=3),                                # 10: clock with cnt == 0
        word(f1="TIMER_RUN", lut=LUT_F1, rel=0),                     # 11: wait for auto-stop
        word(b="IRQ"),                                               # 12: tell the host
    ]
    await reset(dut)
    await load(dut, prog, cfg0(oe=0, od=0x01, cpol=1, cpha=1), cfg1(3))
    pulled_low, oe = 0, 0
    for _ in range(60):
        await FallingEdge(dut.clk)
        new_oe = int(dut.uio_oe.value) & 1
        if new_oe and not oe:
            pulled_low += 1
            assert int(dut.uio_out.value) & 1 == 0, "open-drain must drive 0"
        oe = new_oe
    assert pulled_low == 1, f"{pulled_low} pulses"
    assert oe == 0, "SCL must end released"
    assert int(dut.uo_out.value) & 1, "IRQ should be set"
    dut.ui_in.value = IRQ_ACK
    await ClockCycles(dut.clk, 4)
    dut.ui_in.value = 0
    await FallingEdge(dut.clk)
    assert int(dut.uo_out.value) & 1 == 0, "IRQ should clear on ack"
