## How it works

The design is a small programmable protocol engine. A host loads a 32-word program into a 2-slot VLIW state machine, and the engine then drives and samples pins to emulate serial protocols such as UART, SPI (modes 0 to 3) and I2C.

Each instruction word holds two slots that run in the same clock. Slots can be predicated on flags, branch on a LUT2 condition, and control a timer that can act as a hardware serial clock (with CPOL/CPHA and auto-stop). A shift register with a counter moves data in and out of the pins.

The host talks to the engine through a serial interface:

- **Program/config load:** while `load_en` (ui[0]) is high, the host shifts 34 x 32 bits MSB first on `load_data` (ui[1]): 32 program words, then CFG0 and CFG1. The engine is held at PC 0 while loading and starts when `load_en` falls.
- **TX link:** `tx_en` / `tx_data` (ui[2], ui[3]) send words into a TX FIFO, which the engine reads with PULL. `tx_full` (uo[1]) reports a full FIFO.
- **RX link:** the engine writes words into an RX FIFO with PUSH. `rx_not_empty` (uo[2]) shows data is waiting, and the host reads it with `rx_en` (ui[5]), receiving bits on `rx_data` (uo[3]) qualified by `rx_valid` (uo[4]).
- **Interrupt:** the engine can raise `irq` (uo[0]); the host clears it with `irq_ack` (ui[4]).

Protocol pins are selected by the config: the engine can use ui[6..7] / uo[5..7] or the bidirectional uio pins, with per-pin open-drain support for I2C.

## How to test

Run the cocotb testbench in `test/` (`make`). It loads programs for UART TX, SPI modes 0 to 3 and an I2C-style single clock pulse with long jump and IRQ, and checks the waveforms on the pins.

On hardware, clock the design at 10 MHz, load a program over `load_en` / `load_data`, feed data through the TX link and read results from the RX link.

## External hardware

None required. Any UART, SPI or I2C device can be attached to the uio pins to exercise the emulated protocol.
