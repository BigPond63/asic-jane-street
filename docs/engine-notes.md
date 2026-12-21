# VLIW engine RTL: implementation choices (21 Dec 2026)

Implements `isa-current-2026-12-21.md`. Where the spec was open, these are the choices made. All are easy to change.

## Spec fix needed for the 1-word loops
- With one condition feeding both the branch and the predicates, the UART/SPI "act on tick, loop while cnt != 0" word can't be written: the self-loop needs cond = (cnt != 0), but then "if T" fires every cycle, not just on ticks.
- **Choice:** the reserved predicate code `11` now means **"fire if f1"** (raw flag 1, not the LUT2 result). The branch uses LUT2, the action uses f1. No extra bits.

## Open items from the spec
| Item | Choice |
|---|---|
| I2C 9th clock | Starting the clock with **cnt == 0 gives exactly one pulse** (auto-stop on the next return to idle). No shift width > 8 needed. Read ACK from the pin flag or the sample flop. |
| Timer divider | **12 bits** (period in clocks; 0 and 1 mean every clock). Reaches 9600 baud at 10 MHz. |
| PIN_TOGGLE vs hardware SCLK | **Kept.** The timer owns the SCLK pin only on tick cycles; SET/CLR/TOGGLE/PIN_TOGGLE drive it while the clock is stopped (e.g. I2C stop condition). |
| MOV | **Not implemented** (decodes as NOP). |
| LJMP target | `{A arg, rel[1:0]}`; rel[3:2] spare. |
| Clock stretching | `stretch_en` config bit freezes the divider while SCL is released but reads low. |

## Other behaviour
- **TIMER_SET arg:** bit0 = run (0 stops), bit1 = serial clock mode. First tick is one full period after TIMER_SET.
- **Auto-stop** only in clock mode: a trailing edge (back to idle) while cnt == 0 stops the timer.
- **New flags:** 6 = SHIFT_EDGE (clock-mode tick on the non-sampling edge), 7 = TIMER_RUN. 13–15 read 0.
- **CPHA:** 0 samples on the leading edge, 1 on the trailing edge. The sample flop captures `sample pin` on the sampling edge; OUT+SHIFT inserts it.
- **SPI end:** after the bit loop, one more OUT+SHIFT once the clock stops inserts the last sample (9 shifts per byte, both CPHA). CPHA 0 also does one OUT+SHIFT before starting the clock to present bit 7.
- **Priorities:** PULL beats a shift in the same word; slot A beats slot B on the same pin; the hardware clock beats both on its pin.
- **CNT_LOAD arg:** 0 loads the config width, 1–7 loads that value. PULL also reloads the config width. Shifts saturate at 0.
- **Underflow / overflow:** PULL on empty TX is a no-op; PUSH on full RX is dropped. No sticky error bits yet.
- **Pins reset high** (open-drain released, UART/CS idle).
- **Bit order:** the shifter is MSB-first. UART is LSB-first, so the host bit-reverses (a config bit could do this in hardware later).
- **Sync latency:** inputs are 2-flop synchronised, so keep the divider at 4 or more for full-duplex SPI.
- **Load order:** 32 program words, then CFG0, then CFG1 (34 x 32 bits, MSB first). The engine is held at PC 0 while load_en is high and starts when it falls. FIFOs reset only with rst_n.

## Area (Yosys generic synth, not the PDK)
About 3,600 cells and 1,270 flops; the 32x32 instruction memory is 1,024 of those flops.
