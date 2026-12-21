# Tiny helper to build 32-bit engine words (see src/state_machine.sv for the field map).
A = dict(NOP=0, SET=1, CLR=2, TOGGLE=3, OUT=4, OUT_SHIFT=5, IN=6, LJMP=7)
B = dict(NOP=0, PULL=1, PUSH=2, CNT_LOAD=3, TIMER_SET=4, IRQ=5, PIN_TOGGLE=6, MOV=7)
F = dict(ALWAYS=0, TX_EMPTY=1, RX_EMPTY=2, RX_FULL=3, CNT_ZERO=4, TICK=5,
         SHIFT_EDGE=6, TIMER_RUN=7, PIN0=8, PIN1=9, PIN2=10, PIN3=11, HOST=12)
P = dict(ALWAYS=0, IF_T=1, IF_F=2, IF_F1=3)

# Common LUT2 tables, indexed by {f1, f2}
LUT_F1 = 0b1100       # cond = f1
LUT_NOT_F1 = 0b0011   # cond = !f1
LUT_NOT_F2 = 0b0101   # cond = !f2
LUT_TRUE = 0b1111
LUT_FALSE = 0b0000


def word(a="NOP", a_arg=0, b="NOP", b_arg=0, f1="ALWAYS", f2="ALWAYS",
         lut=LUT_FALSE, pa="ALWAYS", pb="ALWAYS", rel=0):
    return ((A[a] << 29) | (a_arg << 26) | (B[b] << 23) | (b_arg << 20) |
            (F[f1] << 16) | (F[f2] << 12) | (lut << 8) |
            (P[pa] << 6) | (P[pb] << 4) | (rel & 0xF))


def cfg0(in_bank=1, out_bank=1, oe=0, od=0, width=8, sclk_pin=0, cpol=0, cpha=0,
         sample_pin=0, stretch=0):
    return (in_bank | (out_bank << 1) | (oe << 2) | (od << 10) | (width << 18) |
            (sclk_pin << 23) | (cpol << 26) | (cpha << 27) | (sample_pin << 28) |
            (stretch << 31))


def cfg1(divider):
    return divider & 0xFFF
