/*
 * VLIW protocol engine (ISA of 21 Dec 2026, see docs/engine-notes.md)
 *
 * One 32-bit word per clock. Each word has:
 *   slot A (pin / flow op), slot B (data / control op),
 *   a LUT2 condition (2 flag selects + 4-bit truth table),
 *   a predicate per slot and a relative branch target.
 *
 *   31:29 A op   28:26 A arg   25:23 B op   22:20 B arg
 *   19:16 f1 sel 15:12 f2 sel  11:8 LUT2    7:6 pred A   5:4 pred B   3:0 rel target
 *
 * The condition is computed once per clock and feeds both the branch
 * and the predicates. Everything is single-cycle: decode, condition,
 * slot actions and the next PC all settle in one clock.
 */

`default_nettype none

module state_machine #(
    parameter int DATA_W = 8              // shifter and FIFO entry width
) (
    input  logic              clk,
    input  logic              rst_n,      // engine reset (low = held at PC 0)

    // Instruction memory write port (from the serial loader)
    input  logic              imem_we,
    input  logic [4:0]        imem_waddr,
    input  logic [31:0]       imem_wdata,

    // Config (static while running)
    input  logic [4:0]        cfg_width,      // shift width, 1..16 (CNT_LOAD 0 / PULL reload value)
    input  logic [11:0]       cfg_divider,    // timer period in clocks (0 and 1 both mean every clock)
    input  logic [2:0]        cfg_sclk_pin,   // which output pin the hardware serial clock drives
    input  logic              cfg_cpol,       // serial clock idle level
    input  logic              cfg_cpha,       // 0: sample on leading edge, 1: sample on trailing edge
    input  logic [2:0]        cfg_sample_pin, // input pin captured by the sample flop (MISO / SDA)
    input  logic              cfg_stretch_en, // hold the timer while the clock pin reads back low (I2C)

    // Pins, already bank-selected by the top level
    input  logic [7:0]        pins_in,        // raw (async) inputs of the input bank
    output logic [7:0]        pins_out,       // registered pin values for the output bank

    // TX FIFO (host -> engine), first-word-fall-through
    input  logic [DATA_W-1:0] tx_rd_data,
    input  logic              tx_empty,
    output logic              tx_rd_en,

    // RX FIFO (engine -> host)
    output logic [DATA_W-1:0] rx_wr_data,
    output logic              rx_wr_en,
    input  logic              rx_empty,
    input  logic              rx_full,

    // Host handshake
    input  logic              host_ack,       // irq_ack pin (async), doubles as "host start"
    output logic              irq
);

// ---------------------------------------------------------------------------
// Opcodes
// ---------------------------------------------------------------------------
localparam logic [2:0] A_NOP = 3'd0, A_SET = 3'd1, A_CLR = 3'd2, A_TOGGLE = 3'd3,
                       A_OUT = 3'd4, A_OUT_SHIFT = 3'd5, A_IN = 3'd6, A_LJMP = 3'd7;

localparam logic [2:0] B_NOP = 3'd0, B_PULL = 3'd1, B_PUSH = 3'd2, B_CNT_LOAD = 3'd3,
                       B_TIMER_SET = 3'd4, B_IRQ = 3'd5, B_PIN_TOGGLE = 3'd6, B_MOV = 3'd7;

// Predicate encodings
localparam logic [1:0] P_ALWAYS = 2'b00, P_IF_T = 2'b01, P_IF_F = 2'b10, P_IF_F1 = 2'b11;

// Flag numbers (what f1 sel / f2 sel pick)
localparam int F_ALWAYS     = 0;
localparam int F_TX_EMPTY   = 1;
localparam int F_RX_EMPTY   = 2;
localparam int F_RX_FULL    = 3;
localparam int F_CNT_ZERO   = 4;
localparam int F_TICK       = 5;
localparam int F_SHIFT_EDGE = 6;
localparam int F_TIMER_RUN  = 7;
localparam int F_PIN0       = 8;   // 8..11 = input-bank pins 0..3 (synchronised)
localparam int F_HOST       = 12;  // irq_ack / host start (synchronised)
                                   // 13..15 spare, read as 0

// ---------------------------------------------------------------------------
// Instruction memory: 32 x 32 flops, no reset (saves area; the host
// always loads all 32 words). Written only by the loader.
// ---------------------------------------------------------------------------
logic [31:0] imem [32];

always_ff @(posedge clk) begin
    if (imem_we) imem[imem_waddr] <= imem_wdata;
end

// ---------------------------------------------------------------------------
// Architectural state
// ---------------------------------------------------------------------------
logic [4:0]        pc;
logic [DATA_W-1:0] shifter;
logic [4:0]        cnt;          // shift counter, auto-decrements on every shift
logic              sample_ff;    // captures cfg_sample_pin on the sampling edge
logic              irq_q;

// Timer / hardware serial clock
logic [11:0]       div_cnt;
logic              timer_run;
logic              clk_mode;     // 1 = each tick toggles pins_out[cfg_sclk_pin]

// ---------------------------------------------------------------------------
// Input synchronisers: 2 flops on every input-bank pin and on host_ack,
// so flags never see a metastable value.
// ---------------------------------------------------------------------------
logic [7:0] pin_s1, pin_sync;
logic       ack_s1, ack_sync;

always_ff @(posedge clk) begin
    pin_s1   <= pins_in;
    pin_sync <= pin_s1;
    ack_s1   <= host_ack;
    ack_sync <= ack_s1;
end

// ---------------------------------------------------------------------------
// Timer tick and serial clock edges
// ---------------------------------------------------------------------------
logic sclk_level, leading, stretch_hold, tick, sample_edge, shift_edge;
logic [11:0] div_reload;

assign div_reload = (cfg_divider > 12'd1) ? cfg_divider - 12'd1 : '0;
assign sclk_level = pins_out[cfg_sclk_pin];
// The next toggle leaves idle when the clock is currently at its idle level.
assign leading    = (sclk_level == cfg_cpol);
// I2C clock stretching: we have released SCL (it is high) but the line still
// reads low, so a target is holding it. Freeze the divider until it rises.
assign stretch_hold = cfg_stretch_en && clk_mode && sclk_level && !pin_sync[cfg_sclk_pin];

assign tick        = timer_run && (div_cnt == '0) && !stretch_hold;
// CPHA = 0 samples on the leading edge, CPHA = 1 on the trailing edge.
// The other edge is the shift edge, which programs wait on via F_SHIFT_EDGE.
assign sample_edge = tick && clk_mode && (leading != cfg_cpha);
assign shift_edge  = tick && clk_mode && (leading == cfg_cpha);

// ---------------------------------------------------------------------------
// Decode
// ---------------------------------------------------------------------------
logic [31:0] instr;
logic [2:0]  a_op, a_arg, b_op, b_arg;
logic [3:0]  f1_sel, f2_sel, lut, rel;
logic [1:0]  pred_a, pred_b;

assign instr  = imem[pc];
assign a_op   = instr[31:29];
assign a_arg  = instr[28:26];
assign b_op   = instr[25:23];
assign b_arg  = instr[22:20];
assign f1_sel = instr[19:16];
assign f2_sel = instr[15:12];
assign lut    = instr[11:8];
assign pred_a = instr[7:6];
assign pred_b = instr[5:4];
assign rel    = instr[3:0];

// ---------------------------------------------------------------------------
// Flags and LUT2 condition
// ---------------------------------------------------------------------------
logic [15:0] flags;
logic        f1, f2, cond;

always_comb begin
    flags               = '0;
    flags[F_ALWAYS]     = 1'b1;
    flags[F_TX_EMPTY]   = tx_empty;
    flags[F_RX_EMPTY]   = rx_empty;
    flags[F_RX_FULL]    = rx_full;
    flags[F_CNT_ZERO]   = (cnt == '0);
    flags[F_TICK]       = tick;
    flags[F_SHIFT_EDGE] = shift_edge;
    flags[F_TIMER_RUN]  = timer_run;
    flags[F_PIN0 +: 4]  = pin_sync[3:0];
    flags[F_HOST]       = ack_sync;
end

assign f1   = flags[f1_sel];
assign f2   = flags[f2_sel];
assign cond = lut[{f1, f2}];     // truth table indexed by {f1, f2}: lut[3] is f1=1, f2=1

// A slot fires when its predicate allows it. "if F1" (the old reserved
// code 11) fires on f1 alone, so a self-loop can branch on one thing
// (cnt != 0) and act on another (tick) in the same word.
function automatic logic pred_ok(input logic [1:0] p, input logic c, input logic flag1);
    case (p)
        P_ALWAYS: pred_ok = 1'b1;
        P_IF_T:   pred_ok = c;
        P_IF_F:   pred_ok = !c;
        default:  pred_ok = flag1;   // P_IF_F1
    endcase
endfunction

logic fire_a, fire_b;
assign fire_a = pred_ok(pred_a, cond, f1);
assign fire_b = pred_ok(pred_b, cond, f1);

// ---------------------------------------------------------------------------
// Next PC: the branch is taken when cond is true, else PC + 1.
// LJMP uses {A arg, rel[1:0]} as a 5-bit absolute address (rel[3:2] spare).
// ---------------------------------------------------------------------------
logic [4:0] pc_next;

always_comb begin
    if (!cond)               pc_next = pc + 5'd1;
    else if (a_op == A_LJMP) pc_next = {a_arg, rel[1:0]};
    else                     pc_next = pc + {rel[3], rel};   // sign-extend -8..+7
end

// ---------------------------------------------------------------------------
// Slot actions
// ---------------------------------------------------------------------------
logic [7:0]        pins_next;
logic [DATA_W-1:0] shifter_next;
logic [4:0]        cnt_next;
logic              shifted, do_pull;

assign do_pull = fire_b && (b_op == B_PULL) && !tx_empty;   // PULL on empty is a no-op

always_comb begin
    pins_next    = pins_out;
    shifter_next = shifter;
    cnt_next     = cnt;
    shifted      = 1'b0;

    // ---- Slot B pin op first, so slot A wins if both touch the same pin ----
    if (fire_b && b_op == B_PIN_TOGGLE) pins_next[b_arg] = !pins_out[b_arg];

    // ---- Slot A ----
    if (fire_a) begin
        case (a_op)
            A_SET:    pins_next[a_arg] = 1'b1;
            A_CLR:    pins_next[a_arg] = 1'b0;
            A_TOGGLE: pins_next[a_arg] = !pins_out[a_arg];
            A_OUT:    pins_next[a_arg] = shifter[DATA_W-1];
            A_OUT_SHIFT: begin
                // Drive the current top bit, then shift left and insert the
                // bit the sample flop caught on the last sampling edge. This is
                // what lets one shifter do full-duplex SPI with one shift per bit.
                pins_next[a_arg] = shifter[DATA_W-1];
                shifter_next     = {shifter[DATA_W-2:0], sample_ff};
                shifted          = 1'b1;
            end
            A_IN: begin
                shifter_next = {shifter[DATA_W-2:0], pin_sync[a_arg]};
                shifted      = 1'b1;
            end
            default: ;                                 // NOP, LJMP
        endcase
    end

    // ---- PULL wins over a shift in the same word: new data is not shifted ----
    if (do_pull) shifter_next = tx_rd_data;

    // ---- Counter: PULL / CNT_LOAD reload it, shifts decrement (saturating) ----
    if (do_pull)
        cnt_next = cfg_width;
    else if (fire_b && b_op == B_CNT_LOAD)
        cnt_next = (b_arg == 3'd0) ? cfg_width : {2'b00, b_arg};
    else if (shifted && cnt != '0)
        cnt_next = cnt - 5'd1;

    // ---- The hardware serial clock owns its pin on tick cycles ----
    if (tick && clk_mode) pins_next[cfg_sclk_pin] = !sclk_level;
end

// FIFO strobes. PUSH sends the shifter as it is this clock (before any
// shift in the same word); the FIFO drops it if full.
assign tx_rd_en   = do_pull;
assign rx_wr_en   = fire_b && (b_op == B_PUSH);
assign rx_wr_data = shifter;
assign irq        = irq_q;

// ---------------------------------------------------------------------------
// State update
// ---------------------------------------------------------------------------
always_ff @(posedge clk) begin
    if (!rst_n) begin
        pc        <= '0;
        pins_out  <= '1;            // all pins high: open-drain released, UART/CS idle
        shifter   <= '0;
        cnt       <= '0;
        sample_ff <= 1'b0;
        irq_q     <= 1'b0;
        div_cnt   <= '0;
        timer_run <= 1'b0;
        clk_mode  <= 1'b0;
    end else begin
        pc       <= pc_next;
        pins_out <= pins_next;
        shifter  <= shifter_next;
        cnt      <= cnt_next;

        // Sample flop: catch the (synchronised) pin value at the sampling edge.
        if (sample_edge) sample_ff <= pin_sync[cfg_sample_pin];

        // IRQ: set by the IRQ op, cleared by the host ack (set wins).
        if (fire_b && b_op == B_IRQ) irq_q <= 1'b1;
        else if (ack_sync)           irq_q <= 1'b0;

        // ---- Timer ----
        if (fire_b && b_op == B_TIMER_SET) begin
            // arg[0]: 1 = start/reload, 0 = stop.  arg[1]: 1 = serial clock mode.
            // The first tick comes one full period after TIMER_SET.
            timer_run <= b_arg[0];
            clk_mode  <= b_arg[1];
            div_cnt   <= div_reload;
        end else if (timer_run && !stretch_hold) begin
            div_cnt <= (div_cnt == '0) ? div_reload : div_cnt - 12'd1;

            // Auto-stop (clock mode only): a trailing edge (back to idle) while
            // cnt == 0 is the last edge of the frame, so the clock rests idle.
            // Starting the clock with cnt == 0 gives exactly one pulse, which
            // is the I2C ACK / 9th clock.
            if (tick && clk_mode && !leading && cnt == '0) timer_run <= 1'b0;
        end
    end
end

endmodule
