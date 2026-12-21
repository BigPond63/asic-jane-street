/*
 * Serial host interface (1 bit per clock on each link, MSB first)
 *
 *  Loader   : load_en high, load_data shifts in 34 x 32-bit words:
 *             words 0..31 -> instruction memory, word 32 -> CFG0, word 33 -> CFG1.
 *             The engine is held in reset while load_en is high.
 *  TX link  : tx_en high, tx_data shifts in DATA_W bits -> one TX FIFO write.
 *             Dropping tx_en mid-word discards the partial word.
 *  RX link  : while rx_en is high and the RX FIFO has data, one entry is popped
 *             and shifted out on rx_data for DATA_W clocks with rx_valid high.
 *
 * CFG0: [0] in_bank (0 = ui, 1 = uio)   [1] out_bank (0 = uo, 1 = uio)
 *       [9:2] uio_oe   [17:10] uio open-drain   [22:18] shift width (1..16)
 *       [25:23] sclk pin   [26] CPOL   [27] CPHA   [30:28] sample pin   [31] stretch_en
 * CFG1: [11:0] timer divider   [31:12] reserved
 */

`default_nettype none

module host_if #(
    parameter int DATA_W = 8
) (
    input  logic              clk,
    input  logic              rst_n,

    // Program / config loader
    input  logic              load_en,
    input  logic              load_data,
    output logic              imem_we,
    output logic [4:0]        imem_waddr,
    output logic [31:0]       imem_wdata,
    output logic [31:0]       cfg0,
    output logic [31:0]       cfg1,

    // Host -> TX FIFO
    input  logic              tx_en,
    input  logic              tx_data,
    output logic              tx_wr_en,
    output logic [DATA_W-1:0] tx_wr_data,

    // RX FIFO -> host
    input  logic              rx_en,
    input  logic [DATA_W-1:0] rx_rd_data,
    input  logic              rx_empty,
    output logic              rx_rd_en,
    output logic              rx_data,
    output logic              rx_valid
);

// ---------------------------------------------------------------------------
// Loader: a 32-bit shift register plus a 5-bit bit counter and a 6-bit
// word address. Every 32nd bit the completed word is written out.
// ---------------------------------------------------------------------------
logic [31:0] load_sr;
logic [4:0]  load_bit;
logic [5:0]  load_addr;
logic [31:0] load_word;

assign load_word  = {load_sr[30:0], load_data};   // word including this clock's bit
assign imem_wdata = load_word;
assign imem_waddr = load_addr[4:0];
assign imem_we    = load_en && (load_bit == 5'd31) && !load_addr[5];

always_ff @(posedge clk) begin
    if (!rst_n) begin
        load_bit  <= '0;
        load_addr <= '0;
        cfg0      <= '0;
        cfg1      <= '0;
    end else if (!load_en) begin
        load_bit  <= '0;              // every load starts again at word 0
        load_addr <= '0;
    end else begin
        load_sr  <= load_word;
        load_bit <= load_bit + 5'd1;
        if (load_bit == 5'd31) begin
            if (load_addr == 6'd32) cfg0 <= load_word;
            if (load_addr == 6'd33) cfg1 <= load_word;
            if (load_addr != 6'd63) load_addr <= load_addr + 6'd1;
        end
    end
end

// ---------------------------------------------------------------------------
// TX link: deserialise DATA_W bits, then write one FIFO entry.
// If the FIFO is full the write is dropped (host must watch tx_full).
// ---------------------------------------------------------------------------
localparam int BIT_W = $clog2(DATA_W + 1);

logic [DATA_W-1:0] tx_sr;
logic [BIT_W-1:0]  tx_bit;

assign tx_wr_data = {tx_sr[DATA_W-2:0], tx_data};
assign tx_wr_en   = tx_en && (tx_bit == BIT_W'(DATA_W - 1));

always_ff @(posedge clk) begin
    if (!rst_n || !tx_en) begin
        tx_bit <= '0;
    end else begin
        tx_sr  <= tx_wr_data;
        tx_bit <= tx_wr_en ? '0 : tx_bit + 1'b1;
    end
end

// ---------------------------------------------------------------------------
// RX link: pop one entry into a shift register, then stream it out.
// rx_valid marks each valid bit; a new entry can start the clock after
// the last bit, so back-to-back words stream with no gap.
// ---------------------------------------------------------------------------
logic [DATA_W-1:0] rx_sr;
logic [BIT_W-1:0]  rx_left;     // bits still to send

assign rx_rd_en = rx_en && !rx_empty && (rx_left == '0);
assign rx_data  = rx_sr[DATA_W-1];
assign rx_valid = (rx_left != '0);

always_ff @(posedge clk) begin
    if (!rst_n) begin
        rx_sr   <= '0;
        rx_left <= '0;
    end else if (rx_rd_en) begin
        rx_sr   <= rx_rd_data;
        rx_left <= BIT_W'(DATA_W);
    end else if (rx_left != '0) begin
        rx_sr   <= rx_sr << 1;
        rx_left <= rx_left - 1'b1;
    end
end

endmodule
