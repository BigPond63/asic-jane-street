/*
 * Copyright (c) 2024 Your Name
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top level: host interface + TX/RX FIFOs + VLIW engine + pin banks.
 *
 * Host pins (fixed):
 *   ui[0] load_en   ui[1] load_data   ui[2] tx_en   ui[3] tx_data
 *   ui[4] irq_ack   ui[5] rx_en       ui[7:6] free for protocol inputs
 *   uo[0] irq       uo[1] tx_full     uo[2] rx_not_empty
 *   uo[3] rx_data   uo[4] rx_valid    uo[7:5] free for protocol outputs
 *
 * Protocol pin banks (config):
 *   in_bank  = 0: engine pin k reads ui[k] (only 6, 7 are real)  1: reads uio[k]
 *   out_bank = 0: engine pin k drives uo[k] (only 5..7 are real) 1: drives uio[k]
 *   Open-drain is per uio pin: pin = 1 releases (oe = 0), pin = 0 pulls low.
 */

`default_nettype none

module tt_um_MykiCard78 (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  localparam DATA_W = 8;
  localparam DEPTH  = 4;

  // ---------------- Host interface ----------------
  wire        imem_we;
  wire [4:0]  imem_waddr;
  wire [31:0] imem_wdata;
  wire [31:0] cfg0, cfg1;

  wire              tx_wr_en, tx_rd_en, tx_full, tx_empty;
  wire [DATA_W-1:0] tx_wr_data, tx_rd_data;
  wire              rx_wr_en, rx_rd_en, rx_full, rx_empty;
  wire [DATA_W-1:0] rx_wr_data, rx_rd_data;
  wire              rx_data, rx_valid, irq;

  host_if #(.DATA_W(DATA_W)) host (
      .clk(clk), .rst_n(rst_n),
      .load_en(ui_in[0]), .load_data(ui_in[1]),
      .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
      .cfg0(cfg0), .cfg1(cfg1),
      .tx_en(ui_in[2]), .tx_data(ui_in[3]),
      .tx_wr_en(tx_wr_en), .tx_wr_data(tx_wr_data),
      .rx_en(ui_in[5]), .rx_rd_data(rx_rd_data), .rx_empty(rx_empty),
      .rx_rd_en(rx_rd_en), .rx_data(rx_data), .rx_valid(rx_valid)
  );

  // ---------------- FIFOs (first-word-fall-through, src/fifo_test.sv) -------
  // Reset with the chip only, so queued host data survives a program reload.
  fifo #(.WIDTH(DATA_W), .DEPTH(DEPTH)) tx_fifo (
      .clk(clk), .rst_n(rst_n),
      .wr_en(tx_wr_en), .wr_data(tx_wr_data),
      .rd_en(tx_rd_en), .rd_data(tx_rd_data),
      .full(tx_full), .empty(tx_empty)
  );

  fifo #(.WIDTH(DATA_W), .DEPTH(DEPTH)) rx_fifo (
      .clk(clk), .rst_n(rst_n),
      .wr_en(rx_wr_en), .wr_data(rx_wr_data),
      .rd_en(rx_rd_en), .rd_data(rx_rd_data),
      .full(rx_full), .empty(rx_empty)
  );

  // ---------------- Config fields ----------------
  wire       in_bank   = cfg0[0];
  wire       out_bank  = cfg0[1];
  wire [7:0] cfg_oe    = cfg0[9:2];
  wire [7:0] cfg_od    = cfg0[17:10] & {8{out_bank}};   // open-drain only when uio is the output bank

  // ---------------- Engine ----------------
  wire [7:0] pins_in  = in_bank ? uio_in : ui_in;
  wire [7:0] pins_out;

  state_machine #(.DATA_W(DATA_W)) sm (
      .clk(clk),
      .rst_n(rst_n && !ui_in[0]),          // held at PC 0 while loading
      .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
      .cfg_width(cfg0[22:18]),
      .cfg_divider(cfg1[11:0]),
      .cfg_sclk_pin(cfg0[25:23]),
      .cfg_cpol(cfg0[26]),
      .cfg_cpha(cfg0[27]),
      .cfg_sample_pin(cfg0[30:28]),
      .cfg_stretch_en(cfg0[31]),
      .pins_in(pins_in), .pins_out(pins_out),
      .tx_rd_data(tx_rd_data), .tx_empty(tx_empty), .tx_rd_en(tx_rd_en),
      .rx_wr_data(rx_wr_data), .rx_wr_en(rx_wr_en), .rx_empty(rx_empty), .rx_full(rx_full),
      .host_ack(ui_in[4]), .irq(irq)
  );

  // ---------------- Pin banks ----------------
  wire [7:0] uio_pins = out_bank ? pins_out : 8'h00;

  // Open-drain pins only ever drive 0: output low and enable only when pin = 0.
  assign uio_out = uio_pins & ~cfg_od;
  assign uio_oe  = (cfg_oe & ~cfg_od) | (cfg_od & ~uio_pins);

  assign uo_out = {out_bank ? 3'b000 : pins_out[7:5],
                   rx_valid, rx_data, !rx_empty, tx_full, irq};

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, cfg1[31:12], pins_out[4:0], 1'b0};

endmodule
