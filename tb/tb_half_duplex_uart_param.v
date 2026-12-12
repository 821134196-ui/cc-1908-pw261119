//-----------------------------------------------------------------------------
// tb_half_duplex_uart_param.v
//
// Two-node smoke test with non-default parameters:
//   7 data bits, 2 stop bits, 2 guard bits.
// Checks both directions and the exact driver window:
//   1 start + 7 data + 2 stop + 2 guard = 12 bit periods.
//
// Run: iverilog -g2005 -o param.vvp tb/tb_half_duplex_uart_param.v //                     rtl/half_duplex_uart.v && vvp param.vvp
//-----------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_half_duplex_uart_param;
  localparam DIV = 12;
  reg clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  tri1 bus;

  reg  [15:0] a_div = DIV, b_div = DIV;
  reg         a_we = 0, b_we = 0;
  reg  [6:0]  a_txd = 0, b_txd = 0;
  reg         a_st = 0, b_st = 0;
  wire [6:0]  a_rxd, b_rxd;
  wire a_oe, b_oe, a_o, b_o;
  wire a_act, a_pend, a_ready, a_busy, a_done, a_valid, a_ferr, a_brk, a_rbusy, a_idle;
  wire b_act, b_pend, b_ready, b_busy, b_done, b_valid, b_ferr, b_brk, b_rbusy, b_idle;
  wire [15:0] a_actd, b_actd;
  assign bus = a_oe ? a_o : 1'bz;
  assign bus = b_oe ? b_o : 1'bz;

  half_duplex_uart #(.DATA_BITS(7), .STOP_BITS(2), .GUARD_BITS(2),
                     .DIV_W(16), .DIV_DEFAULT(DIV)) ua (
    .clk(clk), .rst_n(rst_n), .baud_div(a_div), .baud_we(a_we),
    .baud_active(a_actd), .baud_pending(a_pend),
    .tx_data(a_txd), .tx_start(a_st), .tx_ready(a_ready), .tx_busy(a_busy),
    .tx_done(a_done), .rx_data(a_rxd), .rx_valid(a_valid), .rx_ferr(a_ferr),
    .rx_break(a_brk), .rx_busy(a_rbusy), .line_oe(a_oe), .line_o(a_o),
    .line_i(bus), .bus_idle(a_idle));
  half_duplex_uart #(.DATA_BITS(7), .STOP_BITS(2), .GUARD_BITS(2),
                     .DIV_W(16), .DIV_DEFAULT(DIV)) ub (
    .clk(clk), .rst_n(rst_n), .baud_div(b_div), .baud_we(b_we),
    .baud_active(b_actd), .baud_pending(b_pend),
    .tx_data(b_txd), .tx_start(b_st), .tx_ready(b_ready), .tx_busy(b_busy),
    .tx_done(b_done), .rx_data(b_rxd), .rx_valid(b_valid), .rx_ferr(b_ferr),
    .rx_break(b_brk), .rx_busy(b_rbusy), .line_oe(b_oe), .line_o(b_o),
    .line_i(bus), .bus_idle(b_idle));

  integer err = 0, k, n;
  reg [6:0] exp;
  integer oe_len = 0, oe_min = 1 << 30;
  reg oeq = 0;

  always @(posedge clk) begin
    oeq <= a_oe;
    if (a_oe) oe_len <= oe_len + 1;
    else if (oeq) begin
      if (oe_len < oe_min) oe_min <= oe_len;
      oe_len <= 0;
    end
  end

  initial begin
    repeat (5) @(posedge clk);
    rst_n = 1;
    repeat (5) @(posedge clk);
    for (k = 0; k < 6; k = k + 1) begin
      exp = 7'h5A ^ k[6:0];
      @(posedge clk);
      while (!a_ready) @(posedge clk);
      a_txd <= exp; a_st <= 1;
      @(posedge clk); a_st <= 0;
      n = 0;
      while (!b_valid && n < 20000) begin @(posedge clk); n = n + 1; end
      if (!b_valid) begin err = err + 1; $display("FAIL no rx for %02h", exp); end
      else if (b_rxd !== exp) begin err = err + 1; $display("FAIL byte %02h != %02h", b_rxd, exp); end
      while (!(a_idle && b_idle)) @(posedge clk);
      repeat (2) @(posedge clk);
    end
    // reverse direction
    for (k = 0; k < 4; k = k + 1) begin
      exp = 7'h31 + k[6:0];
      @(posedge clk);
      while (!b_ready) @(posedge clk);
      b_txd <= exp; b_st <= 1;
      @(posedge clk); b_st <= 0;
      n = 0;
      while (!a_valid && n < 20000) begin @(posedge clk); n = n + 1; end
      if (!a_valid) begin err = err + 1; $display("FAIL no rx (rev) for %02h", exp); end
      else if (a_rxd !== exp) begin err = err + 1; $display("FAIL rev byte %02h != %02h", a_rxd, exp); end
      while (!(a_idle && b_idle)) @(posedge clk);
      repeat (2) @(posedge clk);
    end
    repeat (4 * DIV) @(posedge clk);
    $display("driver window = %0d clocks, expected %0d", oe_min, 12 * DIV);
    if (oe_min != 12 * DIV) begin err = err + 1; $display("FAIL guard width"); end
    if (err == 0) $display("PARAM PASS");
    else $display("PARAM FAIL (%0d)", err);
    $finish;
  end
endmodule
