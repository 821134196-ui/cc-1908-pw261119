//-----------------------------------------------------------------------------
// half_duplex_uart_pad.v
//
// Inout single-wire pad wrapper around half_duplex_uart.  This is the only
// place tri-state logic lives; the core itself is tri-state free.
// An external pull-up holds the released bus at the mark level.
//-----------------------------------------------------------------------------
`default_nettype none

// An external pull-up holds the released bus at the mark level.

module half_duplex_uart_pad #(
    parameter integer DATA_BITS   = 8,
    parameter integer STOP_BITS   = 1,
    parameter integer GUARD_BITS  = 1,
    parameter integer DIV_W       = 16,
    parameter [DIV_W-1:0] DIV_DEFAULT = 108
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [DIV_W-1:0]     baud_div,
    input  wire                 baud_we,
    output wire [DIV_W-1:0]     baud_active,
    output wire                 baud_pending,
    input  wire [DATA_BITS-1:0] tx_data,
    input  wire                 tx_start,
    output wire                 tx_ready,
    output wire                 tx_busy,
    output wire                 tx_done,
    output wire [DATA_BITS-1:0] rx_data,
    output wire                 rx_valid,
    output wire                 rx_ferr,
    output wire                 rx_break,
    output wire                 rx_busy,
    output wire                 bus_idle,
    inout  wire                 line
);

    wire line_oe;
    wire line_o;
    wire line_i;

    assign line   = line_oe ? line_o : 1'bz;
    assign line_i = line;

    half_duplex_uart #(
        .DATA_BITS   (DATA_BITS),
        .STOP_BITS   (STOP_BITS),
        .GUARD_BITS  (GUARD_BITS),
        .DIV_W       (DIV_W),
        .DIV_DEFAULT (DIV_DEFAULT)
    ) u_core (
        .clk          (clk),
        .rst_n        (rst_n),
        .baud_div     (baud_div),
        .baud_we      (baud_we),
        .baud_active  (baud_active),
        .baud_pending (baud_pending),
        .tx_data      (tx_data),
        .tx_start     (tx_start),
        .tx_ready     (tx_ready),
        .tx_busy      (tx_busy),
        .tx_done      (tx_done),
        .rx_data      (rx_data),
        .rx_valid     (rx_valid),
        .rx_ferr      (rx_ferr),
        .rx_break     (rx_break),
        .rx_busy      (rx_busy),
        .line_oe      (line_oe),
        .line_o       (line_o),
        .line_i       (line_i),
        .bus_idle     (bus_idle)
    );

endmodule

`default_nettype wire
