//-----------------------------------------------------------------------------
// half_duplex_uart.v
//
// Single-wire half-duplex UART core.
//
//   * TX direction guard: the pad keeps driving the idle (mark) level for at
//     least GUARD_BITS bit periods after the last stop bit, before line_oe
//     is released.  The tail reflection of the final stop edge has decayed
//     by then, so the node cannot mistake its own echo for a peer start bit.
//   * RX is armed only while the transmitter is fully idle (T_IDLE), so a
//     node never sees its own frame or its own guard window as a start bit.
//     It re-arms on the first falling edge after the bus is handed back.
//   * Break / sync interval: the line is monitored continuously; a low run
//     longer than 11 bit periods is reported on rx_break and is never reported
//     as valid data, even if it began before the receiver was armed or in the
//     middle of a frame.  A legal 8N1 frame can only hold the line low for 10
//     bit periods (start + eight zero data bits + a low stop bit), so the two
//     cases cannot be confused.  The receiver then waits for the line to
//     return high and re-arms on the next falling edge, so a following sync
//     byte (e.g. 0x55) is aligned automatically.  The monitor is held cleared
//     while this node drives, so its own low bits are never counted.
//   * On-the-fly baud divisor update: a write to baud_div while anything is
//     busy is parked in a shadow register and applied atomically only when
//     both engines are idle.  Each frame latches its own divisor at its start,
//     so a bit period can never be torn in the middle of a byte.
//
// The core contains no tri-state logic: line_oe / line_o / line_i are separate.
// half_duplex_uart_pad provides the actual inout single-wire pad wrapper.
//
// Verilog-2001, synthesizable, no inferred latches (no combinational always).
//-----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module half_duplex_uart #(
    parameter integer DATA_BITS   = 8,      // payload bits per frame (>= 2)
    parameter integer STOP_BITS   = 1,      // stop bit periods (>= 1)
    parameter integer GUARD_BITS  = 1,      // post-stop drive guard, bit periods (>= 1)
    parameter integer DIV_W       = 16,     // baud divisor width
    parameter [DIV_W-1:0] DIV_DEFAULT = 108
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // baud rate divisor (clocks per bit); DIV >= 4 recommended
    input  wire [DIV_W-1:0]     baud_div,
    input  wire                 baud_we,
    output wire [DIV_W-1:0]     baud_active,    // divisor currently in force
    output wire                 baud_pending,   // shadow update waiting for idle

    // transmit
    input  wire [DATA_BITS-1:0] tx_data,
    input  wire                 tx_start,       // strobe, accepted when tx_ready
    output wire                 tx_ready,
    output wire                 tx_busy,        // includes start/data/stop/guard
    output wire                 tx_done,        // 1-cycle pulse when bus released

    // receive
    output wire [DATA_BITS-1:0] rx_data,
    output wire                 rx_valid,       // 1-cycle pulse, good frame
    output wire                 rx_ferr,        // 1-cycle pulse, stop bit low
    output wire                 rx_break,       // 1-cycle pulse, >11 low bit times
    output wire                 rx_busy,

    // single-wire pad interface (no tri-state here)
    output wire                 line_oe,        // 1 = this node drives line
    output wire                 line_o,         // driven value
    input  wire                 line_i,         // sampled line value

    output wire                 bus_idle       // both engines idle
);

    localparam integer CNT_W = DIV_W;

    localparam [2:0] T_IDLE  = 3'd0,
                     T_START = 3'd1,
                     T_DATA  = 3'd2,
                     T_STOP  = 3'd3,
                     T_GUARD = 3'd4;

    localparam [2:0] R_IDLE   = 3'd0,
                     R_START  = 3'd1,
                     R_DATA   = 3'd2,
                     R_STOP   = 3'd3,
                     R_BREAKW = 3'd4;   // bad stop / break: wait for release

    //-------------------------------------------------------------------------
    // engine state
    //-------------------------------------------------------------------------
    reg  [2:0]            tx_state;
    reg  [CNT_W-1:0]      tx_cnt;
    reg  [DATA_BITS-1:0]  tx_sr;
    reg  [7:0]            tx_idx;
    reg  [7:0]            tx_stop_idx;
    reg  [7:0]            tx_guard_idx;
    reg  [CNT_W-1:0]      tx_div;
    reg                   tx_done_r;

    reg  [2:0]            rx_state;
    reg  [CNT_W-1:0]      rx_cnt;
    reg  [DATA_BITS-1:0]  rx_sr;
    reg  [7:0]            rx_idx;
    reg  [CNT_W-1:0]      rx_div;
    reg  [DATA_BITS-1:0]  rx_data_r;
    reg                   rx_valid_r;
    reg                   rx_ferr_r;
    reg                   rx_break_r;

    reg                   line_meta;
    reg                   line_sync;
    reg                   line_d;

    reg  [DIV_W-1:0]      div_cur;
    reg  [DIV_W-1:0]      div_shadow;
    reg                   shadow_valid;

    //-------------------------------------------------------------------------
    // combinational status
    //-------------------------------------------------------------------------
    wire tx_busy_w      = (tx_state != T_IDLE);
    wire rx_busy_w      = (rx_state != R_IDLE);
    wire tx_ready_w     = (tx_state == T_IDLE) && (rx_state == R_IDLE);
    wire start_accept_w = tx_ready_w && tx_start;
    wire rx_arm         = (tx_state == T_IDLE) && !start_accept_w;
    wire fall_edge      = line_d & ~line_sync;
    wire rx_start_w     = rx_arm && fall_edge;
    // A pending divisor may only be applied when this node's byte is over
    // (both engines idle) and the bus itself is released high: never in the
    // middle of a frame, and never while the peer still holds the line low.
    wire div_busy       = tx_busy_w | rx_busy_w | start_accept_w | rx_start_w
                        | ~line_sync;

    // Index limits as byte-wide constants, so the counters compare without
    // width-expansion warnings.
    /* verilator lint_off WIDTHTRUNC */
    localparam [7:0] LAST_DATA_IDX  = DATA_BITS  - 1;
    localparam [7:0] LAST_STOP_IDX  = STOP_BITS  - 1;
    localparam [7:0] LAST_GUARD_IDX = GUARD_BITS - 1;
    /* verilator lint_on WIDTHTRUNC */

    wire [CNT_W-1:0] div_cur_eff = (div_cur == {DIV_W{1'b0}})
                                   ? {{(DIV_W-1){1'b0}}, 1'b1} : div_cur;

    wire [CNT_W-1:0] rx_div_eff = (rx_div <= {{(CNT_W-1){1'b0}}, 1'b1})
                                  ? {{(CNT_W-1){1'b0}}, 1'b1} : rx_div;
    wire [CNT_W-1:0] rx_start_half = (div_cur_eff <= {{(CNT_W-1){1'b0}}, 1'b1})
                                     ? {{(CNT_W-1){1'b0}}, 1'b1}
                                     : {1'b0, div_cur_eff[CNT_W-1:1]};
    wire [CNT_W-1:0] rx_start_half_m1 = rx_start_half - {{(CNT_W-1){1'b0}}, 1'b1};

    // Break / sync interval threshold: a low level longer than BREAK_BITS bit
    // periods.  For 8N1 that is more than 11 bit times; a legal frame can only
    // hold the line low for 10 bit times (start + eight zero data bits + a low
    // stop bit), so there is no ambiguity.
    localparam integer BREAK_BITS = DATA_BITS + 3;

    // The run is measured in clocks, so the comparison is literally
    // "> 11 bit periods" rather than snapping to a whole bit boundary.
    // BREAK_BITS is a small constant, so the multiply is a shift/add for the
    // synthesizer; RUN_W holds the product without overflow.
    localparam integer RUN_W = DIV_W + 4;
    wire [RUN_W-1:0] run_d1 = {{(RUN_W-DIV_W){1'b0}}, div_cur_eff};
    /* verilator lint_off WIDTHTRUNC */
    wire [RUN_W:0]   brk_mul = run_d1 * BREAK_BITS;   // one guard bit
    /* verilator lint_on WIDTHTRUNC */
    wire [RUN_W-1:0] brk_lim = (brk_mul > {1'b0, {RUN_W{1'b1}}})
                               ? {RUN_W{1'b1}} : brk_mul[RUN_W-1:0];

    //-------------------------------------------------------------------------
    // baud divisor management: active / shadow, atomic swap at bus idle
    //-------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_cur      <= DIV_DEFAULT;
            div_shadow   <= DIV_DEFAULT;
            shadow_valid <= 1'b0;
        end else if (baud_we) begin
            if (div_busy) begin
                div_shadow   <= baud_div;   // last write wins
                shadow_valid <= 1'b1;
            end else begin
                div_cur      <= baud_div;   // bus already idle: immediate
                shadow_valid <= 1'b0;
            end
        end else if (shadow_valid && !div_busy) begin
            div_cur      <= div_shadow;     // atomic apply at idle boundary
            shadow_valid <= 1'b0;
        end
    end

    assign baud_active  = div_cur;
    assign baud_pending = shadow_valid;

    //-------------------------------------------------------------------------
    // transmit engine
    //-------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_state     <= T_IDLE;
            tx_cnt       <= {CNT_W{1'b0}};
            tx_sr        <= {DATA_BITS{1'b1}};
            tx_idx       <= 8'd0;
            tx_stop_idx  <= 8'd0;
            tx_guard_idx <= 8'd0;
            tx_div       <= DIV_DEFAULT;
            tx_done_r    <= 1'b0;
        end else begin
            tx_done_r <= 1'b0;

            case (tx_state)
                T_IDLE: begin
                    tx_cnt <= {CNT_W{1'b0}};
                    if (start_accept_w) begin
                        tx_sr        <= tx_data;
                        tx_div       <= div_cur_eff;
                        tx_cnt       <= div_cur_eff - {{(CNT_W-1){1'b0}}, 1'b1};
                        tx_idx       <= 8'd0;
                        tx_stop_idx  <= 8'd0;
                        tx_guard_idx <= 8'd0;
                        tx_state     <= T_START;
                    end
                end

                T_START: begin
                    if (tx_cnt == {CNT_W{1'b0}}) begin
                        tx_cnt   <= tx_div - {{(CNT_W-1){1'b0}}, 1'b1};
                        tx_idx   <= 8'd0;
                        tx_state <= T_DATA;
                    end else begin
                        tx_cnt <= tx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                T_DATA: begin
                    if (tx_cnt == {CNT_W{1'b0}}) begin
                        tx_cnt <= tx_div - {{(CNT_W-1){1'b0}}, 1'b1};
                        if (tx_idx == LAST_DATA_IDX) begin
                            tx_state    <= T_STOP;      // stop level is high
                            tx_stop_idx <= 8'd0;
                        end else begin
                            tx_idx <= tx_idx + 8'd1;
                            tx_sr  <= {1'b1, tx_sr[DATA_BITS-1:1]}; // LSB first
                        end
                    end else begin
                        tx_cnt <= tx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                T_STOP: begin
                    if (tx_cnt == {CNT_W{1'b0}}) begin
                        tx_cnt <= tx_div - {{(CNT_W-1){1'b0}}, 1'b1};
                        if (tx_stop_idx == LAST_STOP_IDX) begin
                            tx_state     <= T_GUARD;
                            tx_guard_idx <= 8'd0;
                        end else begin
                            tx_stop_idx <= tx_stop_idx + 8'd1;
                        end
                    end else begin
                        tx_cnt <= tx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                T_GUARD: begin
                    // still driving mark: tail reflections are sourced into a
                    // low-impedance driver instead of a floating receiver
                    if (tx_cnt == {CNT_W{1'b0}}) begin
                        if (tx_guard_idx == LAST_GUARD_IDX) begin
                            tx_state  <= T_IDLE;
                            tx_done_r <= 1'b1;          // bus released this cycle
                            tx_cnt    <= {CNT_W{1'b0}};
                        end else begin
                            tx_guard_idx <= tx_guard_idx + 8'd1;
                            tx_cnt       <= tx_div - {{(CNT_W-1){1'b0}}, 1'b1};
                        end
                    end else begin
                        tx_cnt <= tx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                default: begin
                    tx_state <= T_IDLE;
                    tx_cnt   <= {CNT_W{1'b0}};
                end
            endcase
        end
    end

    assign tx_ready = tx_ready_w;
    assign tx_busy  = tx_busy_w;
    assign tx_done  = tx_done_r;

    // direction control: drive throughout the frame including the guard;
    // the start bit and low data bits pull the wire low, all else drives mark.
    assign line_oe = tx_busy_w;
    assign line_o  = (tx_state == T_START) ? 1'b0 :
                     (tx_state == T_DATA)  ? tx_sr[0] : 1'b1;

    //-------------------------------------------------------------------------
    // line synchroniser and break monitor
    //-------------------------------------------------------------------------
    reg [RUN_W-1:0] run_clk;    // clocks the line has been continuously low
    reg             brk_evt;    // 1-cycle pulse when the run exceeds the limit

    // 2-flop synchroniser + delayed sample for edge detection
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            line_meta <= 1'b1;
            line_sync <= 1'b1;
            line_d    <= 1'b1;
        end else begin
            line_meta <= line_i;
            line_sync <= line_meta;
            line_d    <= line_sync;
        end
    end

    // Break monitor.  It measures the length of continuous low on the
    // synchronised line in clocks and pulses brk_evt once the run exceeds
    // 11 bit periods, no matter whether a frame is in progress or the run
    // began before this node was listening.  It is held cleared while this
    // node drives: a half-duplex node cannot listen to a bus it is talking
    // on, and its own low bits must not count as a break.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            run_clk <= {RUN_W{1'b0}};
            brk_evt <= 1'b0;
        end else begin
            brk_evt <= 1'b0;
            if (line_sync || tx_busy_w) begin
                run_clk <= {RUN_W{1'b0}};
            end else if (run_clk <= brk_lim) begin
                run_clk <= run_clk + {{(RUN_W-1){1'b0}}, 1'b1};
                if (run_clk == brk_lim)
                    brk_evt <= 1'b1;    // this cycle makes it > 11 bit periods
            end
            // else: saturated, already flagged for this run
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_state    <= R_IDLE;
            rx_cnt      <= {CNT_W{1'b0}};
            rx_sr       <= {DATA_BITS{1'b0}};
            rx_idx      <= 8'd0;
            rx_div      <= DIV_DEFAULT;
            rx_data_r   <= {DATA_BITS{1'b0}};
            rx_valid_r  <= 1'b0;
            rx_ferr_r   <= 1'b0;
            rx_break_r  <= 1'b0;
        end else begin
            rx_valid_r <= 1'b0;
            rx_ferr_r  <= 1'b0;
            rx_break_r <= 1'b0;

            if (brk_evt) begin
                // The low run has exceeded 11 bit periods, longer than any
                // legal 8N1 frame can stay low: report the sync interval and
                // abandon whatever partial frame was in flight, so it can
                // never surface as valid data.  Then wait for the line to be
                // released before realigning.
                rx_break_r <= 1'b1;
                rx_state   <= R_BREAKW;
                rx_cnt     <= {CNT_W{1'b0}};
            end else case (rx_state)
                R_IDLE: begin
                    rx_cnt <= {CNT_W{1'b0}};
                    if (rx_start_w) begin
                        rx_div     <= div_cur_eff;
                        rx_cnt     <= rx_start_half_m1;
                        rx_sr      <= {DATA_BITS{1'b0}};
                        rx_idx     <= 8'd0;
                        // A falling edge seen here is a genuine start edge;
                        // break recovery returns to R_IDLE only after the
                        // line has gone high again, so the next edge is the
                        // sync byte's own start bit.
                        rx_state   <= R_START;
                    end
                end

                R_START: begin
                    if (rx_cnt == {CNT_W{1'b0}}) begin
                        // sample the middle of the start bit
                        if (!line_sync) begin
                            rx_cnt   <= rx_div_eff - {{(CNT_W-1){1'b0}}, 1'b1};
                            rx_idx   <= 8'd0;
                            rx_state <= R_DATA;
                        end else begin
                            rx_state <= R_IDLE;     // glitch, no frame
                        end
                    end else begin
                        rx_cnt <= rx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                R_DATA: begin
                    if (rx_cnt == {CNT_W{1'b0}}) begin
                        // LSB first: sample enters at the MSB and walks down
                        rx_sr  <= {line_sync, rx_sr[DATA_BITS-1:1]};
                        rx_cnt <= rx_div_eff - {{(CNT_W-1){1'b0}}, 1'b1};
                        if (rx_idx == LAST_DATA_IDX) begin
                            rx_state <= R_STOP;
                        end else begin
                            rx_idx <= rx_idx + 8'd1;
                        end
                    end else begin
                        rx_cnt <= rx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                R_STOP: begin
                    if (rx_cnt == {CNT_W{1'b0}}) begin
                        if (line_sync) begin
                            rx_data_r  <= rx_sr;
                            rx_valid_r <= 1'b1;
                            rx_state   <= R_IDLE;
                        end else begin
                            // Stop bit low at the sample point: framing error.
                            // Whether it is also a break is decided by the
                            // always-on low-run monitor (brk_evt), so the
                            // receiver just holds off until the line is
                            // released.
                            rx_ferr_r <= 1'b1;
                            rx_cnt    <= {CNT_W{1'b0}};
                            rx_state  <= R_BREAKW;
                        end
                    end else begin
                        rx_cnt <= rx_cnt - {{(CNT_W-1){1'b0}}, 1'b1};
                    end
                end

                R_BREAKW: begin
                    // Stay occupied until the peer releases the line, then
                    // re-arm on the next falling edge: that edge is the start
                    // bit of the following sync byte, giving byte alignment.
                    if (line_sync) begin
                        rx_state <= R_IDLE;
                    end
                end

                default: begin
                    rx_state <= R_IDLE;
                    rx_cnt   <= {CNT_W{1'b0}};
                end
            endcase
        end
    end

    assign rx_data  = rx_data_r;
    assign rx_valid = rx_valid_r;
    assign rx_ferr  = rx_ferr_r;
    assign rx_break = rx_break_r;
    assign rx_busy  = rx_busy_w;

    assign bus_idle = (tx_state == T_IDLE) && (rx_state == R_IDLE);

endmodule

`default_nettype wire
