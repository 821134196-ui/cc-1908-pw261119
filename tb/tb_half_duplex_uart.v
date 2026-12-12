//-----------------------------------------------------------------------------
// tb_half_duplex_uart.v
//
// Self-checking testbench for half_duplex_uart, built around a real single
// wire bus:
//
//      +----------+        tri-state wire + pull-up        +----------+
//      |  node A  |<-------------------------------------->|  node B  |
//      +----------+                                        +----------+
//                              ^
//                        break injector
//
//   * Bus loopback: A transmits, B must receive the byte (and vice versa).
//     A node never receives its own frame: the receiver is only armed while
//     its own transmitter is idle.
//   * Direction guard: the driver is released at least one full bit period
//     after the last stop bit, and only while the wire is high (no tail
//     reflection is interpreted as a start edge).
//   * Illegal mid-byte divisor write: while a byte is on the wire a new
//     divisor is written; it must be parked and applied only once the byte
//     is completely finished and the bus is idle.  The in-flight byte must
//     arrive intact and the next byte must use the new divisor.
//   * Break injection: a low level longer than 11 bit times must be flagged
//     as a sync interval, never as data, and the following sync byte must
//     be realigned.  A 10-bit low run must only be a framing error.
//
// Run:  iverilog -g2005 -o tb.vvp tb/tb_half_duplex_uart.v rtl/half_duplex_uart.v
//       vvp tb.vvp
//-----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module tb_half_duplex_uart;

    localparam integer CLK_HALF = 5;    // 100 MHz
    localparam integer DIV_A    = 20;   // 5 MBd nominal
    localparam integer DIV_B    = 52;   // divisor written mid-byte

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #CLK_HALF clk = ~clk;

    integer errors = 0;

    task check;
        input           cond;
        input [8*64-1:0] msg;
        begin
            if (!cond) begin
                errors = errors + 1;
                $display("FAIL @%0t : %0s", $time, msg);
            end
        end
    endtask

    //-------------------------------------------------------------------------
    // shared single-wire bus with pull-up; all drivers are open drain
    //-------------------------------------------------------------------------
    wire bus;
    pullup pu_bus (bus);

    wire a_oe, a_o, b_oe, b_o;
    reg  inj_oe  = 1'b0;
    reg  inj_val = 1'b0;

    assign bus = a_oe   ? a_o   : 1'bz;
    assign bus = b_oe   ? b_o   : 1'bz;
    // supply strength lets the injector over-drive a node that is talking,
    // which models a rogue break source on a shared backplane
    assign (supply0, supply1) bus = inj_oe ? inj_val : 1'bz;

    //-------------------------------------------------------------------------
    // node A
    //-------------------------------------------------------------------------
    reg  [15:0] a_div  = DIV_A;
    reg         a_we   = 1'b0;
    reg  [7:0]  a_tx   = 8'h00;
    reg         a_start = 1'b0;

    wire [15:0] a_baud_active;
    wire        a_baud_pending;
    wire        a_tx_ready, a_tx_busy, a_tx_done;
    wire [7:0]  a_rx_data;
    wire        a_rx_valid, a_rx_ferr, a_rx_break, a_rx_busy;
    wire        a_bus_idle;

    half_duplex_uart #(
        .DATA_BITS (8), .STOP_BITS (1), .GUARD_BITS (1),
        .DIV_W (16), .DIV_DEFAULT (DIV_A)
    ) u_a (
        .clk (clk), .rst_n (rst_n),
        .baud_div (a_div), .baud_we (a_we),
        .baud_active (a_baud_active), .baud_pending (a_baud_pending),
        .tx_data (a_tx), .tx_start (a_start), .tx_ready (a_tx_ready),
        .tx_busy (a_tx_busy), .tx_done (a_tx_done),
        .rx_data (a_rx_data), .rx_valid (a_rx_valid), .rx_ferr (a_rx_ferr),
        .rx_break (a_rx_break), .rx_busy (a_rx_busy),
        .line_oe (a_oe), .line_o (a_o), .line_i (bus),
        .bus_idle (a_bus_idle)
    );

    //-------------------------------------------------------------------------
    // node B
    //-------------------------------------------------------------------------
    reg  [15:0] b_div  = DIV_A;
    reg         b_we   = 1'b0;
    reg  [7:0]  b_tx   = 8'h00;
    reg         b_start = 1'b0;

    wire [15:0] b_baud_active;
    wire        b_baud_pending;
    wire        b_tx_ready, b_tx_busy, b_tx_done;
    wire [7:0]  b_rx_data;
    wire        b_rx_valid, b_rx_ferr, b_rx_break, b_rx_busy;
    wire        b_bus_idle;

    half_duplex_uart #(
        .DATA_BITS (8), .STOP_BITS (1), .GUARD_BITS (1),
        .DIV_W (16), .DIV_DEFAULT (DIV_A)
    ) u_b (
        .clk (clk), .rst_n (rst_n),
        .baud_div (b_div), .baud_we (b_we),
        .baud_active (b_baud_active), .baud_pending (b_baud_pending),
        .tx_data (b_tx), .tx_start (b_start), .tx_ready (b_tx_ready),
        .tx_busy (b_tx_busy), .tx_done (b_tx_done),
        .rx_data (b_rx_data), .rx_valid (b_rx_valid), .rx_ferr (b_rx_ferr),
        .rx_break (b_rx_break), .rx_busy (b_rx_busy),
        .line_oe (b_oe), .line_o (b_o), .line_i (bus),
        .bus_idle (b_bus_idle)
    );

    //-------------------------------------------------------------------------
    // receive scoreboards (one entry per rx_valid pulse)
    //-------------------------------------------------------------------------
    reg [7:0] a_q [0:255];
    reg [7:0] b_q [0:255];
    integer   a_q_wr = 0, a_q_rd = 0;
    integer   b_q_wr = 0, b_q_rd = 0;
    integer   a_valid_cnt = 0, b_valid_cnt = 0;
    integer   a_ferr_cnt  = 0, b_ferr_cnt  = 0;
    integer   a_break_cnt = 0, b_break_cnt = 0;

    // A node must never accept its own frame or its own tail: for a window
    // covering the whole transmitted frame plus two extra bit times after the
    // driver is released, the transmitting node must not report valid data,
    // a framing error or a break.
    integer a_spurious = 0, b_spurious = 0;
    integer a_tx_hold = 0,  b_tx_hold = 0;
    always @(posedge clk) begin
        if (a_oe) begin
            a_tx_hold <= 2 * DIV_A;
        end else if (a_tx_hold != 0) begin
            a_tx_hold <= a_tx_hold - 1;
        end
        if ((a_oe || a_tx_hold != 0) && (a_rx_valid || a_rx_ferr || a_rx_break))
            a_spurious <= a_spurious + 1;

        if (b_oe) begin
            b_tx_hold <= 2 * DIV_A;
        end else if (b_tx_hold != 0) begin
            b_tx_hold <= b_tx_hold - 1;
        end
        if ((b_oe || b_tx_hold != 0) && (b_rx_valid || b_rx_ferr || b_rx_break))
            b_spurious <= b_spurious + 1;
    end

    // The receiver must never sample during its own drive window, even with
    // the bus looped back: that is what the guard window guarantees.
    integer a_rx_during_oe = 0, b_rx_during_oe = 0;
    always @(posedge clk) begin
        if (a_oe && (a_rx_busy || a_rx_valid || a_rx_ferr || a_rx_break))
            a_rx_during_oe <= a_rx_during_oe + 1;
        if (b_oe && (b_rx_busy || b_rx_valid || b_rx_ferr || b_rx_break))
            b_rx_during_oe <= b_rx_during_oe + 1;
    end

    // guard instrumentation
    integer a_oe_len = 0, b_oe_len = 0;
    integer a_oe_min = 1 << 30, b_oe_min = 1 << 30;
    integer a_oe_max = 0,       b_oe_max = 0;
    integer a_release_bad = 0,  b_release_bad = 0;
    reg     a_oe_q = 1'b0, b_oe_q = 1'b0;

    always @(posedge clk) begin
        if (a_rx_valid) begin
            a_q[a_q_wr[7:0]] <= a_rx_data;
            a_q_wr      <= a_q_wr + 1;
            a_valid_cnt <= a_valid_cnt + 1;
        end
        if (b_rx_valid) begin
            b_q[b_q_wr[7:0]] <= b_rx_data;
            b_q_wr      <= b_q_wr + 1;
            b_valid_cnt <= b_valid_cnt + 1;
        end
        if (a_rx_ferr)  a_ferr_cnt  <= a_ferr_cnt + 1;
        if (b_rx_ferr)  b_ferr_cnt  <= b_ferr_cnt + 1;
        if (a_rx_break) a_break_cnt <= a_break_cnt + 1;
        if (b_rx_break) b_break_cnt <= b_break_cnt + 1;

        // node A driver duration (must be start+data+stop+guard = 11 bits)
        a_oe_q <= a_oe;
        if (a_oe) begin
            a_oe_len <= a_oe_len + 1;
        end
        if (a_oe_q && !a_oe) begin
            if (a_oe_len < a_oe_min) a_oe_min <= a_oe_len;
            if (a_oe_len > a_oe_max) a_oe_max <= a_oe_len;
            if (bus !== 1'b1) a_release_bad <= a_release_bad + 1;
            a_oe_len <= 0;
        end

        b_oe_q <= b_oe;
        if (b_oe) begin
            b_oe_len <= b_oe_len + 1;
        end
        if (b_oe_q && !b_oe) begin
            if (b_oe_len < b_oe_min) b_oe_min <= b_oe_len;
            if (b_oe_len > b_oe_max) b_oe_max <= b_oe_len;
            if (bus !== 1'b1) b_release_bad <= b_release_bad + 1;
            b_oe_len <= 0;
        end
    end

    //-------------------------------------------------------------------------
    // stimulus
    //-------------------------------------------------------------------------
    task a_send;
        input [7:0] b;
        begin
            @(posedge clk);
            while (!a_tx_ready) @(posedge clk);
            a_tx    <= b;
            a_start <= 1'b1;
            @(posedge clk);
            a_start <= 1'b0;
            a_tx    <= 8'h00;
        end
    endtask

    task b_send;
        input [7:0] b;
        begin
            @(posedge clk);
            while (!b_tx_ready) @(posedge clk);
            b_tx    <= b;
            b_start <= 1'b1;
            @(posedge clk);
            b_start <= 1'b0;
            b_tx    <= 8'h00;
        end
    endtask

    task a_set_div;
        input [15:0] d;
        begin
            @(posedge clk);
            a_div <= d;
            a_we  <= 1'b1;
            @(posedge clk);
            a_we  <= 1'b0;
        end
    endtask

    // pop one byte from a scoreboard, with timeout
    task a_expect;
        input [7:0]     exp;
        input [8*64-1:0] msg;
        integer       n;
        begin
            n = 0;
            while ((a_q_rd == a_q_wr) && (n < 200000)) begin
                @(posedge clk);
                n = n + 1;
            end
            if (a_q_rd == a_q_wr) begin
                errors = errors + 1;
                $display("FAIL @%0t : %0s (no byte received)", $time, msg);
            end else begin
                check(a_q[a_q_rd[7:0]] === exp, msg);
                $display("   A rx 0x%02x (expected 0x%02x)", a_q[a_q_rd[7:0]], exp);
                a_q_rd = a_q_rd + 1;
            end
        end
    endtask

    task b_expect;
        input [7:0]     exp;
        input [8*64-1:0] msg;
        integer       n;
        begin
            n = 0;
            while ((b_q_rd == b_q_wr) && (n < 200000)) begin
                @(posedge clk);
                n = n + 1;
            end
            if (b_q_rd == b_q_wr) begin
                errors = errors + 1;
                $display("FAIL @%0t : %0s (no byte received)", $time, msg);
            end else begin
                check(b_q[b_q_rd[7:0]] === exp, msg);
                $display("   B rx 0x%02x (expected 0x%02x)", b_q[b_q_rd[7:0]], exp);
                b_q_rd = b_q_rd + 1;
            end
        end
    endtask

    // peer sends a frame that never gets a stop bit: start + 8 zero data bits
    // + extra_low_bits more bit periods of low, then releases high
    task peer_break_frame;
        input integer extra_low_bits;
        input integer div;
        begin
            while (a_oe || b_oe || (bus !== 1'b1)) @(posedge clk);
            @(posedge clk);
            inj_val = 1'b0;
            inj_oe  = 1'b1;
            repeat ((1 + 8 + extra_low_bits) * div + div / 2) @(posedge clk);
            inj_val = 1'b1;                     // release to mark
            repeat (div) @(posedge clk);
            inj_oe  = 1'b0;
        end
    endtask

    // behavioural peer that drives the shared wire (open drain) with a byte
    task peer_byte_drv;
        input [7:0]   b;
        input integer div;
        integer       n;
        begin
            while (a_oe || b_oe || (bus !== 1'b1)) @(posedge clk);
            @(posedge clk);
            inj_val = 1'b0; inj_oe = 1'b1;      // start bit
            repeat (div) @(posedge clk);
            for (n = 0; n < 8; n = n + 1) begin
                inj_val = b[n];
                repeat (div) @(posedge clk);
            end
            inj_val = 1'b1;                     // stop bit
            repeat (div) @(posedge clk);
            inj_oe = 1'b0;
        end
    endtask

    // pull the wire low immediately, without waiting for the bus to be idle;
    // the supply-strength driver wins even over a node that is transmitting
    task inject_low_now;
        input integer bits;
        input integer div;
        begin
            inj_val = 1'b0;
            inj_oe  = 1'b1;
            repeat (bits * div + div / 2) @(posedge clk);
            inj_oe  = 1'b0;
        end
    endtask

    // inject a low level of n bit periods on the bus (both nodes idle)
    task inject_low;
        input integer bits;
        input integer div;
        begin
            while (a_oe || b_oe || (bus !== 1'b1)) @(posedge clk);
            @(posedge clk);
            // drive for N bit periods plus half a bit, so that "N bits" here
            // unambiguously means "longer than N bit times": the break
            // boundary is not raced with the synchroniser pipeline
            inject_low_now(bits, div);
        end
    endtask

    task wait_idle;
        begin
            @(posedge clk);
            while (!(a_bus_idle && b_bus_idle)) @(posedge clk);
        end
    endtask

    //-------------------------------------------------------------------------
    // scenario
    //-------------------------------------------------------------------------
    integer i;
    integer a_v0, b_v0, a_b0, b_b0, a_f0, b_f0;
    reg [7:0] pat [0:15];

    initial begin
        pat[0] = 8'h00; pat[1]  = 8'hFF; pat[2]  = 8'h55; pat[3]  = 8'hAA;
        pat[4] = 8'h01; pat[5]  = 8'h80; pat[6]  = 8'h3C; pat[7]  = 8'hC3;
        pat[8] = 8'h5A; pat[9]  = 8'hA5; pat[10] = 8'h7E; pat[11] = 8'h81;
        pat[12] = 8'h0F; pat[13] = 8'hF0; pat[14] = 8'h33; pat[15] = 8'hCC;

        $display("=== half-duplex UART self-test ===");

        rst_n = 1'b0;
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);
        check(a_bus_idle === 1'b1 && b_bus_idle === 1'b1, "bus not idle after reset");
        check(bus === 1'b1, "idle bus not at mark level");

        //---------------------------------------------------------------------
        $display("-- test 1: bus loopback A->B");
        //---------------------------------------------------------------------
        for (i = 0; i < 16; i = i + 1) begin
            a_send(pat[i]);
            wait_idle;
            repeat (2) @(posedge clk);
            b_expect(pat[i], "A->B loopback byte mismatch");
        end
        check(a_valid_cnt == 0, "node A received its own transmission");
        check(a_oe_min >= 11 * DIV_A, "driver released before guard elapsed");
        check(a_oe_max <= 11 * DIV_A, "driver held longer than one guard bit");
        check(a_release_bad == 0, "node A released bus at a low level");
        $display("   A driver window = %0d..%0d clocks (frame+guard = %0d)",
                 a_oe_min, a_oe_max, 11 * DIV_A);

        //---------------------------------------------------------------------
        $display("-- test 2: bus loopback B->A");
        //---------------------------------------------------------------------
        for (i = 0; i < 8; i = i + 1) begin
            b_send(pat[i + 8]);
            wait_idle;
            repeat (2) @(posedge clk);
            a_expect(pat[i + 8], "B->A loopback byte mismatch");
        end
        check(b_valid_cnt == 16, "node B received its own transmission");
        check(b_oe_min >= 11 * DIV_A, "node B driver released before guard elapsed");
        check(b_release_bad == 0, "node B released bus at a low level");

        // back-to-back frames in the other direction as well
        a_send(8'hA5); a_send(8'h5A);
        wait_idle;
        repeat (2) @(posedge clk);
        b_expect(8'hA5, "back-to-back byte 1 mismatch");
        b_expect(8'h5A, "back-to-back byte 2 mismatch");

        //---------------------------------------------------------------------
        $display("-- test 3: divisor written in the middle of a byte");
        //---------------------------------------------------------------------
        check(a_baud_active == DIV_A, "unexpected active divisor");
        a_send(8'h3C);                     // start a frame at DIV_A
        wait (a_tx_busy === 1'b1);
        repeat (DIV_A * 3 + DIV_A / 2) @(posedge clk);   // ~3.5 bits in
        check(a_tx_busy === 1'b1, "frame ended too early for this test");
        a_set_div(DIV_B);                  // illegal mid-byte update
        @(posedge clk);
        check(a_baud_pending === 1'b1, "mid-byte divisor write not parked");
        check(a_baud_active == DIV_A, "divisor changed while byte was active");
        // it must stay parked for the rest of the byte
        repeat (DIV_A * 2) @(posedge clk);
        check(a_tx_busy === 1'b1, "frame ended too early for this test");
        check(a_baud_active == DIV_A, "divisor changed mid-byte");
        check(a_baud_pending === 1'b1, "pending flag dropped mid-byte");
        wait_idle;
        repeat (2) @(posedge clk);
        b_expect(8'h3C, "in-flight byte corrupted by divisor write");
        check(a_baud_pending === 1'b0, "pending flag stuck after idle");
        check(a_baud_active == DIV_B, "new divisor not applied at idle");

        // the next frame uses the new divisor and still crosses the bus;
        // node B is retuned while idle, which takes effect immediately
        b_div = DIV_B; b_we = 1'b1;
        @(posedge clk); b_we = 1'b0;
        @(posedge clk);
        check(b_baud_active == DIV_B, "idle-time write not immediate on B");
        a_send(8'h96);
        wait_idle;
        repeat (2) @(posedge clk);
        b_expect(8'h96, "post-update byte mismatch");
        b_div = DIV_A; b_we = 1'b1;
        @(posedge clk); b_we = 1'b0;
        @(posedge clk);

        // update while the bus is already idle takes effect immediately
        a_set_div(DIV_A);
        @(posedge clk);
        check(a_baud_active == DIV_A, "idle-time divisor write not immediate");

        // an update written during the peer's frame must also be deferred
        b_send(8'h5A);
        wait (b_tx_busy === 1'b1);
        repeat (DIV_A * 2) @(posedge clk);
        a_set_div(DIV_B);
        repeat (DIV_A * 2) @(posedge clk);
        check(a_baud_active == DIV_A, "divisor changed during peer frame");
        check(a_baud_pending === 1'b1, "peer-frame write not parked");
        wait_idle;
        repeat (2) @(posedge clk);
        a_expect(8'h5A, "peer byte on new-divisor node mismatch");
        check(a_baud_active == DIV_B, "parked divisor not applied after peer frame");
        a_set_div(DIV_A);
        @(posedge clk);
        check(a_baud_active == DIV_A, "restore divisor failed");

        //---------------------------------------------------------------------
        $display("-- test 4: break interval injection (12 low bit times)");
        //---------------------------------------------------------------------
        a_v0 = a_valid_cnt; b_v0 = b_valid_cnt;
        a_b0 = a_break_cnt; b_b0 = b_break_cnt;
        a_f0 = a_ferr_cnt;  b_f0 = b_ferr_cnt;
        inject_low(12, DIV_A);
        repeat (4 * DIV_A) @(posedge clk);
        check(a_break_cnt > a_b0, "node A missed break interval");
        check(b_break_cnt > b_b0, "node B missed break interval");
        check(a_valid_cnt == a_v0, "node A reported break as data");
        check(b_valid_cnt == b_v0, "node B reported break as data");
        check(a_ferr_cnt > a_f0, "node A missed framing error on break");
        check(b_ferr_cnt > b_f0, "node B missed framing error on break");

        // sync byte 0x55 right after the break must be aligned and decoded
        b_v0 = b_valid_cnt;
        b_send(8'h55);
        wait_idle;
        repeat (2) @(posedge clk);
        a_expect(8'h55, "node A lost sync after break");
        check(b_valid_cnt == b_v0, "node B saw its own sync byte");

        //---------------------------------------------------------------------
        $display("-- test 5: 10 low bit times must be a framing error only");
        //---------------------------------------------------------------------
        a_v0 = a_valid_cnt; b_v0 = b_valid_cnt;
        a_b0 = a_break_cnt; b_b0 = b_break_cnt;
        a_f0 = a_ferr_cnt;  b_f0 = b_ferr_cnt;
        check(a_b0 == 1 && b_b0 == 1, "break accounting baseline unexpected");
        inject_low(10, DIV_A);
        repeat (4 * DIV_A) @(posedge clk);
        check(a_break_cnt == a_b0, "10-bit low run wrongly treated as break");
        check(b_break_cnt == b_b0, "10-bit low run wrongly treated as break");
        check(a_valid_cnt == a_v0, "10-bit low run reported as data");
        check(b_valid_cnt == b_v0, "10-bit low run reported as data");
        $display("   ferr during 10-bit run: A %0d, B %0d",
                 a_ferr_cnt - a_f0, b_ferr_cnt - b_f0);
        check((a_ferr_cnt > a_f0) || (b_ferr_cnt > b_f0),
              "10-bit low run not flagged as framing error");

        // just past the threshold: 11.5 low bit times
        a_v0 = a_valid_cnt; b_v0 = b_valid_cnt;
        a_b0 = a_break_cnt; b_b0 = b_break_cnt;
        inject_low(11, DIV_A);
        repeat (4 * DIV_A) @(posedge clk);
        check(a_break_cnt > a_b0, "11.5-bit low run not reported as break (A)");
        check(b_break_cnt > b_b0, "11.5-bit low run not reported as break (B)");
        check(a_valid_cnt == a_v0, "11.5-bit low run reported as data (A)");
        check(b_valid_cnt == b_v0, "11.5-bit low run reported as data (B)");

        // 10.5 low bit times is still below the threshold (frame low max = 10)
        a_v0 = a_valid_cnt; b_v0 = b_valid_cnt;
        a_b0 = a_break_cnt; b_b0 = b_break_cnt;
        inject_low(10, DIV_A);
        repeat (4 * DIV_A) @(posedge clk);
        check(a_break_cnt == a_b0, "10.5-bit run wrongly treated as break (A)");
        check(b_break_cnt == b_b0, "10.5-bit run wrongly treated as break (B)");
        check(a_valid_cnt == a_v0, "10.5-bit run reported as data (A)");
        check(b_valid_cnt == b_v0, "10.5-bit run reported as data (B)");

        // both nodes must recover and exchange traffic normally
        b_send(8'h69);
        wait_idle;
        repeat (2) @(posedge clk);
        a_expect(8'h69, "node A failed to recover after framing error");
        a_send(8'h96);
        wait_idle;
        repeat (2) @(posedge clk);
        b_expect(8'h96, "node B failed to recover after framing error");

        //---------------------------------------------------------------------
        $display("-- test 6: break longer than one frame, then sync");
        //---------------------------------------------------------------------
        a_v0 = a_valid_cnt; b_v0 = b_valid_cnt;
        a_b0 = a_break_cnt; b_b0 = b_break_cnt;
        inject_low(20, DIV_A);
        repeat (4 * DIV_A) @(posedge clk);
        check(a_break_cnt > a_b0, "node A missed long break");
        check(b_break_cnt > b_b0, "node B missed long break");
        check(a_valid_cnt == a_v0, "long break reported as data (A)");
        check(b_valid_cnt == b_v0, "long break reported as data (B)");

        // While the break is still on the wire neither node may accept a
        // byte (tx_ready low) and a divisor write must stay parked.
        a_b0 = a_break_cnt;               // fresh baseline for this run
        fork
            inject_low(24, DIV_A);
            begin
                // wait until the break has actually been reported while the
                // wire is still held low: the receiver must stay occupied
                // until the peer releases the line
                wait (a_break_cnt > a_b0 && bus === 1'b0);
                repeat (2) @(posedge clk);
                check(a_rx_busy === 1'b1 || bus === 1'b1,
                      "node A re-armed while break still holds the wire");
                check(a_tx_ready === 1'b0,
                      "node A ready to transmit during active break");
                check(b_tx_ready === 1'b0,
                      "node B ready to transmit during active break");
                a_set_div(DIV_B);
                @(posedge clk);
                check(a_baud_active == DIV_A,
                      "divisor changed during active break");
                check(a_baud_pending === 1'b1,
                      "divisor write during break not parked");
            end
        join
        repeat (4 * DIV_A) @(posedge clk);
        check(a_baud_active == DIV_B, "parked divisor not applied after break");
        a_set_div(DIV_A);
        @(posedge clk);

        a_send(8'h55);                    // sync pattern from A
        wait_idle;
        repeat (2) @(posedge clk);
        b_expect(8'h55, "node B lost sync after long break");

        //---------------------------------------------------------------------
        $display("-- test 6b: peer transmits a break out of a data frame");
        //---------------------------------------------------------------------
        // A start bit plus eight zero data bits already holds the line low for
        // 9 bit times; the peer then keeps holding it low past where the stop
        // bit belongs.  The receiver is mid-frame when the run crosses the
        // sync threshold, so the partial byte must be abandoned, not reported.
        a_v0 = a_valid_cnt; b_v0 = b_valid_cnt;
        a_b0 = a_break_cnt; b_b0 = b_break_cnt;

        peer_break_frame(3, DIV_A);        // 9 + 3 = 12 low bit times
        repeat (4 * DIV_A) @(posedge clk);
        check(a_break_cnt > a_b0, "mid-frame break not reported (A)");
        check(b_break_cnt > b_b0, "mid-frame break not reported (B)");
        check(a_valid_cnt == a_v0, "mid-frame break produced data (A)");
        check(b_valid_cnt == b_v0, "mid-frame break produced data (B)");

        // both receivers must realign on the sync byte that follows
        peer_byte_drv(8'h5A, DIV_A);
        a_expect(8'h5A, "sync byte after mid-frame break misaligned (A)");
        b_expect(8'h5A, "sync byte after mid-frame break misaligned (B)");

        //---------------------------------------------------------------------
        $display("-- test 6c: rogue break source over-drives a talking node");
        //---------------------------------------------------------------------
        // The injector uses supply strength, so it wins over a node that is
        // driving.  The node being talked over must not claim a break: it
        // cannot listen to a wire it is driving.
        b_b0 = b_break_cnt;
        b_v0 = b_valid_cnt;
        fork
            b_send(8'h00);
            begin
                wait (b_tx_busy === 1'b1);
                repeat (DIV_A + DIV_A / 2) @(posedge clk);
                inject_low_now(14, DIV_A);
            end
        join
        wait_idle;
        repeat (4 * DIV_A) @(posedge clk);
        check(b_break_cnt == b_b0, "driving node claimed a break (B)");
        check(b_valid_cnt == b_v0, "driving node claimed data from a break (B)");

        // and the bus recovers for normal traffic
        a_send(8'hC9);
        wait_idle;
        repeat (2) @(posedge clk);
        b_expect(8'hC9, "bus did not recover after over-driven break");

        //---------------------------------------------------------------------
        $display("-- test 7: many random bytes across the bus both ways");
        //---------------------------------------------------------------------
        for (i = 0; i < 32; i = i + 1) begin
            if (i % 2 == 0) begin
                a_send(pat[i % 16] ^ 8'hA7);
                wait_idle;
                repeat (2) @(posedge clk);
                b_expect(pat[i % 16] ^ 8'hA7, "random A->B mismatch");
            end else begin
                b_send(pat[i % 16] ^ 8'h5C);
                wait_idle;
                repeat (2) @(posedge clk);
                a_expect(pat[i % 16] ^ 8'h5C, "random B->A mismatch");
            end
        end

        //---------------------------------------------------------------------
        repeat (10) @(posedge clk);
        check(a_rx_during_oe == 0, "node A receiver active during its own drive");
        check(b_rx_during_oe == 0, "node B receiver active during its own drive");
        check(a_spurious == 0, "node A reacted to its own transmission/tail");
        check(b_spurious == 0, "node B reacted to its own transmission/tail");
        check(a_q_rd == a_q_wr, "unexpected extra byte queued at node A");
        check(b_q_rd == b_q_wr, "unexpected extra byte queued at node B");
        if (errors == 0) begin
            $display("=== PASS: all checks succeeded ===");
        end else begin
            $display("=== FAIL: %0d check(s) failed ===", errors);
        end
        $finish;
    end

    initial begin
        #20_000_000;
        $display("=== FAIL: timeout ===");
        $finish;
    end

endmodule

`default_nettype wire
