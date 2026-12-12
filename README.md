# Single-wire half-duplex UART (Verilog-2001)

A synthesizable half-duplex UART for a single shared wire, built to three
requirements:

1. **Direction guard.** After the last stop bit the transmitter keeps driving
   the idle (mark) level for at least `GUARD_BITS` bit periods before releasing
   `line_oe`.  The tail reflection of the final stop edge has decayed by then,
   so the node cannot mistake its own echo for a peer start bit.  The receiver
   is additionally armed only while the transmitter is fully idle.
2. **Break / sync interval.** The line is monitored continuously.  A low run
   longer than 11 bit periods is reported on `rx_break` and never as data,
   even if it began before the receiver was armed or in the middle of a frame.
   A legal 8N1 frame can only hold the line low for 10 bit periods, so the two
   cases cannot be confused.  The receiver waits for the line to return high and re-arms on the
   next falling edge, which realigns it to the following sync byte (e.g.
   `0x55`).  The monitor is held cleared while this node drives, so its own
   low bits are never counted.
3. **Runtime divisor update.** A write to `baud_div` while the transmitter, the
   receiver or the bus is busy is parked in a shadow register
   (`baud_pending`) and applied atomically only when both engines are idle and
   the line is released high.  Every frame latches its own divisor at its start
   edge, so a bit period can never be torn in the middle of a byte.

## Files

| file | contents |
| --- | --- |
| `rtl/half_duplex_uart.v` | core: PLL-free baud counter, TX, RX, break detector, divisor barrier |
| `rtl/half_duplex_uart_pad.v` | inout pad wrapper (the only tri-state logic) |
| `tb/tb_half_duplex_uart.v` | self-checking testbench: two nodes on one wire, pull-up bus, break injector |
| `scripts/synth.ys` | Yosys script; asserts no `$dlatch` / `$latch` / `$sr` |
| `scripts/run_tests.sh` | compile + simulate + synthesize |

## Interface (core)

| signal | dir | meaning |
| --- | --- | --- |
| `baud_div[DIV_W-1:0]`, `baud_we` | in | clocks per bit; write strobe |
| `baud_active`, `baud_pending` | out | divisor in force, parked update |
| `tx_data`, `tx_start`, `tx_ready` | in/out | transmit byte when ready |
| `tx_busy`, `tx_done` | out | frame (incl. guard) active, release pulse |
| `rx_data`, `rx_valid`, `rx_ferr`, `rx_break` | out | received byte and status pulses |
| `rx_busy`, `bus_idle` | out | receiver active, both engines idle |
| `line_oe`, `line_o`, `line_i` | out/in | pad direction, driven value, sampled wire |

`line_oe` is high for the entire frame including the guard window and is
released high, never at a low level.

## Running

```sh
./scripts/run_tests.sh
```

or directly:

```sh
iverilog -g2005 -o tb.vvp tb/tb_half_duplex_uart.v rtl/half_duplex_uart.v
vvp tb.vvp
yosys -q -s scripts/synth.ys
```

## Testbench coverage

Two DUT instances share a tri-state wire with a pull-up, plus a break injector:

* **Bus loopback** both directions, all 16 corner patterns, and 32 random
  bytes; each node must not receive its own transmission.
* **Guard measurements**: the driver window is counted in clocks and must be
  exactly frame + guard (220 clocks for `DIV_A=20`); the wire must be high at
  release; the receiver must never be active during its own drive window.
* **Illegal mid-byte divisor write**: a new divisor is written ~3.5 bit times
  into a frame.  It must stay parked for the rest of the byte, leave the frame
  intact, and take effect only at the idle boundary.  Also checked for a write
  during a peer frame and during an active break interval.
* **Break injection**: low runs of 11.5, 12 and 20 bit times produce `rx_break`
  and no data; runs of 10 and 10.5 bit times produce only a framing error.
  A sweep of injected lengths confirms the threshold sits strictly between 11.0
  and 11.5 bit times.  A sync byte
  immediately after each break must decode correctly; a break that cuts into
  an in-flight frame must abort that frame and realign, and the node that was
  driving must not claim it.  No transmission is started while the break holds
  the wire.

The checks were validated by mutation: removing the guard, arming the receiver
during transmission, applying the divisor immediately, and moving the break
threshold all make the bench fail.
