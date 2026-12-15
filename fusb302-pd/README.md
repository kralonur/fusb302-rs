# fusb302-pd

Allocation-free USB PD framing and asynchronous sink transport for the FUSB302B.
**DS** refers to [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf).
**PD** refers to USB Power Delivery R3.2 V1.2 (August 2026).

## Framing

Use `decode` for captures or `read_frame` at a known, completed RX boundary.
Both check the SOP* token, header, length and software CRC. `Frame::data()`
retains the wire bytes between the message header and CRC. For extended
packets, `Frame::extended()` separates the payload from the extended header
and padding (PD Tables 6.3, 6.48).

A packet fits in a 35-byte RX buffer, including the token and CRC. This
supports individual chunks of a block up to 260 bytes, chunk requests,
and unchunked payloads up to 26 bytes. Longer **unchunked** packets are
unsupported: do not advertise unrestricted unchunked capability. The caller
owns chunk ordering, requests and reassembly (PD §6.1.4; DS Tables 40–42).

## Sink transport

1. Configure an attached sink, settled CC measurement, VBUS sensing,
   SOP filters, TX pin and hardware GoodCRC. Start at a known FIFO boundary.
   Give `transport::Transport` sole ownership of the controller.
2. For TX implement `fusb302_driver::tx::GatedBus`. Hold one bus lease from
   sampling STATUS0/1 through TXON. Bound that delay on the actual target;
   a shared async bus alone does not guarantee tSinkDelay (5 ms maximum,
   PD §7.2 and Table 7.9).
3. Call `start` with the SOP address, wire bytes (no CRC), access class and
   a monotonic millisecond clock. Use `Access::StartPd3Contract` for a new
   sink AMS under a PD3 explicit contract, **including cable traffic**.
   SinkTxNG never turns into permission by waiting. A deferred attempt has
   not written the FIFO. Service RX and reassess policy before another start.
4. Call `poll` on interrupts, again while `rx_pending`, and periodically
   while waiting for TX confirmation. Use the same clock. Handle both the
   received frame and TX result: a response can arrive during the wait.
   Process or copy each borrowed frame before reusing the buffer.
5. Only a CRC-checked GoodCRC for the pending SOP* and MessageID can
   acknowledge TX. The first observation anchors response timing. Without
   I_TXSENT, confirmation waits for the 15 ms firmware observation window
   and empty TX FIFO. This is not the hardware CRC timer. Hardware performs
   retries; do not layer a software retry loop on top (DS Tables 12, 25, 35).

## Recovery

A collision, Hard Reset, uncertain I/O, malformed RX or cancelled in-flight
operation halts the transport. Record `take_flags()` and use `into_device()`
to reclaim the controller. This does not turn off VCONN or stop autonomous
hardware actions. Quiesce the port before calling `transport::recover`.
It requires TX, CC reception, toggle and VCONN off; it resets local PD
logic, flushes both FIFOs and checks live status. Inspect the returned
interrupts before reconfiguration. It does **not** send a Hard Reset,
restore an electrical state, or authorize resuming a contract.

The policy layer owns MessageID counters, duplicate suppression, Soft_Reset
responses, power transitions and attachment. No executor or timer crate is
required. The host tests simulate I²C; they do not verify wire timing.
