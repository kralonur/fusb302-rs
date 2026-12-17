# fusb302-pd

Allocation-free USB PD framing and asynchronous sink transport for the FUSB302B.
**DS** refers to [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf).
**PD** refers to [USB Power Delivery R3.3 V1.0](https://www.usb.org/document-library/usb-power-delivery)
(October 2026) and **TC** to
[USB Type-C Release 2.5](https://www.usb.org/document-library/usb-type-cr-cable-and-connector-specification-release-25)
(March 2026). PD2 and PD3 denote wire revisions 2.0 and 3.x (PD Table 6.2).

A session that already owns the FIFO and read-clear interrupts can use
`arbitration::Access::line_ready`, `transport::Pending` and `cable` settings
without running another transport. The owner must supervise VBUS separately,
authorize the physical route and retain exclusive access through TX submission.

## Fixed sink attachment

`attach::SinkAttach` tracks a non-accessory receptacle sink. It does not
write registers. With Rd on both pins and VCONN off, call `observe` with
monotonic milliseconds, a settled CC1/CC2 measurement pair, and qualified
VBUS at least every 3 ms. It requires one unambiguous Rp orientation for
110 ms and detected VBUS. A brief open or signaling activity on the
candidate pin is tolerated for less than 15 ms since the last quiet Rp,
only with the other pin open. A missed scan restarts qualification. A
fresh, quiet Rp is required to attach (TC §4.5.2.2.4.2, Table 4-34;
PD §7.31.3.1, Table 7.10; DS Table 37).

After attachment keep Rd on the active pin. Call `observe_vbus` without
rerouting CC. Use contract-appropriate disconnect thresholds and report
loss within 40 ms including measurement latency; exclude resets and power
role swaps (TC §4.5.2.2.5.2). On detach, end the session and reconfigure
before scanning again. Neither the selected pin nor VBUSOK authorizes a
load or establishes vSafe5V (DS Tables 10, 37).

## Framing

Use `decode` for captures or `read_frame` at a known, completed RX boundary.
After independently establishing a completed, nonempty FIFO, `read_nonempty`
skips the status read. For standard-only captures, `read_standard_nonempty`
stops at the first extended header indication; discard the rest before reuse.
All readers check the SOP* token, header, length and software CRC before
returning a frame. `Frame::data()`
retains the wire bytes between the message header and CRC. For extended
packets, `Frame::extended()` separates the payload from the extended header
and padding (PD Tables 6.3, 6.57).

A packet fits in a 35-byte RX buffer, including the token and CRC. This
supports individual chunks of a block up to 260 bytes, chunk requests,
and unchunked payloads up to 26 bytes. Longer **unchunked** packets are
unsupported: do not advertise unrestricted unchunked capability. The caller
owns chunk ordering, requests and reassembly (PD §§6.1.4, 6.5.1.1, Tables
6.57, 6.74; DS p. 11, Tables 40–42). For chunk numbers 10–15 the active
transport ignores an otherwise valid packet only after consuming its bounded
length and checking its CRC. Diagnostic readers report
`FrameError::InvalidChunkNumber`. Bad CRC and uncertain alignment still
halt active reception. Extended cable requests must be chunked.

## Passive capture

Give `sniffer::Sniffer` a dedicated, electrically passive tap at a known
FIFO boundary. Select one settled CC input, open both terminations, power
the receiver and measurement block (`Power::Measure` or `Power::All`), and
choose the SOP* filters. Disable TX, AUTO_CRC, AUTO_PRE, VCONN, toggle,
BIST, automatic retries and resets (DS pp. 11, 20–23).

```rust
use embedded_hal_async::i2c::I2c;
use fusb302_driver::Fusb302;
use fusb302_pd::sniffer::{Error, Sniffer};

async fn start_capture<B: I2c>(tap: Fusb302<B>) -> Result<Sniffer<B>, Error<B::Error>> {
    let mut capture = Sniffer::new(tap);
    capture.check().await?;
    Ok(capture)
}
```

The first `poll` checks setup if you haven't already. Call `check` periodically
to catch changes. Neither operation writes configuration or transmits.
Poll on IRQ and periodically, repeating while `rx_pending`. GoodCRC and
duplicate frames remain visible. A local GoodCRC **sent** interrupt means
the tap is active and halts capture. On error or cancelled I/O, collect
`take_flags()` and reclaim the chip with `into_device()`. The sniffer does not
select orientation, flush a live FIFO or make an active port passive.

## Sink transport

1. Configure an attached sink, settled CC measurement, VBUS sensing,
   SOP filters, TX pin and hardware GoodCRC (AUTO_CRC set and AUTO_PRE
   clear; DS p. 11, Tables 19, 22–23). Start at a known FIFO boundary.
   Give `transport::Transport` sole ownership of the controller.
2. For TX implement `fusb302_driver::tx::GatedBus`. Hold one bus lease from
   sampling STATUS0/1 through TXON. Bound that delay on the actual target;
   a shared async bus alone does not guarantee tSinkDelay (5 ms maximum,
   PD §7.2 and Table 7.10).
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
   retries; do not layer a software retry loop on top (DS Tables 12, 25, 35;
   PD §§6.1.2–3, 9.1.2.2.1.6).
6. On I_COLLISION the attempted transmission did not occur, but RX continues
   (DS Table 39). A valid crossing SOP interrupts TX; the transport preserves
   the packet, flushing and verifying only residual TX bytes if necessary
   (DS Tables 22, 38; PD §7.3, Table 7.3). Conflicting TX evidence or a
   collision without a completed SOP by the confirmation deadline halts
   the session. No automatic retry is inferred from noise.

## Using the sink with usbpd

`transport::Sink` implements [the pinned fork's Driver](https://github.com/kralonur/usbpd/blob/a2e7c0725b692b2e854937443329f67a64c1075c/usbpd-traits/src/lib.rs).
Use the **same Git source and revision** for your protocol stack. Configure
the attached sink as above, with SOP only. The adapter handles hardware
retries, matching GoodCRC timing and up to two messages arriving during TX.
It never passes cable traffic to the SOP protocol layer. Cable access and
BIST are disabled by default.

```rust
use fusb302_driver::{Fusb302, tx::GatedBus};
use fusb302_pd::transport::{Platform, Sink};
use usbpd_traits::Driver;

fn attached_sink<B: GatedBus, P: Platform>(chip: Fusb302<B>, port: P) -> impl Driver {
    Sink::new(chip, port)
}
```

Implement `Platform` with a monotonic clock, a wait that wakes on interrupts
**and** a short timer, and an AMS classifier. A Request that answers
Source_Capabilities is a response; a new Request under an explicit PD3
contract needs SinkTxOK. The wire bytes alone cannot tell them apart.

`wait_for_vbus` and the final SOP transmit gate use `Platform::vbus_present`.
The default checks VBUSOK, not voltage safety or attachment. DS Table 10
lists a 4.0 V maximum threshold; Table 39 describes a 4.5 V transition.
Do not infer a precise disconnect threshold from this bit. For independent
sensing or low-voltage PPS, supply a fresh, contract-qualified decision
(TC Table 4-3) or exclude those contracts. Fail closed on stale readings.
This hook runs inside the bus lease: do not block or start another bus
transaction. It does not relax SinkTxOK, replace continuous supervision
or expand the chip's 4–21 V recommended VBUS range (DS Tables 7–8).
The lower-level equivalent is `Transport::start_with_vbus`.

Supervise the session and use `Platform::on_halt` to signal the owner.
Cancelling an idle receive wait is safe. Cancelling I/O or a submitted
transmission requires recovery; the next call signals the halt and parks
rather than repeating the operation in the stack's retry loop. After a
sent or received Hard Reset the session ends. On transmit, I_HARDSENT or
the 5 ms deadline completes the protocol request (PD §7.31.10.1); neither
confirms that VBUS cycled. The application must handle transition to default
and establish a fresh session. A Soft_Reset crossing TX is queued for the
next receive; the transmit reports `Discarded`, not proof it was unsent.

### One SOP′ Discover Identity attempt

Only opt in through `Platform::cable_ready` when Ready as sink/DFP and
already the VCONN Source, with an explicit PD3 fixed 5 V contract and
measured vSafe5V (4.75–5.5 V, PD Table 4.9). Allow 50 ms from the later
of VCONN and VBUS for the marker (TC Table 4-24). Keep monitoring both
rails and the roles throughout. The adapter checks the active Rd, CC,
TX and opposite VCONN routing, SOP-only filters and PD3 auto-retry
configuration. It does not swap roles or turn VCONN on or off.

Use `CableStart::Fresh` only for known fresh SOP′ state. After a VCONN
swap use `AfterVconnSwap`: the adapter first synchronizes with SOP′
Soft_Reset and Accept (PD §§6.1.3.2, 7.1.1). Both starts use the PD3
SinkTxOK gate, even if the cable answers at PD2. The VDM timer starts
at the observed GoodCRC, not late TX confirmation. PD3 requests use 50 ms
(PD §7.31.11.1, Table 7.10). For PD2 compatibility the adapter uses 30 ms.
SOP traffic takes priority and is queued with its original IDs.

Normal returns restore and verify CONTROL1 and CONTROL3. `Deferred` means
nothing was submitted. After submission, `Timeout` means no identity result,
including interruption by SOP; it does **not** prove an unmarked cable.
Do not automatically retry or recreate a session to reset cable IDs. No
SOP″ discovery, mode entry, or power authorization is inferred from VDOs.
After an error or cancellation, supervise recovery; cable reception may
still be enabled and VCONN remains the application's responsibility.
A failed synchronization requires policy recovery, not a fresh probe
(PD §§7.7, 9.2.26.2.3). This adapter does not issue Cable Reset.

### Follow-up cable queries

After an Identity ACK, authorize each `Sink::query_cable` separately
with `Platform::allow_cable_query`. Keep `cable_ready` valid for the same
attachment and uninterrupted VCONN tenure. Both checks run at the final
bus gate and during the exchange. Revoke access permanently if roles,
power or attachment change. These methods supplement the fork's `Driver`;
the application must have exclusive access to the concrete sink.

| `CableQuery` | Eligibility and response | PD reference |
| --- | --- | --- |
| `Svids` | Modal cable, SOP′. Up to 12 SVIDs per page in wire order. | Table 6.55, §8.6.2 |
| `Modes(svid)` | Nonzero SVID from the current page. Up to six opaque VDOs. | §§6.4.12.5, 8.6.3 |
| `Status` | PD3 SOP′, active or optionally passive. Two-byte cable SDB, not partner status. | §6.3.18, Table 6.61 |
| `SecondStatus` | PD3 SOP″ only for an active cable with a second controller. | Tables 6.47, 7.5 |
| `Manufacturer` | PD3 SOP′. VID, PID and 0–21 bytes before the required NUL. | Tables 6.65–66 |
| `Revision` | PD3 active cable SOP′. Raw Revision Message Data Object. | Table 6.31, §7.25 |

SOP′ discovery applies to both plugs; **never send discovery to SOP″**
(§8.7.1.2). SOP′ and SOP″ maintain separate MessageIDs and duplicate
history. After a VCONN swap the first SOP″ query also performs its own
Soft_Reset/Accept (§§7.1.1, 7.32.1). Follow-ups retain the common
PD and structured VDM versions (§§6.1.3.2, 8.5.1).

Request modes of interest before advancing the page. While `more` is true,
request the next page; a lost GoodCRC can repeat a page. Deduplicate IDs
and bound attempts in application policy (§8.6.2.1). No automatic paging,
mode entry or retry. After BUSY, wait at least 50 ms (§7.31.11.4); don't
retry a NAK (§8.6). `Deferred` means the requested query was not sent,
though plug synchronization may have completed. A timed-out or preempted
query retires cable access. Check `halted()` after errors: an unapproved
query is refused before I/O, whereas a failed handoff requires recovery.

### BIST Carrier Mode

After delivering a carrier request, the adapter accepts one immediate
`transmit_bist_carrier` call. `Platform::arm_bist_cutoff` must verify Ready,
fixed PDO 1 and measured vSafe5V, bound request-to-start latency including
FIFO time, and arm an **independent** shutdown that survives lost I²C or
a cancelled future. Otherwise leave it disabled. The adapter targets 45 ms,
clears and checks BIST_MODE2, resets local PD logic and ends the session
without sending Hard Reset. The supervisor owns transition to default.
Entry must be within 300 ms of request GoodCRC; the carrier must last
30–60 ms (DS Tables 22–23, 25, 28; PD §§7.31.6, 9.2.28.1.1, Table 7.10).

### BIST Test Data

Immediately after `Driver::receive` delivers a policy-approved, nonduplicate
Test Data request, call `Sink::bist_test_data` explicitly. The mode is B31:28
= 1000; ignore B27:0 (PD Table 6.23). The adapter requires a powered SOP-only
sink with matching CC/TX, hardware GoodCRC and no VCONN. Implement
`arm_bist_test_data`, `bist_test_data_valid` and `disarm_bist_test_data`
on `Platform`. Confirm Ready, fixed 5 V, measured vSafe5V and timely entry.
Independently supervise detach, reset, cancellation and stalled I²C.

The controller acknowledges then discards incoming traffic. There is **no
carrier timer**. Only tester Hard Reset followed by verified BIST_TMODE
clear returns success (DS p. 12, Table 25; PD §§6.4.3.1, 9.2.28.2.1).
Then transition to default. Every armed exit ends the session. On failure
or cancellation keep supervision armed and verify shutdown before reuse.
Shared Capacity BIST is deprecated (§6.4.3.2).

## Recovery

An unresolved collision, Hard Reset, uncertain I/O, malformed RX or cancelled in-flight
operation halts the transport. Record `take_flags()` and use `into_device()`
to reclaim the controller. This does not turn off VCONN or stop autonomous
hardware actions. Quiesce the port before calling `transport::recover`.
It requires TX, CC reception, toggle and VCONN off; it resets local PD
logic, flushes both FIFOs and checks live status. Inspect the returned
interrupts before reconfiguration. It does **not** send a Hard Reset,
restore an electrical state, or authorize resuming a contract.

The policy layer owns SOP MessageID counters, duplicate suppression, Soft_Reset
responses, power transitions and attachment. No executor or timer crate is
required. The host tests simulate I²C; they do not verify wire timing.

## Hardware validation

Before deployment, use independent measurements and a PD analyzer to verify:

- CC settling, debounce and contract-specific VBUS loss on both orientations
  (TC Tables 4-3, 4-34). Validate the VBUS pin's electrical limits separately.
- Time from status sampling to TXON under bus contention, retry counts,
  collision behavior and GoodCRC roles, address, ID and timing for every
  enabled SOP* (DS Tables 19, 22–25, 39–42; PD §§7.2–3, 7.32).
- VCONN qualification, fault handling, per-plug synchronization and return
  to SOP-only reception (TC Table 4-24; PD §7.1.1).
- Actual carrier entry, duration and independent cutoff; Test Data GoodCRC
  under sustained traffic and verified exit on tester Hard Reset. Verify
  recovery after cancellation and bus loss (PD §§7.31.6, 9.2.28).

These are physical acceptance checks, not claims of USB-IF compliance.
