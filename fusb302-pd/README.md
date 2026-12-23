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
   By default SinkTxNG never turns into permission by waiting. A deferred attempt has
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

## Using the sink with pd-stack-rs

Use the application's `pd-sink` and `pd-message` from the
[same Git revision](https://github.com/kralonur/pd-stack-rs/tree/22249645f967d7de43a4f338c81746d88b43fa1a)
as `pd-phy`. Only the PHY is a normal stack dependency here. Configure
the attached controller as above for SOP only, sink/UFP. Give it to
`Sink` **instead of** running your own transport poll loop.

```rust
use core::{convert::Infallible, pin::pin};
use fusb302_driver::tx::GatedBus;
use fusb302_pd::transport::{Error, Platform, Sink};
use pd_sink::{Config, Policy};

async fn attached<B: GatedBus, P: Platform>(
    sink: &mut Sink<B, P>, policy: &mut impl Policy, config: Config<'_>,
) -> Result<Infallible, pd_sink::Error<Error<B::Error>>> {
    let mut phy = pin!(sink.phy());
    pd_sink::run(&mut phy, policy, config).await
}
```

Construct `Sink::new(chip, platform)` for one attachment. Supply only
hardware-safe PDOs in `Config` and choose among offers in `Policy::select`.
Reduce load on `Event::Transition`; only `Event::Contract` after PS_RDY
authorizes the new supply. See the [5 V / 2 A simulated exchange](https://github.com/kralonur/fusb302-rs/blob/main/fusb302-pd/tests/transport/adapter.rs)
for a concrete policy. The engine supplies MessageIDs and `TxMode`: only
`StartAms` requires SinkTxOK at the final gate.

| Result of a normal send | Meaning |
| --- | --- |
| `Discarded` | A verified SOP frame came first and is queued for `receive` |
| `Deferred` | `StartAms` was not submitted, so its MessageID stays unused |
| `NoGoodCrc` | Submitted without a GoodCRC, or not worth sending any more |

An ordinary message waits up to 10 ms for a busy line. A reply is due within
tReceiverResponse (15 ms after the GoodCRC of the message it answers), but the
adapter submits it up to 18 ms: late is better than the Soft Reset that
follows no reply, and the partner waits at least 24 ms (PD Table 7.10). This
includes queuing, policy and bus time, and is checked again under the bus
lease. An independent PD2 command also uses `Normal`; it has no such limit.
After submission a fault is an unacknowledged transmission, never permission
to retry. The controller handles GoodCRC and retries.

The adapter queues up to two crossing frames. Supply a 30-byte RX buffer;
an undersized read remains pending with the frame intact until retried.
There are no unchunked transfers, data-role or power-role swaps.

### SinkTxOK on nonstandard Rd

Default: BC_LVL 3, COMP clear with the open-line threshold. Before pinning
the PHY, call `sink.configure_sink_tx(SinkTx::comparator(mdac, false)).await`
for a board whose Rd makes SinkTxOK read as BC_LVL 2. Use
`arbitration::SinkTx` and a `fusb302_driver::cc::Dac` chosen **for that
board's Rd** between the two Rp levels. The driver checks the route,
writes and verifies MEASURE, and allows 1 ms to settle. Now COMP high
indicates permission. The platform must still independently detect detach.

The second argument independently opts into a **nonstandard** stale
SinkTxNG workaround; `SinkTx::standard(true)` enables it without MDAC.
Both the advisory check and final gate require 100 ms of observed quiet
before overriding. Power loss, activity, nonempty FIFOs, faults, missing
CC, IRQ evidence, reset or submission invalidate the interval. This isn't
proof of continuous silence between polls. Do not use it for compliance.

Provide an Embassy time driver. `Platform::now` defaults to the engine's
`Instant::now`; keep this clock domain. The controller has no wire timestamp:
the adapter uses the IRQ sample before FIFO reads, not later queue delivery.
`Platform::wait` must yield on an interrupt **or** a short timer (e.g. 1 ms).
Bound bus and wake latency on hardware. `Platform::vbus_matches` must
confirm vSafe5V or the disconnect threshold for the requested direction;
return false on stale or indeterminate measurements. VBUSOK alone cannot
establish either threshold (DS Tables 10, 39).

The final SOP transmit gate uses `Platform::vbus_present` (default VBUSOK).
For independent sensing or low-voltage PPS, supply a fresh, contract-qualified
decision (TC Table 4-3) or exclude those contracts. Fail closed on stale
readings. This hook runs inside the bus lease: do not block or start another
transaction. It does not relax SinkTxOK, replace continuous supervision
or expand the chip's 4–21 V recommended VBUS range (DS Tables 7–8).
The lower-level equivalent is `Transport::start_with_vbus`.

Keep the pinned PHY alive for the entire run. A policy timeout can cancel
`receive` even partway through FIFO I/O: the PHY finishes that read on its
next operation. Dropping the **session** during I/O or cancelling a submitted
TX requires recovery. Supervise detach and faults independently; drop the run
on detach or `Platform::on_halt`, reclaim the device with `Sink::into_parts`
and quiesce before reuse. In normal operation a sent or received Hard Reset
**does not end the session**. I_HARDSENT or the 5 ms deadline completes the
signal request, not the VBUS cycle. The PHY forgets stale frames and cable
state, cuts supervised VCONN, resets PD logic, flushes the FIFOs, restores
CONTROL0/1/3 without replaying commands, checks register readback and drains
latched interrupts. A packet that arrives after the flush is kept. The stack handles the transition to default, VBUS waits
and renegotiation. Return to the default load on the policy reset event.

The [simulated reset tests](tests/hard_reset.rs) get `NoResponse` at
3915 ms after three resets on a plain charger. With a partner reset at
100 ms and VBUS off/on at 130/500 ms, contracts occur at 30 and 530 ms
in a single run. These times are model results, not measured hardware.

### VCONN and cable traffic in pd-sink

The default platform refuses `set_vconn` and plug traffic. Enable
`Platform::VCONN_SWAP` only with an independent cutoff surviving detach,
reset, faults and cancellation. The platform must authorize the route,
trip current and ownership via `vconn_route`, verify rail rise **and**
discharge with `vconn_matches`, and budget I²C and sensing time against
the trait's limits. The driver checks the sink/UFP route and vSafe5V,
programs OCP before switching the unused pin, bounds each rail wait to
10 ms plus bus/wake latency and verifies the SOP′/SOP″ filters. Register
readback is not voltage evidence. A local framing failure keeps supervised
VCONN on: recovery verifies the same isolated pin and plug filters, checks
rail evidence again and never writes the power switches. Hard Reset still
cuts VCONN and reports the reset to the stack. BIST is refused while
sourcing VCONN.

Use the stack's swap and cable policy for normal discovery. `Phy::transmit`
and `receive` preserve plug addresses and GoodCRC matching. SOP″ additionally
requires `second_plug` confirmation for this active cable. The stack owns
per-plug IDs. The fixed UFP cannot send DFP-only Cable Reset.
The following standalone DFP diagnostics are **not** for concurrent use
or for sharing MessageIDs with the stack.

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
power or attachment change. `Sink::discover_cable` and `Sink::query_cable` require
exclusive access to the concrete sink outside `pd_sink::run`. These handoffs
require externally established DFP and VCONN roles and are refused while
the PHY owns VCONN.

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
clears and checks BIST_MODE2 and restarts the attached controller without
sending Hard Reset. This also handles peer resets before TX_START or during
the carrier. Only verified recovery releases the cutoff. The stack treats
completion or a received Hard Reset as a transition to default in the same
session. Cancellation or uncertain shutdown leaves the cutoff armed.
Entry must be within 300 ms of request GoodCRC; the carrier must last
30–60 ms (DS Tables 22–23, 25, 28; PD §§7.31.6, 9.2.28.1.1, Table 7.10).

### BIST Test Data

Immediately after `Phy::receive` delivers a policy-approved, nonduplicate
Test Data request, call `Sink::bist_test_data` explicitly. The mode is B31:28
= 1000; ignore B27:0 (PD Table 6.23). The adapter requires a powered SOP-only
sink with matching CC/TX, hardware GoodCRC and no VCONN. Implement
`arm_bist_test_data`, `bist_test_data_valid` and `disarm_bist_test_data`
on `Platform`. Confirm Ready, fixed 5 V, measured vSafe5V and timely entry.
Independently supervise detach, reset, cancellation and stalled I²C.

The controller acknowledges then discards incoming traffic. There is **no
carrier timer**. Only tester Hard Reset followed by verified BIST_TMODE
clear returns success (DS p. 12, Table 25; PD §§6.4.3.1, 9.2.28.2.1).
The adapter restarts the attached controller before releasing supervision.
Policy still owes the transition to default. On failure or cancellation
keep supervision armed and verify shutdown before reuse.
Shared Capacity BIST is deprecated (§6.4.3.2).

## Recovery

The pinned adapter recovers transient controller errors at a verified
boundary, without inferring success. Bad frames are not counted as a
chip failure when hardware verification succeeds. Bus failures, failed
recovery and unsafe armed test states require the supervisor. At the raw `Transport` layer, unresolved collisions, Hard Reset,
malformed RX or cancelled I/O leave the transport halted. Use
`recover_attached` only for a known attached sink route with VCONN, toggle
and BIST off. For an unknown electrical state, do not try to resume. Record `take_flags()` and use `into_device()`
to reclaim the controller. This does not turn off VCONN or stop autonomous
hardware actions. Quiesce the port before calling `transport::recover`.
It requires TX, CC reception, toggle and VCONN off; it resets local PD
logic, flushes both FIFOs and checks live status. Inspect the returned
interrupts before reconfiguration. It does **not** send a Hard Reset,
restore an electrical state, or authorize resuming a contract.

The policy layer owns SOP MessageID counters, duplicate suppression, Soft_Reset
responses, power transitions and attachment. The lower-level transport needs no particular
executor or time driver. The host tests simulate I²C; they do not verify wire timing.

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
