# fusb302-rs

Use the onsemi FUSB302B USB Type-C controller over async I²C or decode USB
Power Delivery (PD) packets on your computer. Both Rust 2024 crates are
`no_std`. Neither requires an allocator, a specific executor or a board
support package.

## Main features

| Task | What you need |
| --- | --- |
| [Read registers](#read-the-controller), handle interrupts or use the FIFOs | [`fusb302-driver`](fusb302-driver/README.md) alone, no PD stack |
| [Decode a packet without hardware](#decode-a-packet-without-hardware), capture traffic or detect sink attachment | [`fusb302-pd`](fusb302-pd/README.md), built on the driver |
| Negotiate a power contract as a sink | The [sink adapter](fusb302-pd/README.md#using-the-sink-with-pd-stack-rs), `pd-sink` and your policy |

```mermaid
flowchart TD
    app["Your firmware"] -->|Registers| driver["fusb302-driver"]
    app -->|Capture| pd["fusb302-pd"]
    app -->|Contracts| stack["pd-sink + policy"]
    stack -->|Sink PHY| pd
    pd --> driver
    driver -->|I²C| chip["FUSB302B"]
```

## Read the controller

Both crates are available from Git, not crates.io. In your firmware project,
add the driver and the async I²C traits:

```sh
cargo add embedded-hal-async@1
cargo add fusb302-driver --git https://github.com/kralonur/fusb302-rs \
  --rev cb1aaf6824c3
```

Follow the [snapshot example](fusb302-driver/README.md) with your board's
I²C bus and the seven-bit address for your part suffix. `snapshot()` reads
the device ID, configuration and status without clearing interrupts or
consuming packets. The reads are not atomic.

The [register coverage map](fusb302-driver/README.md#register-coverage)
also covers CC and VBUS comparators, VCONN and the RX/TX FIFOs.

## Decode a packet without hardware

Try `fusb302-pd` on your computer with stable Rust. This example uses the
`Accept` packet from a [simulated 5 V / 2 A exchange](fusb302-pd/tests/transport/adapter.rs).
It needs neither an I²C bus nor an async runtime.

```sh
cargo new --bin decode-pd
cd decode-pd
cargo add fusb302-pd --git https://github.com/kralonur/fusb302-rs \
  --rev cb1aaf6824c3
```

Replace `src/main.rs` with:

```rust
use fusb302_pd::{FrameError, decode};

fn main() -> Result<(), FrameError> {
    // RX FIFO: one SOP token, two header bytes and four CRC bytes.
    let packet = [0xe0, 0xa3, 0x03, 0x6f, 0xac, 0xfa, 0x5d];
    let (frame, used) = decode(&packet)?;
    let header = frame.header();
    println!("{:?}: header {header:#06x}, {used} bytes", frame.sop());
    Ok(())
}
```

Run `cargo run --quiet`. You should see:

```text
Partner: header 0x03a3, 7 bytes
```

`Partner` identifies the SOP token, and the byte count includes the token
and CRC. `decode` checks framing and CRC, not whether you can draw power.
With `pd-sink`, wait for `Event::Contract` after `PS_RDY` before increasing
the load. `Accept` alone is not enough.

## Working with hardware

**VBUS pin limits:** The recommended operating range is **4–21 V**
(DS Tables 7–8). The 28 V absolute maximum is not an operating rating.

- **Passive capture:** Use [`sniffer::Sniffer`](fusb302-pd/README.md#passive-capture)
  on an electrically passive tap. Disabling software transmission on an
  active sink is not enough: the controller can acknowledge packets on its own.
- **Fixed sink:** The [transport](fusb302-pd/README.md#sink-transport) handles
  one packet at a time, including individual extended chunks. For transmission,
  implement `fusb302_driver::tx::GatedBus` to keep exclusive I²C access from
  the final status check through TX submission. The fixed-sink restriction
  does not apply to the standalone driver.
- **Policy:** The application or its PD stack owns SOP MessageIDs, chunk
  reassembly, contract negotiation, power-path limits and role authorization.
  For the [`pd-stack-rs` integration](fusb302-pd/README.md#using-the-sink-with-pd-stack-rs),
  provide an Embassy time driver and use `pd-sink` and `pd-message` from
  [the same revision as `pd-phy`](https://github.com/kralonur/pd-stack-rs/tree/22249645f967d7de43a4f338c81746d88b43fa1a).
- **Cable traffic and testing:** Cable power, cable queries and BIST require
  explicit platform authorization. The adapter defaults to SOP only. Supervised
  VCONN enables SOP′; SOP″ also requires confirmation of a second active
  controller. The adapter supports Carrier Mode and Test Data, not shared
  capacity policy (PD §§6.4.3, 9.2.28).

## API docs and checks

From the repository root, generate the API reference with
`cargo doc --workspace --locked --no-deps --open`.

Run `bash tools/check-rust.sh` with stable Rust, rustfmt, Clippy and the
`thumbv7em-none-eabihf` target. The tests use simulated buses. Follow the
[hardware validation checklist](fusb302-pd/README.md#hardware-validation)
before relying on timing, electrical behavior or automatic responses.

## Footprint

`bash tools/footprint.sh` links one transmit and one receive through the
sink adapter for `thumbv7em-none-eabihf`, without an executor, board or
policy engine. It needs `llvm-size`. With rustc 1.100.1, `opt-level=s` and
fat LTO: 20,624 bytes of flash, no static RAM and 1,096 bytes for the whole
exchange future. An exchange with two crossing packets takes 18 I²C
transactions.

## References

Source comments use these editions for section and table numbers:

- **DS:** [onsemi FUSB302B/D, Rev. 5](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf) (August 2021)
- **PD:** [USB Power Delivery R3.3 V1.0](https://www.usb.org/document-library/usb-power-delivery) (October 2026)
- **TC:** [USB Type-C Release 2.5](https://www.usb.org/document-library/usb-type-cr-cable-and-connector-specification-release-25) (March 2026)

## License

Licensed under either [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
