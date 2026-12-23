# fusb302-rs

Two Rust 2024 `no_std` crates for the onsemi FUSB302B. Neither requires
an allocator, a specific executor or a board support package.

Use **`fusb302-driver` alone** for the controller. It depends on
`embedded-hal-async` and `thiserror`, not on the PD stack or `fusb302-pd`.
The [register coverage map](fusb302-driver/README.md#register-coverage)
describes the hardware interface. The fixed-sink restrictions below apply
to the higher-level transport, not to the driver.

| Crate | Current scope |
| --- | --- |
| [fusb302-driver](fusb302-driver/) | Async configuration, CC/VBUS comparators, VCONN, interrupt handling and RX/TX FIFOs |
| [fusb302-pd](fusb302-pd/) | Fixed-sink attachment, passive capture, CRC-checked framing and a gated `pd-phy` sink adapter |

The PD transport handles one packet at a time, including individual extended
chunks. The application supplies an exclusive I²C transmit gate. SOP MessageID
allocation, chunk reassembly, contract negotiation, power-path limits and
role authorization belong to the application or its PD stack.

For a passive tap use `sniffer::Sniffer`, not a sink with software TX disabled:
an active controller may acknowledge packets autonomously. The [sink adapter](fusb302-pd/README.md#using-the-sink-with-pd-stack-rs)
implements the fixed-sink PHY for [pd-stack-rs](https://github.com/kralonur/pd-stack-rs/tree/22249645f967d7de43a4f338c81746d88b43fa1a).
The application supplies an Embassy time driver, `pd-sink` and its policy.
Cable power, cable queries and BIST require explicit platform authorization.
The default PHY is SOP only; supervised VCONN enables SOP′, and SOP″
requires confirmation of a second active controller. The adapter supports
Carrier Mode and Test Data, not shared capacity policy (PD §§6.4.3, 9.2.28).

Source comments cite **DS** for [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf)
and **PD** for [USB Power Delivery R3.3 V1.0](https://www.usb.org/document-library/usb-power-delivery)
(October 2026). **TC** refers to
[USB Type-C Release 2.5](https://www.usb.org/document-library/usb-type-cr-cable-and-connector-specification-release-25)
(March 2026). Use these editions for section and table numbers. DS Tables 7–8
specify 4–21 V operation at the VBUS pin. The 28 V absolute maximum is
not an operating rating.

Run `bash tools/check-rust.sh` with stable Rust, rustfmt, Clippy and the
`thumbv7em-none-eabihf` target. The checks use simulated buses. See the
[hardware validation checklist](fusb302-pd/README.md#hardware-validation)
before relying on timing, electrical behavior or automatic responses.

## Footprint

`bash tools/footprint.sh` links one transmit and one receive through the
sink adapter for `thumbv7em-none-eabihf`, without an executor, board or
policy engine. It needs `llvm-size`. With rustc 1.100.1, `opt-level=s` and
fat LTO: 20,624 bytes of flash, no static RAM and 1,096 bytes for the whole
exchange future. An exchange with two crossing packets takes 18 I²C
transactions.

Licensed under either [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
