# fusb302-rs

Two Rust 2024 `no_std` crates for the onsemi FUSB302B. Neither requires
an allocator, a specific executor or a board support package.

Use **`fusb302-driver` alone** for the controller. It depends on
`embedded-hal-async` and `thiserror`, not on `usbpd` or `fusb302-pd`.
The [register coverage map](fusb302-driver/README.md#register-coverage)
describes the hardware interface. The fixed-sink restrictions below apply
to the higher-level transport, not to the driver.

| Crate | Current scope |
| --- | --- |
| [fusb302-driver](fusb302-driver/) | Async configuration, CC/VBUS comparators, VCONN, interrupt handling and RX/TX FIFOs |
| [fusb302-pd](fusb302-pd/) | Fixed-sink attachment, passive capture, CRC-checked framing and a gated `usbpd-traits` sink adapter |

The PD transport handles one packet at a time, including individual extended
chunks. The application supplies an exclusive I²C transmit gate. SOP MessageID
allocation, chunk reassembly, contract negotiation, power-path limits and
role authorization belong to the application or its PD stack.

For a passive tap use `sniffer::Sniffer`, not a sink with software TX disabled:
an active controller may acknowledge packets autonomously. The sink adapter
targets the [maintained trait fork](https://github.com/kralonur/usbpd/tree/599547121e8ca0eee1ba776de86ede92dcee4a4f/usbpd-traits),
not the registry crate of the same version. Cable queries and BIST require
explicit platform authorization. Discovery uses SOP′ only; SOP″ is for a
second active controller's Status, not another discovery pass (PD Table 7.5,
§8.7.1.2). The adapter supports Carrier Mode and Test Data, not shared
capacity policy (PD §§6.4.3, 9.2.28).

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

Licensed under either [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
