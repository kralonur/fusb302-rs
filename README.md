# fusb302-rs

Two Rust 2024 `no_std` crates for the onsemi FUSB302B. Neither requires
an allocator, a specific executor or a board support package.

| Crate | Current scope |
| --- | --- |
| [fusb302-driver](fusb302-driver/) | Async configuration, CC/VBUS comparators, VCONN, interrupt handling and RX/TX FIFOs |
| [fusb302-pd](fusb302-pd/) | CRC-checked framing, bounded extended packets and gated sink transport |

The PD transport handles one packet at a time, including individual extended
chunks. The application supplies an exclusive I²C transmit gate. MessageID
allocation, chunk reassembly, contract negotiation, power-path limits and
role authorization belong to the application or its PD stack.

Source comments cite **DS** for [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf)
and **PD** for USB Power Delivery R3.2 V1.2 (August 2026). DS Tables 7–8
specify 4–21 V operation at the VBUS pin. The 28 V absolute maximum is
not an operating rating.

Run `bash tools/check-rust.sh` with stable Rust, rustfmt, Clippy and the
`thumbv7em-none-eabihf` target. The checks do not exercise hardware.

Licensed under either [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
