# fusb302-driver

Async, allocation-free access to the FUSB302B over seven-bit I²C.
**DS** references are to [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf).

```rust
use embedded_hal_async::i2c::I2c;
use fusb302_driver::{Address, Fusb302, Snapshot};

async fn inspect<B: I2c>(bus: &mut B) -> Result<Snapshot, B::Error> {
    // Choose the address by part suffix (DS Table 15).
    Fusb302::new(bus, Address::B).snapshot().await
}
```

- `snapshot()` and `status()` leave interrupt latches and the FIFO alone.
  Sequential reads are not atomic (DS Figure 15 and Table 16).
- `take_interrupts()` clears events as it reads them (DS Tables 35, 36, 39).
- `read_fifo()` consumes bytes (DS Table 40). Use the leading token to
  identify each packet, not the last-packet flags in STATUS1 (DS Tables 38, 42).

This version does not configure the port. A raw BC_LVL reading does not
establish attachment or permission to draw current (DS Table 37).
