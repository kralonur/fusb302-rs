# fusb302-driver

Async, allocation-free access to the FUSB302B over seven-bit I²C.
Use this crate on its own with `embedded-hal-async`. No PD stack required.
The caller chooses roles, authorizes power and transmissions, and owns
protocol timing and recovery.
**DS** references are to [onsemi FUSB302B/D, Rev. 5 (August 2021)](https://www.onsemi.com/download/data-sheet/pdf/fusb302b-d.pdf).

```rust
use embedded_hal_async::i2c::I2c;
use fusb302_driver::{Address, Fusb302, Snapshot};

async fn inspect<B: I2c>(bus: &mut B) -> Result<Snapshot, B::Error> {
    // Choose the address by part suffix (DS Table 15).
    Fusb302::new(bus, Address::B).snapshot().await
}
```

## Register coverage

Addresses are hexadecimal (DS Table 16). This maps hardware operations, not
protocol features or results of tests on silicon.

| Address | Driver interface | DS tables |
| --- | --- | --- |
| 01 | Device ID via `snapshot` or `read_register` | 17 |
| 02–05 | Terminations, CC/VBUS selection, VCONN, TX, GoodCRC, slicer | 18–21 |
| 06–09 | `Control0`–`Control3`, TX start, flush, BIST, Hard Reset | 22–25 |
| 0A, 0E–0F | `set_interrupt_masks` | 26, 30–31 |
| 0B–0D | Power presets or individual blocks, local resets, OCP trip | 27–29 |
| 10 | `set_control4` (audio toggle exit) | 16, 32 |
| 3C–3D | `read_register` with `register::status0a` / `status1a` masks, `toggle_status` | 33–34 |
| 3E–3F, 42 | `take_interrupt` or `take_interrupts` (read-clear) | 35–36, 39 |
| 40–41 | `status` | 37–38 |
| 43 | `read_fifo`, `load_tx`, `submit_tx`, `submit_if` | 40–42 |

- `read_register(register::Readable::…)` reads one non-destructive byte.
  The enum excludes RESET, interrupt latches, FIFOS and undefined addresses.
  Ignore reserved bits (DS Table 16 note 9).
- `snapshot()` and `status()` leave interrupt latches and the FIFO alone.
  Use `snapshot_by_register()` for exact failure attribution: it reads one
  byte at a time in `SNAPSHOT_REGISTERS` order instead of four bursts.
  Neither form is atomic (DS Figure 15 and Table 16).
- `take_interrupts()` clears events as it reads them (DS Tables 35, 36, 39).
  Use `take_interrupt(Interrupt::…)` for one latch at a time when the owner
  must record each cleared byte before attempting the next read.
- `read_fifo()` consumes bytes (DS Table 40). Use the leading token to
  identify each packet, not the last-packet flags in STATUS1 (DS Tables 38, 42).

## Manual measurement

With autonomous toggle and TX routing disabled, configure terminations for
your role, enable measurement power, select an input, then allow the analog
path to settle. The driver does not assume a board-specific settling time.

While one pin supplies VCONN, pass `Termination::Open` for that pin to
`set_terminations()`. You can change the other pin's termination or
threshold, select VBUS, or disconnect measurement without turning off
VCONN. Never select the powered pin for measurement.

```rust
use embedded_hal_async::{delay::DelayNs, i2c::I2c};
use fusb302_driver::{Fusb302, cc::{Cc, Dac, Measurement, RouteError}};

// The caller has already configured terminations and Power::Measure.
async fn sample<B: I2c>(
    chip: &mut Fusb302<B>, delay: &mut impl DelayNs, settle_us: u32, threshold: Dac,
) -> Result<Measurement, RouteError<B::Error>> {
    chip.select_cc(Cc::Cc1, threshold).await?;
    delay.delay_us(settle_us).await;
    chip.measurement().await
}
```

- A quiet BC_LVL sample does not establish attachment or permission to draw
  current (DS Table 37). `toggle_status()` reports the hardware's orientation
  result (DS Table 34), not a complete Type-C state machine.
- `select_vbus()` disconnects CC measurement first. COMP compares against
  the selected threshold, not a calibrated voltage. DS Table 20 specifies
  420 mV per VBUS step; DS Table 8 still limits normal operation to 21 V.
- `set_over_current()` sets the trip point with both VCONN switches off.
  `enable_vconn()` requires independent authorization. It sets the trip
  threshold before routing the opposite pin, but cannot establish that a
  cable is present, the rail is valid or another port is not driving it.
  Monitor OCP and temperature faults (DS Tables 10, 29, 35, 38).
  `disable_vconn()` leaves the previously powered pin open. It skips the
  write if already off and refuses to change routing during toggle.

## Configuration and transmission

CONTROL0–4 setters replace whole registers. Flushing FIFOs and sending
Hard Reset are separate commands (DS Tables 22–25). Local device and PD
logic resets use RESET (DS Table 28). `set_power_blocks()` controls all four
POWER enables; prefer `set_power()` presets for ordinary operation.

With toggle stopped, set `Control4::exit_on_audio` to allow an Ra/Ra result
even with `Control2::rd_only`. Then start toggle via `set_control2()`.
The driver writes and verifies bit 0 at **0x10** (DS Table 16), matching
Fairchild's [register definition](https://android.googlesource.com/kernel/msm/+/android-7.1.0_r0.2/drivers/usb/fusb302/core/fusb30X.h#54)
and [audio setting](https://android.googlesource.com/kernel/msm/+/android-7.1.0_r0.2/drivers/usb/fusb302/core/TypeC.c#188).
It never accesses 0x00, the conflicting address printed in DS Table 32.

`set_transmitter()` selects one CC pin and optionally enables automatic
GoodCRC. Both `set_control0()` and `set_transmitter()` reject combining
AUTO_PRE and AUTO_CRC with `RouteError::AutoPreamble` before writing
(DS p. 11, Tables 19, 22). Enable the corresponding SOP* filter for
automatic responses beyond SOP. The GoodCRC revision defaults to 01
(DS Table 19; [USB PD R3.3 V1.0](https://www.usb.org/document-library/usb-power-delivery)
§6.1.3). For legacy 00 use
`set_transmitter_with_revision()` with `GoodCrcRevision::Rev1`. Encodings
10 and 11 are prohibited. This field does not rewrite outgoing messages.

`tx::Packet::new()` accepts all five SOP* addresses including both debug
ordered sets (PD Table 5.3). Supply the message without its CRC. For a split
write, `load_tx()` omits TXON and `start_tx()` pulses TX_START separately;
exclude autonomous starts while staging. `submit_tx()` starts transmission
in one I²C write. A successful write does **not** mean
the peer acknowledged it. For conditional submission, implement
`tx::GatedBus` to keep one bus lease from the final status sample through
TXON, then use `submit_if()`. The application must bound this interval.
Arbitration and recovery belong to the caller.

For Cable Reset, submit `tx::Packet::cable_reset()` through the same FIFO
interface. Disable automatic retries and resets first. This is signaling,
not a message: no CRC, EOP or GoodCRC (PD Table 5.4). Only a DFP supplying
VCONN under an explicit contract may initiate it; the caller owns those
checks and subsequent recovery (PD §7.1.4). Do not infer success from
I_TXSENT or I_HARDSENT (DS Table 35).

For compliance testing, `start_bist_carrier()` returns `Ok(false)` without
writing unless BIST_MODE2 is set and the TX FIFO is empty. `Ok(true)` means
it issued TX_START (DS Tables 22–23, 38). It does not set BIST_MODE2, check
for a request, time the carrier or stop it. Use the supervised sink adapter in
`fusb302-pd` unless you implement those steps and an independent cutoff.

`set_bist_test_data(true)` instead enables automatic RX discard after GoodCRC
(DS p. 12, Table 25). It preserves retries, rejects automatic resets and
checks readback. It does not authorize entry or wait for the tester. Clear
it explicitly with `set_bist_test_data(false)` after tester Hard Reset and
check for `Ok(true)`; do not assume a local PD reset clears the bit.

Treat configuration and FIFO state as unknown after failed or cancelled
operations. Dropping a future does not undo a write or turn off VCONN.
Bus simulations verify register and FIFO bytes, not physical behavior.
Verify Ra/Ra toggle exit, GoodCRC, debug signaling, staged TX and Cable Reset
with the actual controller and an analyzer before deployment.
