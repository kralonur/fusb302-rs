//! DS Table 16: a one-byte overread can clear an IRQ or steal the next SOP.
use core::{
    convert::Infallible,
    pin::pin,
    task::{Context, Poll, Waker},
};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{Address, Fusb302};
use fusb302_pd::{FrameError, MAX_FRAME_BYTES, ReadError, Sop, decode, read_frame};

// Ordered register reads with exact reply lengths. All complete in one poll.
struct Bus(&'static [(u8, &'static [u8])]);

impl ErrorType for Bus {
    type Error = Infallible;
}

impl I2c for Bus {
    async fn transaction(
        &mut self,
        address: u8,
        ops: &mut [Operation<'_>],
    ) -> Result<(), Infallible> {
        assert_eq!(address, 0x25); // B11, DS Table 15, not the common 0x22.
        let [Operation::Write(pointer), Operation::Read(buffer)] = ops else {
            panic!("expected a register read per DS Figure 15")
        };
        let (&(register, bytes), rest) = self.0.split_first().expect("unexpected bus access");
        assert_eq!(*pointer, &[register]);
        buffer.copy_from_slice(bytes);
        self.0 = rest;
        Ok(())
    }
}

fn ready<T>(future: impl Future<Output = T>) -> T {
    let Poll::Ready(result) = pin!(future).poll(&mut Context::from_waker(Waker::noop())) else {
        panic!("scripted I2C transactions never suspend")
    };
    result
}

#[test]
fn diagnostics_do_not_consume_events_and_events_do_not_consume_rx() {
    // DS Table 16: only the last burst may touch 0x3e, 0x3f or 0x42.
    let bus = Bus(&[
        (0x01, &[0x91, 0x03, 0x20]),
        (0x06, &[0, 0, 0, 0, 0xaa, 0x0f]),
        (0x0e, &[0xbb, 0x01]),
        (0x40, &[0x80, 0x08]),
        (0x3e, &[0x05, 0x01, 0x90, 0x08, 0x10]),
    ]);
    let mut device = Fusb302::new(bus, Address::B11);
    let snapshot = ready(device.snapshot()).unwrap();
    assert_eq!(snapshot.masks, [0xaa, 0xbb, 1]);
    assert_eq!(snapshot.power, 0x0f);
    let irq = ready(device.take_interrupts()).unwrap();
    assert_eq!((irq.a, irq.b, irq.main), (5, 1, 0x10));
    assert_eq!(irq.status.status0, 0x90);
    assert!(device.into_inner().0.is_empty());
}

#[test]
fn consecutive_packets_use_their_own_token_and_exact_tail() {
    // CRC bytes independently computed with Python zlib.crc32 on header + data.
    // STATUS1 describes the last packet enqueued, not necessarily the head.
    let bus = Bus(&[
        (0x40, &[0, 0x40]),
        (0x43, &[0xff, 0x81, 0x10]),
        (0x43, &[1, 2, 3, 4, 0x8d, 0xd5, 0xb6, 0x93]),
        (0x40, &[0, 0x40]),
        (0x43, &[0xdf, 0xc1, 0x00]),
        (0x43, &[0xf0, 0xf4, 0x38, 0x93]),
        (0x40, &[0, 0x20]), // RX_EMPTY, DS Table 38.
    ]);
    let mut device = Fusb302::new(bus, Address::B11);
    let mut buffer = [0; MAX_FRAME_BYTES];
    let first = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    assert_eq!(first.sop(), Sop::Partner);
    assert_eq!(first.data(), &[1, 2, 3, 4]);
    let second = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    assert_eq!(second.sop(), Sop::Cable);
    assert_eq!(second.header(), 0x00c1); // GoodCRC ignores revision, PD §6.1.3.
    assert_eq!(ready(read_frame(&mut device, &mut buffer)).unwrap(), None);
    assert!(device.into_inner().0.is_empty());
}

#[test]
fn unsupported_length_stops_at_prefix_and_corruption_never_yields_a_frame() {
    // PD Table 6.3: extended packets cannot be sized by ordinary NDO alone.
    let bus = Bus(&[(0x40, &[0, 0]), (0x43, &[0xe0, 0x81, 0x90])]);
    let mut device = Fusb302::new(bus, Address::B11);
    assert!(matches!(
        ready(read_frame(&mut device, &mut [0; MAX_FRAME_BYTES])),
        Err(ReadError::Frame(FrameError::UnsupportedExtended))
    ));
    assert!(device.into_inner().0.is_empty());

    // GoodCRC with a flipped CRC bit, then a later SOP.
    let bytes = [0xdf, 0xc1, 0x00, 0xf1, 0xf4, 0x38, 0x93, 0xe0];
    assert_eq!(decode(&bytes[..6]), Err(FrameError::Truncated));
    assert_eq!(decode(&bytes), Err(FrameError::Crc));
}
