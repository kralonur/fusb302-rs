//! DS Table 16: a one-byte overread can clear an IRQ or steal the next SOP.
use core::{
    convert::Infallible,
    pin::pin,
    task::{Context, Poll, Waker},
};
use embedded_hal_async::i2c::{ErrorType, I2c, Operation};
use fusb302_driver::{Address, Fusb302};
use fusb302_pd::{ExtendedKind, FrameError, MAX_FRAME_BYTES, ReadError, Sop, decode, read_frame};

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
    assert_eq!(first.extended(), None);
    let second = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    assert_eq!(second.sop(), Sop::Cable);
    assert_eq!(second.header(), 0x00c1); // GoodCRC ignores revision, PD §6.1.3.
    assert_eq!(ready(read_frame(&mut device, &mut buffer)).unwrap(), None);
    assert!(device.into_inner().0.is_empty());
}

#[test]
fn standard_only_capture_never_consumes_the_extended_header() {
    // PD Table 6.2: Extended bit set. Reading even two more bytes would
    // overrun this capture and consume data outside the authorized prefix.
    let mut device = Fusb302::new(Bus(&[(0x43, &[0xe0, 0x81, 0x90])]), Address::B11);
    assert!(matches!(
        ready(fusb302_pd::read_standard_nonempty(
            &mut device,
            &mut [0; MAX_FRAME_BYTES]
        )),
        Err(ReadError::Frame(FrameError::UnsupportedExtended))
    ));
    assert!(device.into_inner().0.is_empty());
}

#[test]
fn unsupported_length_stops_at_extended_header_and_corruption_never_yields_a_frame() {
    // PD Table 6.3: extended packets cannot be sized by ordinary NDO alone.
    let bus = Bus(&[
        (0x40, &[0, 0]),
        (0x43, &[0xe0, 0x81, 0x90]),
        (0x43, &[27, 0]),
    ]);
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

#[test]
fn extended_reads_stop_at_each_crc() {
    // PD Figure 6.1: final chunk of 29 bytes, request for chunk 1.
    // Then unchunked with reserved NDO and bit 9 set (Tables 6.3, 6.48).
    // CRCs computed independently using Python zlib.crc32.
    let bus = Bus(&[
        (0x40, &[0, 0]),
        (0x43, &[0xe0, 0x81, 0xa0]),
        (0x43, &[29, 0x88]),
        (0x43, &[1, 2, 3, 0, 0, 0, 0xe1, 0x27, 0x87, 0xf1]),
        (0x40, &[0, 0]),
        (0x43, &[0xe0, 0x81, 0x90]),
        (0x43, &[0, 0x8c]),
        (0x43, &[0, 0, 0x2a, 0xa3, 0x07, 0x5d]),
        (0x40, &[0, 0]),
        (0x43, &[0xe0, 0x81, 0xf0]),
        (0x43, &[3, 2]),
        (0x43, &[1, 2, 3, 0x75, 0xcc, 0xcb, 0xe1]),
    ]);
    let mut device = Fusb302::new(bus, Address::B11);
    let mut buffer = [0; MAX_FRAME_BYTES];
    let frame = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    assert_eq!(frame.data(), &[29, 0x88, 1, 2, 3, 0, 0, 0]);
    let last = frame.extended().unwrap();
    assert_eq!(last.kind, ExtendedKind::Chunk(1));
    assert_eq!(last.data_size, 29);
    assert_eq!(last.payload, &[1, 2, 3]);
    let frame = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    let request = frame.extended().unwrap();
    assert_eq!(request.kind, ExtendedKind::Request(1));
    assert_eq!(request.data_size, 0);
    assert!(request.payload.is_empty());
    let frame = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    let short = frame.extended().unwrap();
    assert_eq!(short.kind, ExtendedKind::Unchunked);
    assert_eq!(short.payload, &[1, 2, 3]);
    assert!(device.into_inner().0.is_empty());
}

#[test]
fn full_packets_preserve_boundaries_and_check_every_byte() {
    for (header, crc, kind, size) in [
        (
            [0xf0, 29, 0x80],
            [0x22, 0x83, 0xb8, 0x49],
            ExtendedKind::Chunk(0),
            29,
        ),
        (
            [0xf0, 4, 0xc9],
            [0xd9, 0x21, 0x50, 0x50],
            ExtendedKind::Chunk(9),
            260,
        ),
        (
            [0x80, 26, 0],
            [0x83, 0x8f, 0x1e, 0xf5],
            ExtendedKind::Unchunked,
            26,
        ),
    ] {
        let mut bytes = [0; MAX_FRAME_BYTES + 1];
        bytes[..2].copy_from_slice(&[0xe0, 0x81]);
        bytes[2..5].copy_from_slice(&header);
        bytes[31..35].copy_from_slice(&crc);
        bytes[35] = 0xe0;
        for len in 0..MAX_FRAME_BYTES {
            assert_eq!(decode(&bytes[..len]), Err(FrameError::Truncated));
        }
        let (frame, len) = decode(&bytes).unwrap();
        assert_eq!(len, MAX_FRAME_BYTES);
        let view = frame.extended().unwrap();
        assert_eq!((view.kind, view.data_size), (kind, size));
        assert_eq!(view.payload, &[0; 26]);
        bytes[30] ^= 1;
        assert_eq!(decode(&bytes), Err(FrameError::Crc));
    }
    // Even padding is protected by CRC.
    assert_eq!(
        decode(&[0xe0, 0x81, 0x90, 0, 0x8c, 0, 1, 0x2a, 0xa3, 7, 0x5d]),
        Err(FrameError::Crc)
    );
}

#[test]
fn out_of_range_chunks_are_diagnosed_only_after_the_crc() {
    // Table 6.48: request 10. CRC independently computed with zlib.crc32.
    let mut bytes = [0xe0, 0x81, 0x90, 0, 0xd4, 0, 0, 0x22, 0xdc, 0xa8, 0x3f];
    for len in 5..bytes.len() {
        assert_eq!(decode(&bytes[..len]), Err(FrameError::Truncated));
    }
    assert_eq!(decode(&bytes), Err(FrameError::InvalidChunkNumber));
    bytes[6] ^= 1;
    assert_eq!(decode(&bytes), Err(FrameError::Crc));

    let bus = Bus(&[
        (0x40, &[0, 0]),
        (0x43, &[0xe0, 0x81, 0x90]),
        (0x43, &[0, 0xd4]),
        (0x43, &[0, 0, 0x22, 0xdc, 0xa8, 0x3f]),
        (0x40, &[0, 0]),
        (0x43, &[0xdf, 0xc1, 0x00]),
        (0x43, &[0xf0, 0xf4, 0x38, 0x93]),
    ]);
    let mut device = Fusb302::new(bus, Address::B11);
    let mut buffer = [0; MAX_FRAME_BYTES];
    assert!(matches!(
        ready(read_frame(&mut device, &mut buffer)),
        Err(ReadError::Frame(FrameError::InvalidChunkNumber))
    ));
    let frame = ready(read_frame(&mut device, &mut buffer))
        .unwrap()
        .unwrap();
    assert_eq!(frame.sop(), Sop::Cable);
    assert!(device.into_inner().0.is_empty());
}

#[test]
fn malformed_headers_fail_before_tail_read() {
    for [lo, hi] in [
        [0, 0],
        [1, 4],
        [1, 8],
        [0, 0x80],
        [26, 0x88],
        [5, 0x81],
        [1, 0x84],
        [1, 0xd4], // Invalid request size even with number 10.
        [0, 0xd0], // Empty data chunk.
        [5, 0xd1], // More than MaxExtendedMsgLen.
        [1, 0x50], // Unchunked: number must be zero.
    ] {
        assert_eq!(
            decode(&[0xe0, 0x81, 0x90, lo, hi]),
            Err(FrameError::InvalidExtended)
        );
    }
    for [ndo, lo, hi] in [
        [0x80, 1, 0x80],
        [0x90, 29, 0x88],
        [0xa0, 0, 0x8c],
        [0x80, 0, 0xd4],
        [0xa0, 0, 0xd4],
        [0x90, 26, 0xd0],
        [0xa0, 1, 0xf8],
    ] {
        assert_eq!(
            decode(&[0xe0, 0x81, ndo, lo, hi]),
            Err(FrameError::InvalidLength)
        );
    }
    for rev in [0x01, 0x41] {
        assert_eq!(
            decode(&[0xe0, rev, 0x80]),
            Err(FrameError::ExtendedRevision)
        );
    }
    for hi in [0x10, 0x80] {
        assert_eq!(decode(&[0xe0, 0xc1, hi]), Err(FrameError::ReservedRevision));
    }
}
