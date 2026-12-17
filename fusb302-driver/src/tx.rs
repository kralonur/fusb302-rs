//! Encode a FIFO transmission before checking whether it is permitted.
//! Neither encoding nor submission performs protocol or channel arbitration.

pub use crate::Sop;
use crate::{
    Fusb302, Status,
    cc::{Cc, RouteError},
    register,
};
use embedded_hal_async::i2c::I2c;

// DS Table 41. TXON is a command, not a queued symbol, and must come last.
const SOP1: u8 = 0x12;
const SOP2: u8 = 0x13;
const SOP3: u8 = 0x1b;
const RESET1: u8 = 0x15;
const RESET2: u8 = 0x16;
const PACKSYM: u8 = 0x80;
const JAM_CRC: u8 = 0xff;
const EOP: u8 = 0x14;
const TXOFF: u8 = 0xfe;
const TXON: u8 = 0xa1;

// DS Tables 40–41: register, four sync symbols, PACKSYM, packed data,
// JAM_CRC, EOP, TXOFF and the final TXON command.
const MAX_PACKED: usize = 30;
const MAX_WRITE: usize = 1 + 4 + 1 + MAX_PACKED + 4;

/// SOP role bits for automatic GoodCRC (DS Table 19, PD Table 6.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerRole {
    Sink,
    Source,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataRole {
    Ufp,
    Dfp,
}

/// SWITCHES1 (DS Table 19). Selecting a TX pin is distinct from allowing
/// the chip to acknowledge messages autonomously.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transmitter {
    Off,
    Manual(Cc),
    AutoGoodCrc {
        pin: Cc,
        power: PowerRole,
        data: DataRole,
    },
}

/// SWITCHES1.SPECREV for automatic GoodCRC only (DS Table 19).
/// The other two encodings are prohibited, even for PD3 messages.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum GoodCrcRevision {
    Rev1 = 0,
    #[default]
    Rev2 = 1,
}

impl Transmitter {
    /// Encode SWITCHES1 (DS Table 19). This does not validate the live route.
    pub const fn bits(self, revision: GoodCrcRevision) -> u8 {
        // SPECREV occupies bits 6:5, data role bit 4 and power role bit 7.
        let revision = (revision as u8) << 5;
        let route = match self {
            Self::Off => 0,
            Self::Manual(pin) => pin as u8,
            Self::AutoGoodCrc { pin, power, data } => {
                let power = (matches!(power, PowerRole::Source) as u8) << 7;
                let data = (matches!(data, DataRole::Dfp) as u8) << 4;
                pin as u8 | register::AUTO_CRC | power | data
            }
        };
        revision | route
    }
}

/// Rejected before any bus access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum EncodeError {
    /// PACKSYM requires 2 through 30 bytes, including the header (DS Table 41).
    #[error("invalid PACKSYM length: {0}")]
    InvalidLength(usize),
    /// Only ordinary SOP′ and SOP″ support the legacy trailer.
    #[error("omitting TXOFF requires SOP′ or SOP″")]
    PartnerRequiresTxOff,
}

/// A complete FIFO write, including the register address and final TXON.
/// Reset signaling uses an ordered set without a message (DS Tables 40–41).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Packet {
    bytes: [u8; MAX_WRITE],
    len: u8,
}

impl Packet {
    /// Encode a header and any data in wire byte order, without CRC.
    /// Only the packed length is checked, not the header or message contents.
    /// Hardware inserts the CRC; TXOFF follows EOP (DS Table 41, PD §5.3.1.1.4).
    pub fn new(sop: Sop, message: &[u8]) -> Result<Self, EncodeError> {
        Self::encode(sop, message, &[JAM_CRC, EOP, TXOFF, TXON])
    }

    /// Cable Reset signaling (PD Table 5.4; DS Table 41). No PACKSYM,
    /// CRC, EOP or GoodCRC. The caller must authorize this as the DFP
    /// supplying VCONN under an explicit contract and handle protocol
    /// recovery (PD §7.1.4). Disable automatic retries and resets first.
    pub fn cable_reset() -> Self {
        // RST-1, Sync-1, RST-1, Sync-3, then release the driver.
        const RESET: [u8; 7] = [register::FIFOS, RESET1, SOP1, RESET1, SOP3, TXOFF, TXON];
        let mut bytes = [0; MAX_WRITE];
        bytes[..RESET.len()].copy_from_slice(&RESET);
        Self {
            bytes,
            len: RESET.len() as u8,
        }
    }

    /// Reproduce the legacy cable-only write, omitting TXOFF after EOP.
    /// This skips the explicit driver turn-off (DS Table 41); PD Table 5.3
    /// specifies the ordered sets, not such a workaround. Use only on hardware
    /// where line release has been verified. Prefer [`Self::new`].
    pub fn legacy_without_txoff(sop: Sop, message: &[u8]) -> Result<Self, EncodeError> {
        if !matches!(sop, Sop::Cable | Sop::CableDoublePrime) {
            return Err(EncodeError::PartnerRequiresTxOff);
        }
        Self::encode(sop, message, &[JAM_CRC, EOP, TXON])
    }

    fn encode(sop: Sop, message: &[u8], trailer: &[u8]) -> Result<Self, EncodeError> {
        // DS Table 41: the low five PACKSYM bits count only packed bytes.
        if !(2..=MAX_PACKED).contains(&message.len()) {
            return Err(EncodeError::InvalidLength(message.len()));
        }
        let mut bytes = [0; MAX_WRITE];
        bytes[0] = register::FIFOS;
        // PD Table 5.3: map Sync-1/2/3 and RST-2 to DS Table 41 tokens.
        bytes[1..5].copy_from_slice(match sop {
            Sop::Partner => &[SOP1, SOP1, SOP1, SOP2],
            Sop::Cable => &[SOP1, SOP1, SOP3, SOP3],
            Sop::CableDoublePrime => &[SOP1, SOP3, SOP1, SOP3],
            Sop::Debug => &[SOP1, RESET2, RESET2, SOP3],
            Sop::DebugDoublePrime => &[SOP1, RESET2, SOP3, SOP2],
        });
        bytes[5] = PACKSYM | message.len() as u8;
        let end = 6 + message.len();
        bytes[6..end].copy_from_slice(message);
        let len = end + trailer.len();
        bytes[end..len].copy_from_slice(trailer);
        Ok(Self {
            bytes,
            len: len as u8,
        })
    }

    /// Complete contiguous write for an external transmit gate, including the
    /// FIFOS register (0x43) and final TXON, excluding the I²C device address.
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
}

/// Exclusive sample-and-submit operation for time-sensitive arbitration.
/// There is deliberately no blanket implementation for shared async buses.
pub trait GatedBus: I2c {
    /// Hold one bus lease. Read STATUS0 and STATUS1 starting at `status_register`
    /// (DS Figure 15, Tables 37–38), call `allow` once and, only if true, write
    /// `bytes` in one transaction before releasing the lease. Return whether
    /// the write was performed. The implementation must bound scheduling and
    /// bus delay between sampling and TXON (DS Table 41).
    fn gated_write(
        &mut self,
        address: u8,
        status_register: u8,
        allow: impl FnOnce(Status) -> bool,
        bytes: &[u8],
    ) -> impl Future<Output = Result<bool, Self::Error>>;
}

// Borrowing a gated bus must delegate to the same exclusive operation.
impl<B: GatedBus + ?Sized> GatedBus for &mut B {
    async fn gated_write(
        &mut self,
        address: u8,
        status_register: u8,
        allow: impl FnOnce(Status) -> bool,
        bytes: &[u8],
    ) -> Result<bool, Self::Error> {
        (**self)
            .gated_write(address, status_register, allow, bytes)
            .await
    }
}

impl<B: GatedBus> Fusb302<B> {
    /// Like [`Self::submit_tx`], but never enqueue a packet if the live
    /// status check refuses. An I²C error does not establish whether TX began.
    pub async fn submit_if(
        &mut self,
        packet: &Packet,
        allow: impl FnOnce(Status) -> bool,
    ) -> Result<bool, B::Error> {
        self.bus
            .gated_write(
                self.address as u8,
                register::STATUS0,
                allow,
                packet.as_bytes(),
            )
            .await
    }
}

impl<B: I2c> Fusb302<B> {
    /// Replace and verify SWITCHES1. A TX pin must match the selected CC
    /// and must not carry VCONN. Off disconnects TX without changing Rd/Rp.
    /// Before enabling, configure power, SOP filters and retry settings.
    /// Automatic GoodCRC requires CONTROL0.AUTO_PRE clear as well as
    /// SWITCHES1.AUTO_CRC set (DS p. 11, Tables 19 and 22).
    pub async fn set_transmitter(&mut self, mode: Transmitter) -> Result<(), RouteError<B::Error>> {
        // PD §6.1.3 permits 01 for received PD 3.x as well as 2.0.
        self.set_transmitter_with_revision(mode, GoodCrcRevision::Rev2)
            .await
    }

    /// Like [Self::set_transmitter], with explicit hardware GoodCRC revision.
    /// Does not change any header supplied to [Packet::new].
    pub async fn set_transmitter_with_revision(
        &mut self,
        mode: Transmitter,
        revision: GoodCrcRevision,
    ) -> Result<(), RouteError<B::Error>> {
        // SWITCHES1 bit 3 is reserved (DS Table 19).
        const VALID: u8 = 0xf7;
        let value = mode.bits(revision);
        if let Transmitter::Manual(pin) | Transmitter::AutoGoodCrc { pin, .. } = mode {
            self.check_tx_pin(pin).await?;
        }
        if value & register::AUTO_CRC != 0 {
            // DS p. 11, Table 22: AUTO_PRE would start a preamble
            // instead of letting the controller complete a GoodCRC.
            const AUTO_PRE: u8 = 1 << 1;
            let [control] = self
                .read(register::CONTROL0)
                .await
                .map_err(RouteError::Bus)?;
            if control & AUTO_PRE != 0 {
                return Err(RouteError::AutoPreamble);
            }
        }
        self.write_checked(register::SWITCHES1, value, VALID).await
    }

    /// Load the FIFO without TXON (DS Table 41). Start separately with
    /// [Self::start_tx]. The caller must ensure an empty, idle TX FIFO,
    /// exclude autonomous starts and flush uncertain data before reuse.
    pub async fn load_tx(&mut self, packet: &Packet) -> Result<(), B::Error> {
        let bytes = packet.as_bytes();
        // Every Packet constructor appends exactly one final TXON command.
        self.bus
            .write(self.address as u8, &bytes[..bytes.len() - 1])
            .await
    }

    /// Submit a prepared packet in one write, starting TX (DS Tables 40–41).
    /// The caller must configure the controller, ensure FIFO space and gate
    /// access to the channel. This does not change hardware retry settings,
    /// retry the write, or wait for transmission or GoodCRC.
    /// On error or cancellation the FIFO may be partially written or TX may
    /// already have started. Reconcile controller state before resubmitting.
    pub async fn submit_tx(&mut self, packet: &Packet) -> Result<(), B::Error> {
        self.bus.write(self.address as u8, packet.as_bytes()).await
    }
}
