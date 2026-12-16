//! Encode a USB PD message before checking whether transmission is permitted.
//! Neither encoding nor submission performs protocol or channel arbitration.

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

/// Supported transmit ordered sets (PD Table 5.3), excluding debug addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sop {
    /// SOP
    Partner,
    /// SOP′
    Cable,
    /// SOP″
    CableDoublePrime,
}

/// Rejected before any bus access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum EncodeError {
    /// PACKSYM requires 2 through 30 bytes, including the header (DS Table 41).
    #[error("invalid PACKSYM length: {0}")]
    InvalidLength(usize),
    /// Only cable transmissions support the legacy trailer.
    #[error("cannot omit TXOFF for SOP")]
    PartnerRequiresTxOff,
}

/// A complete I²C write payload: register, four sync tokens, PACKSYM,
/// up to 30 message bytes and up to four trailer bytes (DS Tables 40–41).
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

    /// Reproduce the legacy cable-only write, omitting TXOFF after EOP.
    /// This skips the explicit driver turn-off (DS Table 41); PD Table 5.3
    /// specifies the ordered sets, not such a workaround. Use only on hardware
    /// where line release has been verified. Prefer [`Self::new`].
    pub fn legacy_without_txoff(sop: Sop, message: &[u8]) -> Result<Self, EncodeError> {
        if sop == Sop::Partner {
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
        // PD Table 5.3: map Sync-1/2/3 to the DS Table 41 SOP1/2/3 tokens.
        bytes[1..5].copy_from_slice(match sop {
            Sop::Partner => &[SOP1, SOP1, SOP1, SOP2],
            Sop::Cable => &[SOP1, SOP1, SOP3, SOP3],
            Sop::CableDoublePrime => &[SOP1, SOP3, SOP1, SOP3],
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
        // DS Table 19: SPECREV=01; 10 and 11 are "Do Not Use". PD §6.1.3
        // permits GoodCRC revision 01 for received PD 3.x as well as 2.0.
        const REVISION_2: u8 = 1 << 5;
        const AUTO_CRC: u8 = 1 << 2;
        const DATA_ROLE: u8 = 1 << 4;
        const POWER_ROLE: u8 = 1 << 7;
        // SWITCHES1 bit 3 is reserved.
        const VALID: u8 = 0xf7;
        let (pin, roles) = match mode {
            Transmitter::Off => (None, 0),
            Transmitter::Manual(pin) => (Some(pin), 0),
            Transmitter::AutoGoodCrc { pin, power, data } => {
                let power = if power == PowerRole::Source {
                    POWER_ROLE
                } else {
                    0
                };
                let data = if data == DataRole::Dfp { DATA_ROLE } else { 0 };
                (Some(pin), AUTO_CRC | power | data)
            }
        };
        let mut value = REVISION_2 | roles;
        if let Some(pin) = pin {
            self.check_tx_pin(pin).await?;
            value |= pin as u8;
        }
        if roles & AUTO_CRC != 0 {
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
