//! Exclusive cable handoffs. Never negotiate roles or switch VCONN here.

use super::{
    Access, CableQuery, CableReply, Error, GatedBus, MAX_FRAME_BYTES, Platform, Sink, Sop, Start,
    Tx, fault, identity, tx,
};
use crate::cable::{FIRST_PLUG, PARTNER, SECOND_PLUG};
use crate::transport::{ID, State};
use CableError::Discarded;
use fusb302_driver::{
    Power, Snapshot,
    control::{Control1, Control3, Retries},
    register::status0,
};

// PD §§7.31.2, 7.31.11.1, Table 7.10.
pub(super) const SENDER_RESPONSE_MS: u64 = 30;
pub(super) const VDM_RESPONSE_MS: u64 = 50;

/// Failure of an exclusive cable handoff. Check [Sink::halted] before reuse.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableError {
    HardReset,
    Discarded,
}

/// Result of one Discover Identity attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CableStatus {
    Identity,
    Nak,
    Busy,
    Timeout,
    Deferred,
}

/// Raw identity response and the unchanged partner MessageID state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CableReport {
    pub status: CableStatus,
    /// First `count` objects are valid, including the VDM header.
    pub objects: [u32; 7],
    pub count: u8,
    /// Cable revision, 1 for PD2 and 2 for PD3.
    pub revision: u8,
    pub next_tx_id: u8,
    pub last_rx_id: Option<u8>,
}

/// Known SOP′ state at the start of an authorized, single discovery attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CableStart {
    /// Fresh cable protocol state, no prior exchanges or VCONN swap.
    Fresh,
    /// Newly acquired VCONN: synchronize SOP′ with Soft_Reset first (PD §7.1.1).
    AfterVconnSwap,
}

// DS Table 25, PD Table 7.12: require the normal PD3 SOP retry setting
// before handoff. A PD2 cable request temporarily selects three retries.
const NORMAL: Control3 = Control3 {
    auto_retry: true,
    retries: Retries::Two,
    auto_soft_reset: false,
    auto_hard_reset: false,
    bist_tmode: false,
};

fn configured(snapshot: &Snapshot) -> bool {
    // DS Tables 18–19: Rd and MEAS on the active pin, VCONN opposite,
    // TX on the same CC, AUTO_CRC, SPECREV=01, sink/DFP. Never change
    // SOP roles when acknowledging SOP′ (DS p. 11).
    const CC1: [u8; 2] = [0x25, 0x35];
    const CC2: [u8; 2] = [0x1a, 0x36];
    // DS Tables 22–25: no TX_START/AUTO_PRE, SOP only, no toggle.
    let [c0, c1, c2, c3] = snapshot.control;
    matches!(snapshot.switches, CC1 | CC2)
        && c0 & 3 == 0
        && c1 == 0
        && c2 & 1 == 0
        && c3 == NORMAL.bits()
        && snapshot.power & Power::Measure as u8 == Power::Measure as u8
        && !fault(snapshot.status)
        && snapshot.status.status0 & status0::VBUSOK != 0
}

fn rx_error<E>(e: Error<E>) -> CableError {
    match e {
        Error::HardReset => CableError::HardReset,
        _ => Discarded,
    }
}

// PD §7.32.1, Table 7.12: independent three-bit counters and duplicate
// detection for each SOP*. A received ID need not equal our transmit ID.
#[derive(Clone, Copy, Default)]
struct Ids {
    next: u8,
    last: Option<u8>,
}

#[derive(Default)]
pub(super) enum Discovery {
    #[default]
    New,
    Identified(Link),
    // Never reconstruct cable counters after an uncertain exchange.
    Closed,
}

pub(super) struct Link {
    start: CableStart,
    primary: Ids,
    secondary: Option<Ids>,
    revision: u8,
    svdm: u32,
    active: bool,
    second: bool,
    svids: [u16; 12],
    more: bool,
    busy_ms: Option<u64>,
}

impl Link {
    fn new(start: CableStart, primary: Ids, report: &CableReport) -> Self {
        // PD Tables 6.33–34, 6.36, 6.47, 6.49.
        // Bit 3 of a *passive* VDO is not SOP″ Controller Present.
        let [vdm, id, _, _, cable, ..] = report.objects;
        let active = (id >> 27) & 7 == 4;
        let modal = id & (1 << 26) != 0;
        // PD §8.5.1: continue at the common structured version. Reserved
        // major codes decode as 2.x; 1.0 has no minor field.
        let svdm = if vdm & (3 << 13) == 0 {
            0
        } else {
            (1 << 13) | (vdm & (1 << 11))
        };
        Self {
            start,
            primary,
            secondary: None,
            revision: report.revision,
            svdm,
            active,
            second: active && cable & (1 << 3) != 0,
            svids: [0; 12],
            more: modal,
            busy_ms: None,
        }
    }

    // PD Table 7.5, §§7.15, 8.6.2, 8.7.1.2. No discovery on SOP″.
    fn supports(&self, query: CableQuery) -> bool {
        match query {
            CableQuery::Svids => self.more,
            CableQuery::Modes(id) => id != 0 && self.svids.contains(&id),
            CableQuery::Revision => self.revision == 2 && self.active,
            CableQuery::SecondStatus => self.revision == 2 && self.second,
            // PD §6.3.18: passive plugs may also support Get_Status.
            CableQuery::Status | CableQuery::Manufacturer => self.revision == 2,
        }
    }
}

#[derive(Clone, Copy)]
struct Handoff {
    start: CableStart,
    query: Option<CableQuery>,
}

impl Handoff {
    fn allowed(self, platform: &impl Platform) -> bool {
        platform.cable_ready() == Some(self.start)
            && self.query.is_none_or(|q| platform.allow_cable_query(q))
    }

    fn second(self) -> bool {
        self.query == Some(CableQuery::SecondStatus)
    }
}

// Legacy VDM response timeout for PD2 compatibility, in milliseconds.
const PD2_VDM_MS: u64 = 30;

enum Outcome<T> {
    Deferred,
    Timeout,
    Reply(T),
}

impl<B: GatedBus, P: Platform> Sink<B, P> {
    /// Exclusive, platform-authorized SOP′ handoff, outside a running policy engine.
    pub async fn discover_cable(
        &mut self,
        next_tx_id: u8,
        last_rx_id: Option<u8>,
    ) -> Result<CableReport, CableError> {
        self.bist_request = None;
        self.require_ready().map_err(rx_error)?;
        if self.vconn.is_some() {
            // Do not mix the engine's plug MessageIDs with this handoff.
            return Err(Discarded);
        }
        let mut report = CableReport {
            status: CableStatus::Deferred,
            objects: [0; 7],
            count: 0,
            revision: 0,
            next_tx_id,
            last_rx_id,
        };
        // PD Table 6.2: SOP MessageIDs are three bits, never SOP′ IDs.
        if next_tx_id > 7
            || last_rx_id.is_some_and(|id| id > 7)
            || !matches!(self.cable, Discovery::New)
        {
            return Err(Discarded);
        }
        if self.inbox[0].is_some() {
            return Ok(report);
        }
        let handoff = Handoff {
            start: self.platform.cable_ready().ok_or(Discarded)?,
            query: None,
        };
        self.cable_active = true;
        let result = self.inspect(handoff, &mut report).await;
        self.finish_handoff(result)?;
        Ok(report)
    }

    fn finish_handoff<T>(&mut self, result: Result<T, CableError>) -> Result<T, CableError> {
        if result.is_err() {
            self.stop();
        }
        self.cable_active = false;
        result
    }

    async fn inspect(
        &mut self,
        handoff: Handoff,
        report: &mut CableReport,
    ) -> Result<(), CableError> {
        if !self.open(handoff).await? {
            return Ok(());
        }
        let mut ids = Ids::default();
        let revision = if handoff.start == CableStart::AfterVconnSwap {
            let Some(rev) = self.synchronize(handoff, &mut ids).await? else {
                return self.restore(handoff, 2).await;
            };
            rev
        } else {
            2
        };
        let message = identity::request(revision, ids.next);
        // PD Table 7.10: use the 50 ms tVDMSenderResponse maximum for PD3.
        let timeout = if revision == 1 {
            PD2_VDM_MS
        } else {
            VDM_RESPONSE_MS
        };
        let reply = self
            .exchange(handoff, &mut ids, &message, timeout, |frame| {
                identity::response(frame, report.next_tx_id, report.last_rx_id)
                    .filter(|r| r.revision <= revision)
            })
            .await?;
        match reply {
            Outcome::Reply(answer) => {
                *report = answer;
                self.cable = if report.status == CableStatus::Identity {
                    Discovery::Identified(Link::new(handoff.start, ids, report))
                } else {
                    Discovery::Closed
                };
            }
            Outcome::Deferred if ids.next == 0 => {}
            _ => {
                self.cable = Discovery::Closed;
                report.status = CableStatus::Timeout;
            }
        }
        self.restore(handoff, revision).await
    }

    /// Issue one explicitly authorized query after a successful
    /// `Sink::discover_cable`. No automatic retries or mode entry.
    /// Query modes for a nonzero SVID on the most recent page before moving
    /// to the next one. Continue while `more` is true (PD §§8.6.2–3).
    /// A lost GoodCRC can cause a repeated page (§8.6.2.1). Deduplicate
    /// and bound retries in policy. Do not retry a NAK (§8.6, Table 8.1).
    ///
    /// `Deferred` means no query was sent (a required SOP″ synchronization
    /// may have succeeded). A timeout retires cable access for this session.
    /// Unsupported requests are rejected before I/O. A failed or cancelled
    /// handoff requires supervision; filters may still be enabled.
    pub async fn query_cable(&mut self, query: CableQuery) -> Result<CableReply, CableError> {
        self.bist_request = None;
        if self.halted() {
            self.stop();
            return Err(Discarded);
        }
        let Discovery::Identified(link) = &self.cable else {
            return Err(Discarded);
        };
        let handoff = Handoff {
            start: link.start,
            query: Some(query),
        };
        if !link.supports(query) || !handoff.allowed(&self.platform) {
            return Err(Discarded);
        }
        // PD §7.31.11.4, Table 7.10. Conservatively
        // hold all cable queries for tVDMBusy, not just the same command.
        const BUSY_MS: u64 = 50;
        if self.inbox[0].is_some()
            || link
                .busy_ms
                .is_some_and(|t| self.platform.now().as_millis().saturating_sub(t) < BUSY_MS)
        {
            return Ok(CableReply::Deferred);
        }
        self.cable_active = true;
        let result = self.follow_up(handoff, query).await;
        self.finish_handoff(result)
    }

    async fn follow_up(
        &mut self,
        handoff: Handoff,
        query: CableQuery,
    ) -> Result<CableReply, CableError> {
        if !self.open(handoff).await? {
            return Ok(CableReply::Deferred);
        }
        let Discovery::Identified(mut link) = core::mem::take(&mut self.cable) else {
            return Err(Discarded);
        };
        let revision = link.revision;
        let ids = if handoff.second() {
            if link.secondary.is_none() && handoff.start == CableStart::AfterVconnSwap {
                let mut ids = Ids::default();
                match self.synchronize(handoff, &mut ids).await? {
                    Some(rev) if rev == revision => link.secondary = Some(ids),
                    Some(_) => return Err(Discarded), // Same revision on both plugs (§6.1.3.2).
                    None => {
                        self.cable = Discovery::Identified(link);
                        self.restore(handoff, revision).await?;
                        return Ok(CableReply::Deferred);
                    }
                }
            }
            link.secondary.get_or_insert_default()
        } else {
            &mut link.primary
        };
        let (message, len) = query.request(revision, ids.next, link.svdm);
        let timeout = if revision == 1 {
            PD2_VDM_MS
        } else {
            query.timeout_ms()
        };
        let outcome = self
            .exchange(handoff, ids, &message[..len], timeout, |frame| {
                query.parse(frame, revision, link.svdm)
            })
            .await?;
        self.restore(handoff, revision).await?;
        let reply = match outcome {
            Outcome::Deferred => CableReply::Deferred,
            Outcome::Timeout => {
                self.cable = Discovery::Closed;
                return Ok(CableReply::Timeout);
            }
            Outcome::Reply(reply) => reply,
        };
        match reply {
            CableReply::Svids { ids, more, .. } => {
                link.svids = ids;
                link.more = more;
            }
            CableReply::Nak => match query {
                CableQuery::Svids => link.more = false,
                // PD §8.6: don't repeat a rejected command for this SVID.
                CableQuery::Modes(svid) => {
                    for id in &mut link.svids {
                        if *id == svid {
                            *id = 0;
                        }
                    }
                }
                _ => {}
            },
            CableReply::Busy => link.busy_ms = Some(self.platform.now().as_millis()),
            _ => {}
        }
        self.cable = Discovery::Identified(link);
        Ok(reply)
    }

    // PD §§6.1.3.2, 7.1.1, 9.2.26.2.3: after a VCONN swap synchronize
    // each addressed plug independently. Never probe past a failed reset.
    async fn synchronize(
        &mut self,
        handoff: Handoff,
        ids: &mut Ids,
    ) -> Result<Option<u8>, CableError> {
        const RESET: [u8; 2] = [0x8d, 0]; // PD Tables 6.2, 6.4: PD3 Soft_Reset, ID 0.
        match self
            .exchange(handoff, ids, &RESET, SENDER_RESPONSE_MS, |frame| {
                let h = frame.header();
                (h & 0xff1f == 0x0103).then_some(((h >> 6) as u8 & 3).max(1))
            })
            .await?
        {
            Outcome::Reply(revision) => Ok(Some(revision)),
            Outcome::Deferred => Ok(None),
            Outcome::Timeout => Err(Discarded),
        }
    }

    async fn open(&mut self, handoff: Handoff) -> Result<bool, CableError> {
        let snapshot = self
            .transport
            .device
            .snapshot()
            .await
            .map_err(|_| Discarded)?;
        if !configured(&snapshot) {
            return Err(Discarded);
        }
        if !Access::StartPd3Contract.allowed(snapshot.status) {
            return Ok(false);
        }
        self.filter(if handoff.second() {
            SECOND_PLUG
        } else {
            FIRST_PLUG
        })
        .await?;
        Ok(true)
    }

    async fn restore(&mut self, handoff: Handoff, revision: u8) -> Result<(), CableError> {
        self.filter(PARTNER).await?;
        if revision == 1 {
            self.transport
                .device
                .set_control3(NORMAL)
                .await
                .map_err(|_| Discarded)?;
        }
        if !self
            .transport
            .device
            .control3_matches(NORMAL)
            .await
            .map_err(|_| Discarded)?
            || !handoff.allowed(&self.platform)
        {
            return Err(Discarded);
        }
        Ok(())
    }

    // DS Table 23: never enable both plugs or a debug address.
    async fn filter(&mut self, settings: Control1) -> Result<(), CableError> {
        let device = &mut self.transport.device;
        device.set_control1(settings).await.map_err(|_| Discarded)?;
        if !device
            .control1_matches(settings)
            .await
            .map_err(|_| Discarded)?
        {
            return Err(Discarded);
        }
        Ok(())
    }

    async fn exchange<T>(
        &mut self,
        handoff: Handoff,
        ids: &mut Ids,
        message: &[u8],
        timeout_ms: u64,
        parse: impl Fn(crate::Frame<'_>) -> Option<T>,
    ) -> Result<Outcome<T>, CableError> {
        if !handoff.allowed(&self.platform) {
            return Err(Discarded);
        }
        // PD §§7.2, 7.13, 7.31.12.3: every AMS start requires live SinkTxOK.
        // A PD3 port pair must not add tCableMessage even for a PD2 plug.
        let (tx_sop, rx_sop) = if handoff.second() {
            (tx::Sop::CableDoublePrime, Sop::CableDoublePrime)
        } else {
            (tx::Sop::Cable, Sop::Cable)
        };
        let sent = self
            .transport
            .start_with_vbus(
                tx_sop,
                message,
                Access::StartPd3Contract,
                || self.platform.now().as_millis(),
                // Recheck independent authorization after any bus contention.
                // The cable path still requires a fixed 5 V supply and VBUSOK.
                |s| s.status0 & status0::VBUSOK != 0 && handoff.allowed(&self.platform),
            )
            .await
            .map_err(rx_error)?;
        if sent == Start::Deferred {
            return Ok(Outcome::Deferred);
        }
        // PD §7.32.1.1: spend the ID on submission. A failure after
        // this point retires the link; no reuse of an uncertain ID.
        ids.next = (ids.next + 1) & 7;
        // PD §§7.31.2, 7.31.11.1: time from the matching GoodCRC,
        // not the potentially later I_TXSENT confirmation.
        let mut ack = None;
        let mut reply = None;
        loop {
            if !handoff.allowed(&self.platform) {
                return Err(Discarded);
            }
            let mut buffer = [0; MAX_FRAME_BYTES];
            let mut observed = pd_phy::Instant::from_ticks(0);
            let event = self
                .transport
                .poll(&mut buffer, || {
                    observed = self.platform.now();
                    observed.as_millis()
                })
                .await
                .map_err(rx_error)?;
            let now = self.platform.now().as_millis();
            if let Tx::Acknowledged { at_ms } = event.tx {
                ack = Some(at_ms);
            }
            if let Some(frame) = event.received {
                if frame.sop() == Sop::Partner {
                    // PD §7.3: queue SOP untouched. Resolve any already
                    // submitted TX before returning ownership to policy.
                    self.enqueue(frame, observed).map_err(rx_error)?;
                } else if frame.sop() != rx_sop
                    || frame.header() & (1 << 8) == 0
                    // PD Table 7.5, §7.32.1.2: only the port initiates a
                    // cable Soft_Reset. Never drop it as a duplicate ID 0.
                    || crate::transport::soft_reset(frame.header())
                {
                    return Err(Discarded);
                } else if ids.last != Some(((frame.header() & ID) >> 9) as u8) {
                    // The ACK must precede a response in the FIFO even if
                    // I_TXSENT is late. Never accept a stale pre-ACK reply.
                    if ack.is_none()
                        && !matches!(&self.transport.state,
                        State::Waiting(tx) if tx.good_crc_ms.is_some())
                    {
                        return Err(Discarded);
                    }
                    if reply.is_some() {
                        return Err(Discarded);
                    }
                    ids.last = Some(((frame.header() & ID) >> 9) as u8);
                    reply = Some(parse(frame).ok_or(Discarded)?);
                }
            }
            match event.tx {
                Tx::Waiting => {}
                // After successful synchronization a lost transmission
                // requires policy recovery (PD §9.2.26.2.3), unlike an
                // unacknowledged first identity probe (§8.6.1.2.1).
                Tx::NotAcknowledged if handoff.query.is_some() || ids.last.is_some() => {
                    return Err(Discarded);
                }
                Tx::NotAcknowledged => return Ok(Outcome::Timeout),
                _ if self.inbox[0].is_some() => return Ok(Outcome::Timeout),
                Tx::Interrupted => return Err(Discarded),
                _ => {
                    let elapsed = now.saturating_sub(ack.ok_or(Discarded)?);
                    if elapsed > timeout_ms {
                        return Ok(Outcome::Timeout);
                    }
                    if reply.is_some() || elapsed == timeout_ms {
                        return Ok(reply.map_or(Outcome::Timeout, Outcome::Reply));
                    }
                }
            }
            self.platform.wait().await;
        }
    }
}
