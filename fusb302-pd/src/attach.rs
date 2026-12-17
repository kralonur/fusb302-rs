//! Orientation and VBUS detach for a fixed, non-accessory receptacle Sink.
//! TC = USB Type-C Release 2.5; DS = onsemi FUSB302B/D Rev. 5.
//!
//! Present Rd on both pins while looking for a Source. Supply coherent,
//! settled CC1/CC2 scans with the measurement block powered, no toggling,
//! and COMP configured to reject over-range CC voltages (DS Tables 10, 18,
//! 20, 27, 37). Keep Rd on the selected pin once attached (TC §4.5.2.2.5.1).
//! No routing, current authorization, PD policy or optional CC detach here.

use fusb302_driver::cc::{Cc, Level, Measurement};

// TC Table 4-34: tCCDebounce 100–200 ms, tPDDebounce 10–20 ms.
// Allow for millisecond quantization and one scan of uncertainty on either
// edge. A 3 ms scan budget also leaves margin for tNoToggleConnect (5 ms).
const CC_MS: u64 = 110;
const PD_MS: u64 = 15;
const MAX_SCAN_MS: u64 = 3;

/// Application-qualified VBUS, not the raw VBUSOK bit (DS Tables 10, 37).
/// TC Table 4-3: use the applicable vSinkDisconnect or vSinkDisconnectPD
/// threshold, including the PPS exceptions, not the attach threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vbus {
    Detected,
    /// Neither attach nor disconnect qualified, e.g. between thresholds.
    Indeterminate,
    /// Below the disconnect threshold outside Hard Reset, PR_Swap and
    /// FR_Swap. During those exceptions report `Indeterminate` instead.
    Disconnected,
}

/// `None` from either observation method means not attached yet or detached.
#[derive(Debug, Default)]
pub struct SinkAttach {
    attached: Option<Cc>,
    waiting: Option<Wait>,
}

#[derive(Debug)]
struct Wait {
    pin: Cc,
    since: u64,
    last_rp: u64,
    last_scan: u64,
}

impl SinkAttach {
    /// Supply a fresh `[CC1, CC2]` scan at least every 3 ms until attached.
    /// Use monotonic milliseconds; a clock reversal or missed scan restarts
    /// qualification. After attachment use [`Self::observe_vbus`] alone.
    #[must_use]
    pub fn observe(&mut self, now_ms: u64, pair: [Measurement; 2], vbus: Vbus) -> Option<Cc> {
        if self.attached.is_some() {
            return self.observe_vbus(vbus);
        }

        // PD R3.3 V1.0 §7.31.3.1, Table 7.10: Source_Capabilities may recur
        // every 100 ms, sooner than our tCCDebounce. TC §4.5.2.2.4.2:
        // signaling can look open. Bound both by the same tPDDebounce
        // window from the last quiet Rp, never from the last busy scan.
        let previous = self.waiting.take().filter(|w| {
            now_ms >= w.last_scan
                && now_ms - w.last_scan <= MAX_SCAN_MS
                && now_ms - w.last_rp < PD_MS
        });
        use State::{Activity, Open, Rp};
        let states = [state(pair[0], Cc::Cc1), state(pair[1], Cc::Cc2)];
        let pin = match (states, previous.as_ref().map(|w| w.pin)) {
            ([Rp, Open], _) => Cc::Cc1,
            ([Open, Rp], _) => Cc::Cc2,
            ([Open, Open], _)
            | ([Activity, Open], Some(Cc::Cc1))
            | ([Open, Activity], Some(Cc::Cc2)) => {
                if let Some(mut wait) = previous {
                    wait.last_scan = now_ms;
                    self.waiting = Some(wait);
                }
                return None;
            }
            // Both Rp (possible debug accessory), other-pin activity or malformed scan.
            _ => return None,
        };

        // TC Table 4-17: changes among current bands do not change SNK.Rp.
        let since = previous
            .filter(|w| w.pin == pin)
            .map_or(now_ms, |w| w.since);
        if now_ms - since >= CC_MS && vbus == Vbus::Detected {
            self.attached = Some(pin);
        } else {
            self.waiting = Some(Wait {
                pin,
                since,
                last_rp: now_ms,
                last_scan: now_ms,
            });
        }
        self.attached
    }

    /// Once attached, monitor VBUS independently of CC. Deliver threshold
    /// crossings within tSinkDisconnect (40 ms including detection latency;
    /// TC Table 4-3, §4.5.2.2.5.2). No additional debounce is applied.
    #[must_use]
    pub fn observe_vbus(&mut self, vbus: Vbus) -> Option<Cc> {
        if vbus == Vbus::Disconnected {
            self.attached = None;
        }
        self.attached
    }
}

enum State {
    Open,
    Rp,
    Activity,
    Invalid,
}

// DS Table 37: ACTIVITY indicates transitions, not Rp. BC_LVL is
// usable only on the selected CC pin with no signaling activity.
fn state(sample: Measurement, expected: Cc) -> State {
    match sample {
        Measurement::Cc {
            pin,
            level,
            above_threshold: false,
        } if pin == expected => match level {
            Level::BelowDefault => State::Open,
            _ => State::Rp,
        },
        Measurement::Activity(pin) if pin == expected => State::Activity,
        _ => State::Invalid,
    }
}
