use fusb302_driver::cc::{Cc::*, Level, Level::*, Measurement};
use fusb302_pd::attach::{SinkAttach, Vbus::*};

fn scan(one: Level, two: Level) -> [Measurement; 2] {
    let sample = |pin, level| Measurement::Cc {
        pin,
        level,
        above_threshold: false,
    };
    [sample(Cc1, one), sample(Cc2, two)]
}

#[test]
fn requires_one_rp_for_cc_debounce_and_live_vbus() {
    let mut sink = SinkAttach::default();
    for t in 0..110 {
        let level = if t < 90 { UsbDefault } else { A1_5 };
        assert_eq!(sink.observe(t, scan(BelowDefault, level), Detected), None);
    }
    for t in 110..240 {
        assert_eq!(sink.observe(t, scan(BelowDefault, A3), Disconnected), None);
    }
    assert_eq!(
        sink.observe(240, scan(BelowDefault, A3), Indeterminate),
        None
    );
    assert_eq!(
        sink.observe(241, scan(BelowDefault, A3), Detected),
        Some(Cc2)
    );
}

#[test]
fn wrong_pin_ambiguous_or_unreliable_scans_break_qualification() {
    let valid = scan(UsbDefault, BelowDefault);
    for invalid in [
        scan(BelowDefault, UsbDefault),
        scan(A3, UsbDefault),
        [valid[0], valid[0]],
        [valid[1], valid[0]],
        [Measurement::Activity(Cc1), valid[1]],
        [
            valid[0],
            Measurement::Vbus {
                above_threshold: false,
            },
        ],
        [
            Measurement::Cc {
                pin: Cc1,
                level: A3,
                above_threshold: true,
            },
            valid[1],
        ],
    ] {
        let mut sink = SinkAttach::default();
        for t in 0..221 {
            let pair = if t == 110 { invalid } else { valid };
            assert_eq!(sink.observe(t, pair, Detected), None);
        }
        assert_eq!(sink.observe(221, valid, Detected), Some(Cc1));
    }
}

#[test]
fn brief_apparent_open_cannot_complete_attach_but_sustained_open_restarts_it() {
    for (resume, expected) in [(118, Some(Cc1)), (128, None)] {
        let mut sink = SinkAttach::default();
        let valid = scan(A1_5, BelowDefault);
        for t in 0..110 {
            assert_eq!(sink.observe(t, valid, Detected), None);
        }
        for t in 110..resume {
            assert_eq!(
                sink.observe(t, scan(BelowDefault, BelowDefault), Detected),
                None
            );
        }
        assert_eq!(sink.observe(resume, valid, Detected), expected);
    }
}

#[test]
fn missed_scan_or_backwards_clock_cannot_credit_unobserved_time() {
    for restart in [10, 500] {
        let mut sink = SinkAttach::default();
        let valid = scan(A3, BelowDefault);
        for t in 0..110 {
            assert_eq!(sink.observe(t, valid, Detected), None);
        }
        for t in restart..restart + 110 {
            assert_eq!(sink.observe(t, valid, Detected), None);
        }
        assert_eq!(sink.observe(restart + 110, valid, Detected), Some(Cc1));
    }
}

#[test]
fn only_qualified_vbus_loss_detaches_and_rearm_requires_fresh_debounce() {
    let mut sink = SinkAttach::default();
    let valid = scan(A3, BelowDefault);
    for t in 0..110 {
        assert_eq!(sink.observe(t, valid, Detected), None);
    }
    assert_eq!(sink.observe(110, valid, Detected), Some(Cc1));
    for t in 111..160 {
        for pair in [
            scan(UsbDefault, BelowDefault),
            scan(BelowDefault, BelowDefault),
            scan(BelowDefault, A3),
        ] {
            assert_eq!(sink.observe(t, pair, Detected), Some(Cc1));
        }
    }
    assert_eq!(sink.observe_vbus(Indeterminate), Some(Cc1));
    assert_eq!(sink.observe_vbus(Disconnected), None);
    assert_eq!(sink.observe_vbus(Detected), None);
    for t in 160..270 {
        assert_eq!(sink.observe(t, valid, Detected), None);
    }
    assert_eq!(sink.observe(270, valid, Detected), Some(Cc1));
    assert_eq!(sink.observe(271, valid, Disconnected), None);
}
