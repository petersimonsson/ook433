//! Property tests: encode → (jitter, noise) → decode.

use ook433::arctech::{
    Command, DIM_MAX, Decoder, EXTRA_MAX, Frame, ID_MAX, RepeatFilter, UNIT_MAX,
};
use ook433::{Pulse, Timing};
use proptest::prelude::*;

fn arb_command() -> impl Strategy<Value = Command> {
    prop_oneof![
        Just(Command::On),
        Just(Command::Off),
        (0..=DIM_MAX).prop_map(Command::Dim),
    ]
}

fn arb_frame() -> impl Strategy<Value = Frame> {
    (
        0..=ID_MAX,
        0..=UNIT_MAX,
        any::<bool>(),
        arb_command(),
        prop::option::of(0..=EXTRA_MAX),
    )
        .prop_map(|(id, unit, group, cmd, extra)| {
            let f = Frame::new(id, unit, group, cmd).unwrap();
            match extra {
                Some(x) if !f.is_dim() => f.with_extra(x).unwrap(),
                _ => f,
            }
        })
}

/// Scales each pulse by its own factor in `1 ± pct`, given per-mille offsets.
fn jitter(pulses: impl Iterator<Item = Pulse>, offsets: &[i32]) -> Vec<Pulse> {
    pulses
        .zip(offsets.iter().cycle())
        .map(|(p, &o)| Pulse {
            duration_us: (p.duration_us as i64 * (1000 + o as i64) / 1000) as u32,
            ..p
        })
        .collect()
}

/// Alternating high/low pulses with arbitrary durations, ending low so the
/// next frame's leading high alternates correctly.
fn arb_noise() -> impl Strategy<Value = Vec<Pulse>> {
    prop::collection::vec(1u32..20_000, 0..100).prop_map(|d| {
        let n = d.len() & !1;
        d[..n]
            .iter()
            .enumerate()
            .map(|(i, &d)| Pulse {
                level: i % 2 == 0,
                duration_us: d,
            })
            .collect()
    })
}

fn decode(timing: Timing, pulses: impl IntoIterator<Item = Pulse>) -> Vec<Frame> {
    Decoder::new(timing).decode(pulses).collect()
}

proptest! {
    #[test]
    fn roundtrip_exact(f in arb_frame(), repeats in 0u8..=6) {
        prop_assert_eq!(decode(Timing::ARCTECH, f.pulses(Timing::ARCTECH, repeats)), vec![f; repeats as usize]);
    }

    /// Every pulse independently off by up to ±25 % at nominal T.
    #[test]
    fn roundtrip_with_jitter(
        f in arb_frame(),
        offsets in prop::collection::vec(-250i32..=250, 1..200),
    ) {
        let p = jitter(f.pulses(Timing::ARCTECH, 3), &offsets);
        prop_assert_eq!(decode(Timing::ARCTECH, p), vec![f; 3]);
    }

    /// Without calibration: transmitter T anywhere in 230–270 µs plus ±10 % per-pulse jitter,
    /// decoded with the default 250 µs timing.
    #[test]
    fn roundtrip_with_clock_drift(
        f in arb_frame(),
        t_us in 230u16..=270,
        offsets in prop::collection::vec(-100i32..=100, 1..200),
    ) {
        let tx = Timing { t_us, ..Timing::ARCTECH };
        let p = jitter(f.pulses(tx, 2), &offsets);
        prop_assert_eq!(decode(Timing::ARCTECH, p), vec![f; 2]);
    }

    /// With calibration: transmitter T anywhere in 170–340 µs plus ±8 %
    /// per-pulse jitter.
    #[test]
    fn calibrated_roundtrip_with_clock_offset(
        f in arb_frame(),
        t_us in 170u16..=340,
        offsets in prop::collection::vec(-80i32..=80, 1..200),
    ) {
        let tx = Timing { t_us, ..Timing::ARCTECH };
        let p = jitter(f.pulses(tx, 2), &offsets);
        let got: Vec<_> = Decoder::new(Timing::ARCTECH).with_calibration(true).decode(p).collect();
        prop_assert_eq!(got, vec![f; 2]);
    }

    /// Calibrated decoding is as noise-robust as fixed decoding.
    #[test]
    fn calibrated_noise_around_frames(f in arb_frame(), before in arb_noise(), after in arb_noise()) {
        let p: Vec<Pulse> = before.into_iter().chain(f.pulses(Timing::ARCTECH, 3)).chain(after).collect();
        let got: Vec<_> = Decoder::new(Timing::ARCTECH).with_calibration(true).decode(p).collect();
        prop_assert_eq!(got, vec![f; 3]);
    }

    /// The repeat filter reports a jittered, noisy 5-repeat burst exactly once.
    #[test]
    fn filter_one_frame_per_burst(
        f in arb_frame(),
        before in arb_noise(),
        offsets in prop::collection::vec(-150i32..=150, 1..200),
    ) {
        let burst = jitter(f.pulses(Timing::ARCTECH, 5), &offsets);
        let mut rx = RepeatFilter::new(Decoder::new(Timing::ARCTECH));
        let got: Vec<_> = before.into_iter().chain(burst).filter_map(|p| rx.feed_pulse(p)).collect();
        prop_assert_eq!(got, vec![f]);
    }

    /// Noise before, between and after transmissions loses no repeats and
    /// invents no frames.
    #[test]
    fn noise_around_frames(
        f in arb_frame(),
        before in arb_noise(),
        between in arb_noise(),
        after in arb_noise(),
    ) {
        let p: Vec<Pulse> = before
            .into_iter()
            .chain(f.pulses(Timing::ARCTECH, 2))
            .chain(between)
            .chain(f.pulses(Timing::ARCTECH, 2))
            .chain(after)
            .collect();
        prop_assert_eq!(decode(Timing::ARCTECH, p), vec![f; 4]);
    }

    /// Arbitrary input never panics and never yields a frame out of nothing
    /// that fails validation.
    #[test]
    fn arbitrary_input_is_safe(input in prop::collection::vec((any::<bool>(), any::<u32>()), 0..500)) {
        let mut d = Decoder::default();
        for (level, dur) in input {
            if let Some(f) = d.feed(level, dur) {
                prop_assert!(Frame::new(f.id(), f.unit(), f.group(), f.command()).is_ok());
            }
        }
    }
}
