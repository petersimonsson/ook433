//! Property tests: encode → (jitter, noise) → decode.

use proptest::prelude::*;
use rcswitch::nexa::{Command, DIM_MAX, Decoder, ID_MAX, NexaFrame, UNIT_MAX};
use rcswitch::{Pulse, Timing};

fn arb_command() -> impl Strategy<Value = Command> {
    prop_oneof![
        Just(Command::On),
        Just(Command::Off),
        (0..=DIM_MAX).prop_map(Command::Dim),
    ]
}

fn arb_frame() -> impl Strategy<Value = NexaFrame> {
    (0..=ID_MAX, 0..=UNIT_MAX, any::<bool>(), arb_command())
        .prop_map(|(id, unit, group, cmd)| NexaFrame::new(id, unit, group, cmd).unwrap())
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

fn decode(timing: Timing, pulses: impl IntoIterator<Item = Pulse>) -> Vec<NexaFrame> {
    Decoder::new(timing).decode(pulses).collect()
}

proptest! {
    #[test]
    fn roundtrip_exact(f in arb_frame(), repeats in 0u8..=6) {
        prop_assert_eq!(decode(Timing::NEXA, f.pulses(Timing::NEXA, repeats)), vec![f; repeats as usize]);
    }

    /// Every pulse independently off by up to ±25 % at nominal T.
    #[test]
    fn roundtrip_with_jitter(
        f in arb_frame(),
        offsets in prop::collection::vec(-250i32..=250, 1..200),
    ) {
        let p = jitter(f.pulses(Timing::NEXA, 3), &offsets);
        prop_assert_eq!(decode(Timing::NEXA, p), vec![f; 3]);
    }

    /// Transmitter T anywhere in 230–270 µs plus ±10 % per-pulse jitter,
    /// decoded with the default 250 µs timing.
    #[test]
    fn roundtrip_with_clock_drift(
        f in arb_frame(),
        t_us in 230u16..=270,
        offsets in prop::collection::vec(-100i32..=100, 1..200),
    ) {
        let tx = Timing { t_us, ..Timing::NEXA };
        let p = jitter(f.pulses(tx, 2), &offsets);
        prop_assert_eq!(decode(Timing::NEXA, p), vec![f; 2]);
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
            .chain(f.pulses(Timing::NEXA, 2))
            .chain(between)
            .chain(f.pulses(Timing::NEXA, 2))
            .chain(after)
            .collect();
        prop_assert_eq!(decode(Timing::NEXA, p), vec![f; 4]);
    }

    /// Arbitrary input never panics and never yields a frame out of nothing
    /// that fails validation.
    #[test]
    fn arbitrary_input_is_safe(input in prop::collection::vec((any::<bool>(), any::<u32>()), 0..500)) {
        let mut d = Decoder::default();
        for (level, dur) in input {
            if let Some(f) = d.feed(level, dur) {
                prop_assert!(NexaFrame::new(f.id(), f.unit(), f.group(), f.command()).is_ok());
            }
        }
    }
}
