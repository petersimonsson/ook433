//! PT2262: decoding a real recording, and encode → (skew, jitter) → decode
//! property tests.

use ook433::Pulse;
use ook433::pt2262::{Decoder, Frame, RepeatFilter, TypeB};
use proptest::prelude::*;

/// Pulses of an rtl_433 OOK pulse file (`<high> <low>` per line).
fn read_ook(text: &str) -> Vec<Pulse> {
    text.lines()
        .filter(|l| !l.starts_with(';') && !l.trim().is_empty())
        .flat_map(|l| {
            let mut it = l.split_whitespace().map(|t| t.parse::<u32>().unwrap());
            [
                Pulse::high(it.next().unwrap()),
                Pulse::low(it.next().unwrap()),
            ]
        })
        .collect()
}

/// `recordings/pt2262-type-b.ook`: a real rc-switch "type B" PT2262 remote
/// (T ≈ 434 µs), recorded with the RP2040 `capture` example through an
/// MX-RM-5V receiver and converted with `capture_to_ook`. Four presses:
/// address 1 channel 3 off, channel 4 off, channel 4 on, channel 3 on.
/// Each but the last ends with copies of the remote's release code
/// `0FFFFFFFFFF1`. (rtl_433 stops reading pulse files at free-text
/// comments, so the description lives here.)
#[test]
fn decodes_real_type_b_remote() {
    let pulses = read_ook(include_str!("recordings/pt2262-type-b.ook"));
    let mut rx = RepeatFilter::new(Decoder::new());
    let got: Vec<Frame> = pulses.iter().filter_map(|&p| rx.feed_pulse(p)).collect();

    let b = |channel, on| TypeB::new(1, channel, on).unwrap().frame();
    let release: Frame = "0FFFFFFFFFF1".parse().unwrap();
    assert_eq!(
        got,
        [
            b(3, false),
            release,
            b(4, false),
            release,
            b(4, true),
            release,
            b(3, true),
        ]
    );
    let t = rx.decoder().last_t_us().unwrap();
    assert!((420..=450).contains(&t), "T = {t} µs");

    // Every copy, not just one per press.
    let mut raw = Decoder::new();
    let copies = pulses.iter().filter_map(|&p| raw.feed_pulse(p)).count();
    assert!(copies >= 45, "{copies} copies");
}

proptest! {
    #[test]
    fn roundtrip_with_skew_and_jitter(
        bits in 0..=Frame::MAX,
        t_us in 150u16..=1000,
        // Receiver skew: highs shortened, lows lengthened by the same
        // amount (a super-regenerative receiver does this).
        skew_pct in 0u32..=15,
        jitter_pct in 0u32..=10,
        seed in any::<u64>(),
    ) {
        let frame = Frame::from_bits(bits).unwrap();
        let mut rng = seed;
        let skew = u32::from(t_us) * skew_pct / 100;
        let max_jitter = u32::from(t_us) * jitter_pct / 100;
        let pulses: Vec<Pulse> = frame
            .pulses(t_us, 4)
            .map(|p| {
                rng = rng.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                let j = ((rng >> 33) as u32) % (2 * max_jitter + 1);
                let d = if p.level {
                    p.duration_us - skew
                } else {
                    p.duration_us + skew
                };
                Pulse { level: p.level, duration_us: d + j - max_jitter }
            })
            .collect();
        let mut d = Decoder::new();
        let got: Vec<_> = pulses.iter().filter_map(|&p| d.feed_pulse(p)).collect();
        prop_assert_eq!(got, vec![frame; 4]);
    }

    #[test]
    fn tristate_display_roundtrip(trits in prop::array::uniform12(0u8..3)) {
        let s: String = trits.iter().map(|&t| ['0', '1', 'F'][t as usize]).collect();
        let frame: Frame = s.parse().unwrap();
        prop_assert_eq!(frame.to_string(), s);
    }
}
