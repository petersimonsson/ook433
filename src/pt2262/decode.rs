//! Streaming pulse → frame decoder.

use super::Frame;
use super::encode::{LONG, SYNC};
use crate::Pulse;
use crate::timing::within;

/// Default accepted deviation of each pulse from its nominal length, in
/// percent of the frame's estimated `T`.
pub const DEFAULT_TOLERANCE_PCT: u8 = 40;
/// Default shortest accepted `T`, in µs.
pub const DEFAULT_MIN_T_US: u16 = 100;
/// Default longest accepted `T`, in µs.
pub const DEFAULT_MAX_T_US: u16 = 1500;

/// Streaming decoder for PT2262 / EV1527 frames.
///
/// Feed it every level the receiver output holds, in order. A frame is
/// returned when the sync gap after its 24th bit arrives, so (as with
/// [`arctech::Decoder`](crate::arctech::Decoder)) the last copy of a burst
/// completes at the next rising edge; on a quiet line, feed the low so far
/// from a timeout once it exceeds the sync gap.
///
/// `T` differs from remote to remote, so the decoder does not need to be
/// told it: every bit is one short (`T`) and one long (`3T`) pulse, and `T`
/// is estimated from the bits of each frame as they arrive. Each bit must
/// match that estimate within the tolerance, the sync gap must be at least
/// about `31T`, and the frame's `T` must lie in the accepted range
/// ([`with_t_range`](Self::with_t_range)). The `T` of the last frame is
/// available from [`last_t_us`](Self::last_t_us), e.g. to transmit with
/// the timing a receiver expects.
///
/// Every copy is returned; wrap the decoder in a
/// [`RepeatFilter`](super::RepeatFilter) to get one frame per button press.
///
/// ```
/// use ook433::pt2262::{Decoder, Frame};
///
/// let sent: Frame = "0FFFFF0FFFF0".parse().unwrap();
/// let mut decoder = Decoder::new();
/// let got: Vec<_> = sent.pulses(434, 3).filter_map(|p| decoder.feed_pulse(p)).collect();
/// assert_eq!(got, [sent; 3]);
/// assert_eq!(decoder.last_t_us(), Some(434));
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Decoder {
    tolerance_pct: u8,
    min_t_us: u16,
    max_t_us: u16,
    /// High pulse waiting for its low.
    last_high: Option<u32>,
    /// Bits received since the last reset, newest in bit 0.
    bits: u32,
    /// Number of valid bits in `bits` (at most 24).
    count: u8,
    /// Sum of the periods (high + low) of those bits.
    period_sum: u32,
    last_t_us: Option<u16>,
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder {
    /// A decoder with the default tolerance and `T` range.
    pub const fn new() -> Self {
        Self {
            tolerance_pct: DEFAULT_TOLERANCE_PCT,
            min_t_us: DEFAULT_MIN_T_US,
            max_t_us: DEFAULT_MAX_T_US,
            last_high: None,
            bits: 0,
            count: 0,
            period_sum: 0,
            last_t_us: None,
        }
    }

    /// Sets the accepted deviation of each pulse, in percent of `T`.
    /// Values above 49 are treated as 49, which keeps short and long
    /// pulses apart.
    pub const fn with_tolerance(mut self, pct: u8) -> Self {
        self.tolerance_pct = if pct > 49 { 49 } else { pct };
        self
    }

    /// Accepts only frames whose `T` lies in `min_t_us..=max_t_us`.
    pub const fn with_t_range(mut self, min_t_us: u16, max_t_us: u16) -> Self {
        self.min_t_us = min_t_us;
        self.max_t_us = max_t_us;
        self
    }

    /// `T` of the last decoded frame, in µs.
    pub const fn last_t_us(&self) -> Option<u16> {
        self.last_t_us
    }

    /// Discards any partially received frame.
    pub fn reset(&mut self) {
        self.last_high = None;
        self.clear();
    }

    fn clear(&mut self) {
        self.bits = 0;
        self.count = 0;
        self.period_sum = 0;
    }

    /// Feeds one [`Pulse`]. See [`feed`](Self::feed).
    #[inline]
    pub fn feed_pulse(&mut self, pulse: Pulse) -> Option<Frame> {
        self.feed(pulse.level, pulse.duration_us)
    }

    /// Feeds the receiver output having been at `level` for `duration_us`.
    ///
    /// Returns a frame when this pulse completes one.
    pub fn feed(&mut self, level: bool, duration_us: u32) -> Option<Frame> {
        if level {
            self.last_high = Some(duration_us);
            return None;
        }
        // Every symbol is a high followed by a low.
        let Some(high) = self.last_high.take() else {
            self.clear();
            return None;
        };
        let low = duration_us;

        if self.count == Frame::BITS {
            if let Some(frame) = self.sync(high, low) {
                return Some(frame);
            }
        }
        self.bit(high, low);
        None
    }

    /// `T` estimated from the bits so far, in µs.
    fn t_estimate(&self) -> u32 {
        // Each bit lasts 4T.
        self.period_sum / (4 * self.count as u32)
    }

    /// Completes the frame if (`high`, `low`) is its sync.
    fn sync(&mut self, high: u32, low: u32) -> Option<Frame> {
        let t = self.t_estimate();
        let min_low = u64::from(t) * u64::from(SYNC) * (100 - u64::from(self.tolerance_pct)) / 100;
        let ok = within(high, t, self.tolerance_pct)
            && u64::from(low) >= min_low
            && (self.min_t_us as u32..=self.max_t_us as u32).contains(&t);
        if !ok {
            return None;
        }
        let frame = Frame::from_bits(self.bits & Frame::MAX).ok()?;
        self.last_t_us = Some(t as u16);
        self.clear();
        Some(frame)
    }

    /// Adds (`high`, `low`) as a bit, or starts over if it is not one.
    fn bit(&mut self, high: u32, low: u32) {
        let (short, long) = if high < low { (high, low) } else { (low, high) };
        let period = high.saturating_add(low);
        // The first bit sets the estimate; later ones must agree with it.
        let first = self.count == 0;
        let t = if first { period / 4 } else { self.t_estimate() };
        let tol = self.tolerance_pct;
        if !(within(short, t, tol) && within(long, t * LONG as u32, tol)) {
            self.clear();
            // A pair that does not fit the bits before it can still be the
            // first bit of a new frame.
            if !first {
                self.bit(high, low);
            }
            return;
        }
        if self.count == Frame::BITS {
            // A 25th bit: no sync came. Slide the window so a frame that
            // started after some noise bits can still complete.
            self.period_sum -= self.period_sum / Frame::BITS as u32;
            self.count -= 1;
        }
        self.bits = (self.bits << 1) | u32::from(high > low);
        self.count += 1;
        self.period_sum = self.period_sum.saturating_add(period);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    extern crate std;
    use std::vec::Vec;

    fn decode(d: &mut Decoder, pulses: impl IntoIterator<Item = Pulse>) -> Vec<Frame> {
        pulses.into_iter().filter_map(|p| d.feed_pulse(p)).collect()
    }

    fn frame(s: &str) -> Frame {
        s.parse().unwrap()
    }

    #[test]
    fn roundtrip_over_t_range() {
        for t in [100, 150, 350, 434, 700, 1500] {
            for s in [
                "0FFFFF0FFFFF",
                "000000000000",
                "111111111111",
                "F0F01F1F0FF1",
            ] {
                let f = frame(s);
                let mut d = Decoder::new();
                assert_eq!(decode(&mut d, f.pulses(t, 4)), [f; 4], "{s} at T={t}");
                assert_eq!(d.last_t_us(), Some(t));
            }
            // Binary (EV1527) codes too.
            let f = Frame::from_bits(0xA5_5A52).unwrap();
            assert_eq!(decode(&mut Decoder::new(), f.pulses(t, 2)), [f; 2]);
        }
    }

    #[test]
    fn t_outside_range_is_rejected() {
        let f = frame("0FFFFF0FFFFF");
        assert!(decode(&mut Decoder::new(), f.pulses(90, 3)).is_empty());
        assert!(decode(&mut Decoder::new(), f.pulses(1600, 3)).is_empty());
        let mut narrow = Decoder::new().with_t_range(400, 500);
        assert!(decode(&mut narrow, f.pulses(350, 3)).is_empty());
        assert_eq!(decode(&mut narrow, f.pulses(434, 3)), [f; 3]);
    }

    /// Skew like a super-regenerative receiver's: highs short, lows long.
    #[test]
    fn tolerates_receiver_skew_and_jitter() {
        let f = frame("0FFFFF0FFFF0");
        let mut seed = 7u32;
        let pulses = f.pulses(434, 5).map(|p| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let jitter = (seed >> 16) % 61; // 0..=60 µs
            let d = if p.level {
                p.duration_us - 60 + jitter
            } else {
                p.duration_us + 30 + jitter
            };
            Pulse {
                level: p.level,
                duration_us: d,
            }
        });
        assert_eq!(decode(&mut Decoder::new(), pulses), [f; 5]);
    }

    #[test]
    fn noise_before_frame() {
        let f = frame("0FFFFFF0FFF0");
        let noise = [
            Pulse::high(90),
            Pulse::low(2000),
            // Valid-looking bits right before the frame.
            Pulse::high(434),
            Pulse::low(1302),
            Pulse::high(1302),
            Pulse::low(434),
        ];
        let p = noise.into_iter().chain(f.pulses(434, 2));
        assert_eq!(decode(&mut Decoder::new(), p), [f; 2]);
    }

    #[test]
    fn corrupt_bit_drops_only_that_copy() {
        let f = frame("0FFFFF0FFFFF");
        let mut p: Vec<_> = f.pulses(350, 3).collect();
        p[PULSES + 10] = Pulse::low(700); // 2T: neither short nor long
        assert_eq!(decode(&mut Decoder::new(), p), [f; 2]);
    }

    const PULSES: usize = super::super::PULSES_PER_FRAME;

    #[test]
    fn truncated_frame_and_bad_sync() {
        let f = frame("0FFFFF0FFFFF");
        let p: Vec<_> = f.pulses(350, 1).collect();
        // Missing last bit.
        let mut short = p[..46].to_vec();
        short.extend([Pulse::high(350), Pulse::low(10_850)]);
        assert!(decode(&mut Decoder::new(), short).is_empty());
        // Sync gap too short (10T).
        let mut bad = p.clone();
        bad[49] = Pulse::low(3500);
        assert!(decode(&mut Decoder::new(), bad).is_empty());
        // Long idle instead of the sync gap still ends the frame.
        let mut idle = p;
        idle[49] = Pulse::low(1_000_000);
        assert_eq!(decode(&mut Decoder::new(), idle), [f]);
    }

    #[test]
    fn mixed_t_bits_rejected() {
        // First half at T=350, second half at T=700: not one remote.
        let f = frame("FFFFFFFFFFFF");
        let a: Vec<_> = f.pulses(350, 1).take(24).collect();
        let b: Vec<_> = f.pulses(700, 1).skip(24).collect();
        let p = a.into_iter().chain(b);
        assert!(decode(&mut Decoder::new(), p).is_empty());
    }

    #[test]
    fn consecutive_lows_and_reset() {
        let f = frame("0FFFFF0FFFFF");
        let mut p: Vec<_> = f.pulses(350, 1).collect();
        p.insert(20, Pulse::low(350));
        let mut d = Decoder::new();
        assert!(decode(&mut d, p).is_empty());
        let mut p: Vec<_> = f.pulses(350, 1).collect();
        let tail = p.split_off(30);
        decode(&mut d, p);
        d.reset();
        assert!(decode(&mut d, tail).is_empty());
        assert_eq!(decode(&mut d, f.pulses(350, 1)), [f]);
    }

    #[test]
    fn tolerance_is_capped() {
        assert_eq!(Decoder::new().with_tolerance(90).tolerance_pct, 49);
    }
}
