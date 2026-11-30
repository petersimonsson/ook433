//! One frame per button press.

use super::{Decoder, Frame};
use crate::Pulse;

/// Wraps a [`Decoder`] and turns bursts of identical copies into a single
/// frame.
///
/// A frame is reported once it has been received `min_repeats` times, each
/// copy completing within `max_gap_us` of the previous one. Further copies
/// in the same burst (remotes repeat for as long as a button is held) are
/// suppressed. A different frame, or the same frame after a longer gap,
/// starts a new burst.
///
/// Time is measured by summing the fed durations, so no clock is needed.
///
/// ```
/// use ook433::pt2262::{Decoder, Frame, RepeatFilter};
///
/// let sent: Frame = "0FFFFF0FFFFF".parse().unwrap();
/// let mut rx = RepeatFilter::new(Decoder::new());
/// let frames: Vec<_> = sent.pulses(350, 10).filter_map(|p| rx.feed_pulse(p)).collect();
/// assert_eq!(frames, [sent]);
/// ```
#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RepeatFilter {
    decoder: Decoder,
    min_repeats: u8,
    max_gap_us: u32,
    last: Option<Frame>,
    /// Copies of `last` in the current burst, saturating at `min_repeats`.
    count: u8,
    /// Time since `last` was received.
    since_last_us: u32,
}

impl RepeatFilter {
    /// Default number of copies required before reporting a frame.
    pub const DEFAULT_MIN_REPEATS: u8 = 2;
    /// Default maximum time between consecutive copies of a burst. One
    /// copy lasts 128 `T` (55 ms at 434 µs), so this tolerates a lost copy
    /// for `T` up to about 800 µs.
    pub const DEFAULT_MAX_GAP_US: u32 = 300_000;

    /// Wraps `decoder` with the default settings.
    pub const fn new(decoder: Decoder) -> Self {
        Self {
            decoder,
            min_repeats: Self::DEFAULT_MIN_REPEATS,
            max_gap_us: Self::DEFAULT_MAX_GAP_US,
            last: None,
            count: 0,
            since_last_us: 0,
        }
    }

    /// Sets the number of copies required before reporting (`0` is treated
    /// as `1`, i.e. report the first copy and suppress the rest).
    pub const fn with_min_repeats(mut self, n: u8) -> Self {
        self.min_repeats = if n == 0 { 1 } else { n };
        self
    }

    /// Sets the maximum time between consecutive copies of one burst.
    pub const fn with_max_gap_us(mut self, us: u32) -> Self {
        self.max_gap_us = us;
        self
    }

    /// The wrapped decoder, e.g. for [`Decoder::last_t_us`].
    pub const fn decoder(&self) -> &Decoder {
        &self.decoder
    }

    /// Mutable access to the wrapped decoder.
    pub fn decoder_mut(&mut self) -> &mut Decoder {
        &mut self.decoder
    }

    /// Forgets the current burst and any partially received frame.
    pub fn reset(&mut self) {
        self.decoder.reset();
        self.last = None;
        self.count = 0;
        self.since_last_us = 0;
    }

    /// Feeds one [`Pulse`]. See [`feed`](Self::feed).
    #[inline]
    pub fn feed_pulse(&mut self, pulse: Pulse) -> Option<Frame> {
        self.feed(pulse.level, pulse.duration_us)
    }

    /// Feeds the receiver output having been at `level` for `duration_us`.
    ///
    /// Returns a frame when it has been confirmed by enough repeats.
    pub fn feed(&mut self, level: bool, duration_us: u32) -> Option<Frame> {
        self.since_last_us = self.since_last_us.saturating_add(duration_us);
        let frame = self.decoder.feed(level, duration_us)?;

        let same_burst = self.last == Some(frame) && self.since_last_us <= self.max_gap_us;
        if !same_burst {
            self.last = Some(frame);
            self.count = 0;
        }
        self.since_last_us = 0;

        if self.count < self.min_repeats {
            self.count += 1;
            if self.count == self.min_repeats {
                return Some(frame);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    extern crate std;
    use std::vec::Vec;

    const T: u16 = 434;

    fn run(mut filter: RepeatFilter, pulses: impl IntoIterator<Item = Pulse>) -> Vec<Frame> {
        pulses
            .into_iter()
            .filter_map(|p| filter.feed_pulse(p))
            .collect()
    }

    fn filter() -> RepeatFilter {
        RepeatFilter::new(Decoder::new())
    }

    fn frame(s: &str) -> Frame {
        s.parse().unwrap()
    }

    fn silence(us: u32) -> [Pulse; 2] {
        [Pulse::high(50), Pulse::low(us)]
    }

    #[test]
    fn held_button_reported_once() {
        let f = frame("0FFFFF0FFFFF");
        assert_eq!(run(filter(), f.pulses(T, 100)), [f]);
    }

    #[test]
    fn min_repeats() {
        let f = frame("0FFFFF0FFFFF");
        assert!(run(filter(), f.pulses(T, 1)).is_empty());
        assert_eq!(run(filter().with_min_repeats(0), f.pulses(T, 3)), [f]);
        assert!(run(filter().with_min_repeats(4), f.pulses(T, 3)).is_empty());
    }

    #[test]
    fn presses_and_release_code() {
        // A press, then the code the recorded remote sends on release.
        let on = frame("0FFFFF0FFFFF");
        let release = frame("0FFFFFFFFFF1");
        let p = on
            .pulses(T, 8)
            .chain(release.pulses(T, 2))
            .chain(silence(500_000))
            .chain(on.pulses(T, 8));
        assert_eq!(run(filter(), p), [on, release, on]);
    }

    #[test]
    fn short_gap_merges_presses() {
        let f = frame("0FFFFF0FFFF0");
        let p = f.pulses(T, 4).chain(silence(100_000)).chain(f.pulses(T, 4));
        assert_eq!(run(filter(), p), [f]);
    }

    #[test]
    fn reset_and_last_t() {
        let f = frame("0FFFFF0FFFF0");
        let mut rx = filter();
        let got: Vec<_> = f.pulses(T, 3).filter_map(|p| rx.feed_pulse(p)).collect();
        assert_eq!(got, [f]);
        assert_eq!(rx.decoder().last_t_us(), Some(T));
        rx.reset();
        rx.decoder_mut().reset();
        let got: Vec<_> = f.pulses(T, 3).filter_map(|p| rx.feed_pulse(p)).collect();
        assert_eq!(got, [f]);
    }
}
