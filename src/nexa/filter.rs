//! One frame per button press.

use super::{Decoder, NexaFrame};
use crate::Pulse;

/// Wraps a [`Decoder`] and turns bursts of identical repeats into a single
/// frame.
///
/// A frame is reported once it has been received `min_repeats` times, each
/// copy completing within `max_gap_us` of the previous one. Further copies
/// in the same burst (and a held-down button, which repeats continuously)
/// are suppressed. A different frame, or the same frame after a longer gap,
/// starts a new burst.
///
/// Time is measured by summing the fed durations, so no clock is needed.
///
/// Requiring two copies rejects nearly all noise-induced false frames while
/// still tolerating several lost repeats out of the usual five. Pressing the
/// same button twice within `max_gap_us` is reported once.
///
/// ```
/// use rcswitch::{Timing, nexa::{Command, Decoder, NexaFrame, RepeatFilter}};
///
/// let sent = NexaFrame::new(42, 3, false, Command::On).unwrap();
/// let mut rx = RepeatFilter::new(Decoder::new(Timing::NEXA));
/// let frames: Vec<_> = sent
///     .pulses(Timing::NEXA, 5)
///     .filter_map(|p| rx.feed_pulse(p))
///     .collect();
/// assert_eq!(frames, [sent]);
/// ```
#[derive(Debug, Clone)]
pub struct RepeatFilter {
    decoder: Decoder,
    min_repeats: u8,
    max_gap_us: u32,
    last: Option<NexaFrame>,
    /// Copies of `last` in the current burst, saturating at `min_repeats`.
    count: u8,
    /// Time since `last` was received.
    since_last_us: u32,
}

impl RepeatFilter {
    /// Default number of copies required before reporting a frame.
    pub const DEFAULT_MIN_REPEATS: u8 = 2;
    /// Default maximum time between consecutive copies of a burst. One
    /// frame lasts ≈80 ms, so this tolerates one lost repeat.
    pub const DEFAULT_MAX_GAP_US: u32 = 200_000;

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

    /// The wrapped decoder.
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
    pub fn feed_pulse(&mut self, pulse: Pulse) -> Option<NexaFrame> {
        self.feed(pulse.level, pulse.duration_us)
    }

    /// Feeds the receiver output having been at `level` for `duration_us`.
    ///
    /// Returns a frame when it has been confirmed by enough repeats.
    pub fn feed(&mut self, level: bool, duration_us: u32) -> Option<NexaFrame> {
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
    use crate::Timing;
    use crate::nexa::Command;

    extern crate std;
    use std::vec::Vec;

    const T: Timing = Timing::NEXA;

    fn frame(id: u32, cmd: Command) -> NexaFrame {
        NexaFrame::new(id, 1, false, cmd).unwrap()
    }

    fn run(filter: RepeatFilter, pulses: impl IntoIterator<Item = Pulse>) -> Vec<NexaFrame> {
        let mut filter = filter;
        pulses
            .into_iter()
            .filter_map(|p| filter.feed_pulse(p))
            .collect()
    }

    fn default_filter() -> RepeatFilter {
        RepeatFilter::new(Decoder::new(T))
    }

    /// Line idle (a noise high followed by a long low).
    fn silence(us: u32) -> [Pulse; 2] {
        [Pulse::high(50), Pulse::low(us)]
    }

    #[test]
    fn burst_reported_once() {
        let f = frame(1, Command::On);
        assert_eq!(run(default_filter(), f.pulses(T, 5)), [f]);
    }

    #[test]
    fn single_copy_needs_min_repeats() {
        let f = frame(1, Command::On);
        assert!(run(default_filter(), f.pulses(T, 1)).is_empty());
        assert_eq!(
            run(default_filter().with_min_repeats(1), f.pulses(T, 1)),
            [f]
        );
        assert_eq!(
            run(default_filter().with_min_repeats(0), f.pulses(T, 3)),
            [f]
        );
    }

    #[test]
    fn higher_min_repeats() {
        let f = frame(1, Command::On);
        let filter = || default_filter().with_min_repeats(4);
        assert!(run(filter(), f.pulses(T, 3)).is_empty());
        assert_eq!(run(filter(), f.pulses(T, 5)), [f]);
    }

    #[test]
    fn held_button_reported_once() {
        let f = frame(1, Command::On);
        assert_eq!(run(default_filter(), f.pulses(T, 200)), [f]);
    }

    #[test]
    fn separate_presses_reported_separately() {
        let f = frame(1, Command::On);
        let p = f.pulses(T, 5).chain(silence(500_000)).chain(f.pulses(T, 5));
        assert_eq!(run(default_filter(), p), [f, f]);
    }

    #[test]
    fn short_gap_merges_presses() {
        let f = frame(1, Command::On);
        let p = f.pulses(T, 5).chain(silence(50_000)).chain(f.pulses(T, 5));
        assert_eq!(run(default_filter(), p), [f]);
    }

    #[test]
    fn tolerates_lost_repeats() {
        let f = frame(0x155_5555, Command::Off);
        let mut p: Vec<_> = f.pulses(T, 5).collect();
        let n = f.pulse_count(1);
        // Corrupt repeats 1 and 3 (0-based); repeats 0, 2, 4 remain, each
        // gap ≈ 2 frames.
        p[n + 10] = Pulse::low(700);
        p[3 * n + 10] = Pulse::low(700);
        assert_eq!(run(default_filter(), p), [f]);
    }

    #[test]
    fn different_frames_each_reported() {
        let on = frame(1, Command::On);
        let off = frame(1, Command::Off);
        let p = on
            .pulses(T, 5)
            .chain(off.pulses(T, 5))
            .chain(on.pulses(T, 5));
        assert_eq!(run(default_filter(), p), [on, off, on]);
    }

    #[test]
    fn interleaved_noise_frame_does_not_merge() {
        // A, B, A within the gap: B breaks A's burst, so the second A alone
        // is not enough.
        let a = frame(1, Command::On);
        let b = frame(2, Command::On);
        let p = a.pulses(T, 1).chain(b.pulses(T, 1)).chain(a.pulses(T, 1));
        assert!(run(default_filter(), p).is_empty());
    }

    #[test]
    fn reset_forgets_burst() {
        let f = frame(1, Command::On);
        let mut filter = default_filter();
        let first: Vec<_> = f
            .pulses(T, 3)
            .filter_map(|p| filter.feed_pulse(p))
            .collect();
        assert_eq!(first, [f]);
        filter.reset();
        let again: Vec<_> = f
            .pulses(T, 3)
            .filter_map(|p| filter.feed_pulse(p))
            .collect();
        assert_eq!(again, [f]);
    }
}
