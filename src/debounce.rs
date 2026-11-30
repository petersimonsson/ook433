//! Removing short noise spikes from a pulse stream.

use crate::Pulse;

/// Merges pulses shorter than a threshold into the surrounding pulse.
///
/// Cheap receivers, especially super-regenerative ones such as the
/// MX-RM-5V / XY-MK-5V, output a constant stream of noise spikes that also
/// land inside real transmissions and split their pulses. Feeding the
/// receiver output through a `Debounce` before a decoder drops those
/// spikes:
///
/// * A pulse shorter than `min_us` is a glitch. It and the pulse after it
///   (the interrupted level resuming) are added to the pulse before it.
/// * A pulse at the same level as the one before it is added to it, so
///   input that does not alternate (e.g. after a missed edge) still yields
///   alternating output.
///
/// The level only changes once the new level has held for `min_us`, so
/// the result is the same as debouncing the pin itself. Pick `min_us`
/// well below the protocol's shortest pulse: about a third of `T`, e.g.
/// 80 µs for [`Timing::ARCTECH`](crate::Timing::ARCTECH).
///
/// A pulse is only known to be over when a long enough pulse follows it,
/// so output lags input by one pulse. To get the held pulse out on a quiet
/// line, call [`flush`](Self::flush).
///
/// Input timed from edge interrupts works: a spike that ends before the
/// interrupt is serviced is missed or has its level read late, and both
/// show up here as a short pulse or a repeated level, which are merged.
/// Polling the pin in a tight loop, or capturing with a timer or PIO,
/// gives exact timings.
///
/// ```
/// use ook433::{Debounce, Pulse};
///
/// let mut debounce = Debounce::new(80);
/// let input = [
///     Pulse::high(250),
///     Pulse::low(600), // a 1280 µs low split by a 30 µs spike
///     Pulse::high(30),
///     Pulse::low(650),
///     Pulse::high(250),
/// ];
/// let output: Vec<_> = input.into_iter().filter_map(|p| debounce.feed_pulse(p)).collect();
/// assert_eq!(output, [Pulse::high(250), Pulse::low(1280)]);
/// assert_eq!(debounce.flush(), Some(Pulse::high(250)));
/// ```
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Debounce {
    min_us: u32,
    /// The pulse being built; not yet known to be over.
    pending: Option<Pulse>,
    /// The last input was a glitch, so the next one continues `pending`.
    absorbing: bool,
}

impl Debounce {
    /// A filter that drops pulses shorter than `min_us`.
    pub const fn new(min_us: u32) -> Self {
        Self {
            min_us,
            pending: None,
            absorbing: false,
        }
    }

    /// The glitch threshold in microseconds.
    pub const fn min_us(&self) -> u32 {
        self.min_us
    }

    /// Feeds one input pulse. See [`feed`](Self::feed).
    #[inline]
    pub fn feed_pulse(&mut self, pulse: Pulse) -> Option<Pulse> {
        self.feed(pulse.level, pulse.duration_us)
    }

    /// Feeds the input having been at `level` for `duration_us`.
    ///
    /// Returns the previous output pulse once it is known to be over.
    pub fn feed(&mut self, level: bool, duration_us: u32) -> Option<Pulse> {
        let Some(pending) = &mut self.pending else {
            self.pending = Some(Pulse { level, duration_us });
            return None;
        };
        if self.absorbing || level == pending.level || duration_us < self.min_us {
            pending.duration_us = pending.duration_us.saturating_add(duration_us);
            // A glitch makes the next pulse a continuation; that pulse
            // itself never does, however short.
            self.absorbing = !self.absorbing && level != pending.level;
            return None;
        }
        self.pending.replace(Pulse { level, duration_us })
    }

    /// Returns the pulse being held and starts over, e.g. from a timeout
    /// when the line has gone quiet.
    ///
    /// The level the input is in now is not part of it: it has not been
    /// fed yet.
    pub fn flush(&mut self) -> Option<Pulse> {
        self.absorbing = false;
        self.pending.take()
    }

    /// Discards the pulse being held.
    pub fn reset(&mut self) {
        self.pending = None;
        self.absorbing = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Timing;
    use crate::arctech::{Command, Decoder, Frame};

    extern crate std;
    use std::vec::Vec;

    fn run(min_us: u32, input: &[(bool, u32)]) -> Vec<(bool, u32)> {
        let mut d = Debounce::new(min_us);
        let mut out: Vec<_> = input
            .iter()
            .filter_map(|&(l, us)| d.feed(l, us))
            .map(|p| (p.level, p.duration_us))
            .collect();
        out.extend(d.flush().map(|p| (p.level, p.duration_us)));
        out
    }

    #[test]
    fn clean_input_passes_unchanged() {
        let input = [(true, 250), (false, 1250), (true, 250), (false, 250)];
        assert_eq!(run(80, &input), input);
    }

    #[test]
    fn glitch_inside_pulse_is_merged() {
        let input = [
            (true, 250),
            (false, 600),
            (true, 30),
            (false, 650),
            (true, 250),
        ];
        assert_eq!(run(80, &input), [(true, 250), (false, 1280), (true, 250)]);
    }

    #[test]
    fn consecutive_glitches_are_merged() {
        let input = [
            (true, 250),
            (false, 500),
            (true, 20),
            (false, 30),
            (true, 10),
            (false, 400),
            (true, 250),
        ];
        assert_eq!(run(80, &input), [(true, 250), (false, 960), (true, 250)]);
    }

    #[test]
    fn bounce_at_transition_keeps_next_pulse() {
        // Low ends, the high starts with a 30 µs spike and a 20 µs dip.
        let input = [
            (false, 1280),
            (true, 30),
            (false, 20),
            (true, 220),
            (false, 250),
        ];
        assert_eq!(run(80, &input), [(false, 1330), (true, 220), (false, 250)]);
    }

    #[test]
    fn short_continuation_after_glitch_is_merged() {
        // The resumed level is itself shorter than the threshold.
        let input = [(false, 1000), (true, 30), (false, 40), (true, 250)];
        assert_eq!(run(80, &input), [(false, 1070), (true, 250)]);
    }

    #[test]
    fn same_level_input_is_merged() {
        let input = [(true, 250), (false, 300), (false, 950), (true, 250)];
        assert_eq!(run(80, &input), [(true, 250), (false, 1250), (true, 250)]);
    }

    #[test]
    fn durations_saturate() {
        let input = [(false, u32::MAX), (true, 10), (false, 10), (true, 250)];
        assert_eq!(run(80, &input), [(false, u32::MAX), (true, 250)]);
    }

    #[test]
    fn flush_and_reset() {
        let mut d = Debounce::new(80);
        assert_eq!(d.flush(), None);
        assert_eq!(d.feed(true, 250), None);
        assert_eq!(d.feed(false, 30), None);
        assert_eq!(d.flush(), Some(Pulse::high(280)));
        assert_eq!(d.flush(), None);
        d.feed(true, 250);
        d.reset();
        assert_eq!(d.flush(), None);
        assert_eq!(d.min_us(), 80);
    }

    /// Splits pulses with short spikes, as a noisy receiver does.
    fn add_spikes(pulses: impl Iterator<Item = Pulse>) -> Vec<Pulse> {
        let mut out = Vec::new();
        let mut seed: u32 = 0x1234_5678;
        let mut rand = move || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        for p in pulses {
            let mut left = p.duration_us;
            // Every few pulses, interrupt this one once or twice.
            while left > 200 && rand() % 3 == 0 {
                let at = 90 + rand() % (left - 190);
                let spike = 5 + rand() % 60;
                out.push(Pulse {
                    level: p.level,
                    duration_us: at,
                });
                out.push(Pulse {
                    level: !p.level,
                    duration_us: spike,
                });
                left -= at + spike.min(left - at);
            }
            out.push(Pulse {
                level: p.level,
                duration_us: left,
            });
        }
        out
    }

    #[test]
    fn decodes_frames_through_spikes() {
        let sent = Frame::new(0x225_9266, 13, false, Command::On).unwrap();
        let noisy = add_spikes(sent.pulses(Timing::ARCTECH, 5));

        let mut plain = Decoder::new(Timing::ARCTECH);
        let without = noisy.iter().filter_map(|&p| plain.feed_pulse(p)).count();

        let mut debounce = Debounce::new(80);
        let mut decoder = Decoder::new(Timing::ARCTECH).with_calibration(true);
        let with: Vec<_> = noisy
            .iter()
            .filter_map(|&p| debounce.feed_pulse(p))
            .filter_map(|p| decoder.feed_pulse(p))
            .collect();
        // The last copy's pause is still held by the debouncer.
        assert_eq!(with, [sent; 4]);
        assert!(without < 4, "spikes should break plain decoding");
    }
}
