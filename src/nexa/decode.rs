//! Streaming pulse → frame decoding.

use super::NexaFrame;
use super::symbol::{DIM_MARKER, Symbol, pair_to_bit};
use crate::{Pulse, Timing};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Waiting for a sync symbol.
    Idle,
    /// Collecting physical bits after a sync.
    Data {
        bits: u64,
        /// Logical bits collected so far.
        count: u8,
        /// First half of the current logical bit, if received.
        half: Option<Symbol>,
        /// A dim marker was seen at [`NexaFrame::DIM_MARKER_INDEX`].
        dim: bool,
    },
}

const DATA_START: State = State::Data {
    bits: 0,
    count: 0,
    half: None,
    dim: false,
};

/// Streaming Nexa decoder.
///
/// Feed it the duration of every level the receiver output holds, e.g.
/// measured between GPIO edges, and it returns a frame each time one
/// completes. It never allocates, never panics, and resynchronises on the
/// next sync symbol after any invalid input.
///
/// The decoder is plain data, so in an interrupt handler it can live in a
/// `critical_section::Mutex<RefCell<Decoder>>` or an RTIC/Embassy resource.
///
/// Every repeat of a transmission is returned; filter duplicates in the
/// application if needed.
///
/// A frame is completed by the low that follows its last bit. That low is
/// only measured at the *next* rising edge, so the last repeat of a burst is
/// returned when the receiver next goes high (usually noise, shortly after).
/// If the receiver stays quiet, call `feed(false, elapsed_us)` from a
/// timeout once the line has been low for [`Timing::pause_us`].
///
/// ```
/// use rcswitch::{Timing, nexa::{Command, Decoder, NexaFrame}};
///
/// let sent = NexaFrame::new(42, 3, false, Command::On).unwrap();
/// let mut decoder = Decoder::new(Timing::NEXA);
/// let mut received = None;
/// for pulse in sent.pulses(Timing::NEXA, 1) {
///     if let Some(frame) = decoder.feed(pulse.level, pulse.duration_us) {
///         received = Some(frame);
///     }
/// }
/// assert_eq!(received, Some(sent));
/// ```
#[derive(Debug, Clone)]
pub struct Decoder {
    timing: Timing,
    state: State,
    /// The last pulse was a high of ≈T, so a low may complete a symbol.
    high_ok: bool,
}

impl Decoder {
    /// Creates a decoder that classifies durations with `timing`.
    pub const fn new(timing: Timing) -> Self {
        Self {
            timing,
            state: State::Idle,
            high_ok: false,
        }
    }

    /// The timing in use.
    pub const fn timing(&self) -> &Timing {
        &self.timing
    }

    /// Discards any partially received frame.
    pub fn reset(&mut self) {
        self.state = State::Idle;
        self.high_ok = false;
    }

    /// `true` while a frame is being received (a sync has been seen).
    pub const fn in_frame(&self) -> bool {
        matches!(self.state, State::Data { .. })
    }

    /// Feeds one [`Pulse`]. See [`feed`](Self::feed).
    #[inline]
    pub fn feed_pulse(&mut self, pulse: Pulse) -> Option<NexaFrame> {
        self.feed(pulse.level, pulse.duration_us)
    }

    /// Feeds the receiver output having been at `level` for `duration_us`.
    ///
    /// Returns a frame when this pulse completes one.
    pub fn feed(&mut self, level: bool, duration_us: u32) -> Option<NexaFrame> {
        if level {
            self.high_ok = self.timing.matches(duration_us, 1);
            if !self.high_ok {
                self.state = State::Idle;
            }
            return None;
        }

        // A symbol is a high of T followed by a low; a low without that high
        // (bad high, or two lows in a row) cannot be a symbol.
        let high_ok = core::mem::replace(&mut self.high_ok, false);
        let symbol = if high_ok {
            Symbol::classify_low(duration_us, &self.timing)
        } else {
            None
        };

        let (state, frame) = match (self.state, symbol) {
            (_, None) => (State::Idle, None),
            // A sync always (re)starts a frame, discarding partial data.
            (_, Some(Symbol::Sync)) => (DATA_START, None),
            (State::Idle, Some(_)) => (State::Idle, None),
            (
                State::Data {
                    bits,
                    count,
                    half,
                    dim,
                },
                Some(Symbol::Pause),
            ) => {
                let frame = match (half, count, dim) {
                    (None, NexaFrame::BITS, false) | (None, NexaFrame::BITS_DIM, true) => {
                        NexaFrame::from_bits(bits, count).ok()
                    }
                    _ => None,
                };
                (State::Idle, frame)
            }
            (
                State::Data {
                    bits,
                    count,
                    half: None,
                    dim,
                },
                Some(s),
            ) => (
                State::Data {
                    bits,
                    count,
                    half: Some(s),
                    dim,
                },
                None,
            ),
            (
                State::Data {
                    bits,
                    count,
                    half: Some(first),
                    dim,
                },
                Some(second),
            ) => (Self::push_pair(bits, count, dim, first, second), None),
        };
        self.state = state;
        frame
    }

    /// Adds a complete physical pair as a logical bit.
    fn push_pair(bits: u64, count: u8, dim: bool, first: Symbol, second: Symbol) -> State {
        if count >= NexaFrame::BITS_DIM {
            return State::Idle;
        }
        let (bit, dim) = match pair_to_bit(first, second) {
            Some(bit) => (bit, dim),
            None if [first, second] == DIM_MARKER && count == NexaFrame::DIM_MARKER_INDEX => {
                (false, true)
            }
            None => return State::Idle,
        };
        State::Data {
            bits: (bits << 1) | bit as u64,
            count: count + 1,
            half: None,
            dim,
        }
    }

    /// Decodes a pulse sequence, yielding every complete frame.
    pub fn decode<I: IntoIterator<Item = Pulse>>(self, pulses: I) -> Frames<I::IntoIter> {
        Frames {
            decoder: self,
            pulses: pulses.into_iter(),
        }
    }
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new(Timing::NEXA)
    }
}

/// Iterator returned by [`Decoder::decode`].
#[derive(Debug, Clone)]
pub struct Frames<I> {
    decoder: Decoder,
    pulses: I,
}

impl<I: Iterator<Item = Pulse>> Iterator for Frames<I> {
    type Item = NexaFrame;

    fn next(&mut self) -> Option<NexaFrame> {
        self.pulses
            .by_ref()
            .find_map(|p| self.decoder.feed_pulse(p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nexa::{Command, ID_MAX};

    extern crate std;
    use std::vec::Vec;

    const T: Timing = Timing::NEXA;

    fn frame(id: u32, unit: u8, group: bool, cmd: Command) -> NexaFrame {
        NexaFrame::new(id, unit, group, cmd).unwrap()
    }

    fn decode_all(pulses: impl IntoIterator<Item = Pulse>) -> Vec<NexaFrame> {
        Decoder::new(T).decode(pulses).collect()
    }

    /// Low durations (µs) of a frame's symbols, for building malformed input.
    fn lows(f: &NexaFrame) -> Vec<u32> {
        f.symbols().map(|s| s.low_us(&T)).collect()
    }

    fn from_lows(lows: &[u32]) -> Vec<Pulse> {
        lows.iter()
            .flat_map(|&l| [Pulse::high(250), Pulse::low(l)])
            .collect()
    }

    #[test]
    fn decodes_on_off_dim() {
        for cmd in [Command::On, Command::Off, Command::Dim(0), Command::Dim(15)] {
            let f = frame(ID_MAX, 7, true, cmd);
            assert_eq!(decode_all(f.pulses(T, 1)), [f]);
        }
    }

    #[test]
    fn returns_every_repeat() {
        let f = frame(1, 2, false, Command::Off);
        assert_eq!(decode_all(f.pulses(T, 5)), [f; 5]);
    }

    #[test]
    fn frame_completes_on_pause_pulse() {
        let f = frame(1, 2, false, Command::On);
        let mut d = Decoder::new(T);
        let pulses: Vec<_> = f.pulses(T, 1).collect();
        let (last, rest) = pulses.split_last().unwrap();
        for p in rest {
            assert_eq!(d.feed_pulse(*p), None);
        }
        assert!(d.in_frame());
        assert_eq!(d.feed_pulse(*last), Some(f));
        assert!(!d.in_frame());
    }

    #[test]
    fn pause_has_no_upper_bound() {
        let f = frame(9, 9, false, Command::On);
        let mut l = lows(&f);
        *l.last_mut().unwrap() = u32::MAX;
        assert_eq!(decode_all(from_lows(&l)), [f]);
    }

    #[test]
    fn rejects_truncated_frame() {
        let f = frame(9, 9, false, Command::On);
        let mut l = lows(&f);
        l.remove(l.len() - 2); // drop the last physical bit
        assert!(decode_all(from_lows(&l)).is_empty());
    }

    #[test]
    fn rejects_dim_marker_outside_its_slot() {
        let f = frame(0, 0, false, Command::Off);
        let mut l = lows(&f);
        // Turn logical bit 3 into a dim marker.
        l[1 + 2 * 3] = 250;
        l[2 + 2 * 3] = 250;
        assert!(decode_all(from_lows(&l)).is_empty());
    }

    #[test]
    fn rejects_dim_marker_in_32_bit_frame() {
        let f = frame(0, 0, false, Command::On);
        let mut l = lows(&f);
        let i = 1 + 2 * NexaFrame::DIM_MARKER_INDEX as usize;
        l[i] = 250;
        l[i + 1] = 250;
        assert!(decode_all(from_lows(&l)).is_empty());
    }

    #[test]
    fn rejects_36_bits_without_dim_marker() {
        let dim = frame(0, 0, false, Command::Dim(1));
        let mut l = lows(&dim);
        let i = 1 + 2 * NexaFrame::DIM_MARKER_INDEX as usize;
        l[i] = 1250; // marker → logical 1
        assert!(decode_all(from_lows(&l)).is_empty());
    }

    #[test]
    fn rejects_overlong_frame() {
        let f = frame(0, 0, false, Command::Dim(1));
        let mut l = lows(&f);
        let pause = l.pop().unwrap();
        l.extend([1250, 250, pause]);
        assert!(decode_all(from_lows(&l)).is_empty());
    }

    #[test]
    fn rejects_invalid_pair() {
        let f = frame(0, 0, false, Command::On);
        let mut l = lows(&f);
        l[1] = 1250;
        l[2] = 1250; // long, long
        assert!(decode_all(from_lows(&l)).is_empty());
    }

    #[test]
    fn rejects_bad_high() {
        let f = frame(0, 0, false, Command::On);
        let mut p: Vec<_> = f.pulses(T, 1).collect();
        p[20] = Pulse::high(600);
        assert!(decode_all(p).is_empty());
    }

    #[test]
    fn rejects_non_alternating_levels() {
        let f = frame(0, 0, false, Command::On);
        let mut p: Vec<_> = f.pulses(T, 1).collect();
        p.remove(20); // removes a high → two lows in a row
        assert!(decode_all(p).is_empty());
    }

    #[test]
    fn resyncs_after_corruption() {
        let f = frame(0x155_5555, 4, false, Command::On);
        let mut p: Vec<_> = f.pulses(T, 3).collect();
        p[30] = Pulse::low(700); // corrupt the first repeat only
        assert_eq!(decode_all(p), [f, f]);
    }

    #[test]
    fn sync_restarts_partial_frame() {
        let f = frame(3, 3, false, Command::Off);
        let mut p: Vec<_> = f.pulses(T, 1).take(40).collect();
        p.extend(f.pulses(T, 1));
        assert_eq!(decode_all(p), [f]);
    }

    #[test]
    fn different_frames_back_to_back() {
        let a = frame(1, 1, false, Command::On);
        let b = frame(2, 2, true, Command::Dim(8));
        let p = a.pulses(T, 2).chain(b.pulses(T, 2));
        assert_eq!(decode_all(p), [a, a, b, b]);
    }

    #[test]
    fn reset_discards_partial_frame() {
        let f = frame(5, 5, false, Command::On);
        let mut d = Decoder::new(T);
        let p: Vec<_> = f.pulses(T, 1).collect();
        for x in &p[..50] {
            d.feed_pulse(*x);
        }
        d.reset();
        assert!(p[50..].iter().all(|x| d.feed_pulse(*x).is_none()));
    }

    #[test]
    fn classify_low_windows() {
        assert_eq!(Symbol::classify_low(250, &T), Some(Symbol::Short));
        assert_eq!(Symbol::classify_low(1250, &T), Some(Symbol::Long));
        assert_eq!(Symbol::classify_low(2500, &T), Some(Symbol::Sync));
        assert_eq!(Symbol::classify_low(10_000, &T), Some(Symbol::Pause));
        assert_eq!(Symbol::classify_low(600, &T), None);
        assert_eq!(Symbol::classify_low(5000, &T), None);
        assert_eq!(Symbol::classify_low(0, &T), None);
    }
}
