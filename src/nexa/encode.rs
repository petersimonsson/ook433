//! Frame → pulse encoding.

use core::fmt;

use super::NexaFrame;
use super::symbol::{Symbols, symbol_at, symbols_per_frame};
use crate::{Pulse, Timing};

/// Number of transmissions real remotes typically send per button press.
pub const DEFAULT_REPEATS: u8 = 5;

/// Most pulses a single (dim) frame can produce: 74 symbols × (high + low).
pub const MAX_PULSES_PER_FRAME: usize = 2 * symbols_per_frame(NexaFrame::BITS_DIM);

/// Errors from [`NexaFrame::encode_into`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EncodeError {
    /// The buffer is shorter than the waveform.
    BufferTooSmall {
        /// Number of durations required.
        needed: usize,
    },
    /// A duration does not fit the buffer's element type.
    DurationOverflow {
        /// The offending duration in microseconds.
        duration_us: u32,
    },
}

impl fmt::Display for EncodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BufferTooSmall { needed } => {
                write!(f, "buffer too small, {needed} durations needed")
            }
            Self::DurationOverflow { duration_us } => {
                write!(
                    f,
                    "duration {duration_us} µs does not fit buffer element type"
                )
            }
        }
    }
}

impl core::error::Error for EncodeError {}

impl NexaFrame {
    /// The symbols of one transmission of this frame: sync, two per logical
    /// bit, pause.
    pub const fn symbols(&self) -> Symbols {
        Symbols::new(self)
    }

    /// Lazily encodes `repeats` back-to-back transmissions of this frame
    /// into alternating high/low pulses, starting with high.
    ///
    /// Needs no buffer; suitable for bit-banging. `repeats == 0` yields
    /// nothing.
    pub const fn pulses(&self, timing: Timing, repeats: u8) -> Encoder {
        let (bits, len) = self.to_bits();
        Encoder {
            bits,
            len,
            dim: self.is_dim(),
            timing,
            repeats_left: repeats,
            k: 0,
            low_phase: false,
        }
    }

    /// Total pulses produced by [`pulses`](Self::pulses) with `repeats`.
    pub const fn pulse_count(&self, repeats: u8) -> usize {
        2 * symbols_per_frame(self.bit_len()) * repeats as usize
    }

    /// Writes the waveform's durations (µs, alternating high/low, starting
    /// with high) into `buf`, e.g. for DMA, RMT or PWM-sequence peripherals.
    ///
    /// Returns the number of durations written. On error `buf` may be
    /// partially written.
    pub fn encode_into<D: TryFrom<u32>>(
        &self,
        timing: Timing,
        repeats: u8,
        buf: &mut [D],
    ) -> Result<usize, EncodeError> {
        let needed = self.pulse_count(repeats);
        if buf.len() < needed {
            return Err(EncodeError::BufferTooSmall { needed });
        }
        for (slot, pulse) in buf.iter_mut().zip(self.pulses(timing, repeats)) {
            *slot = D::try_from(pulse.duration_us).map_err(|_| EncodeError::DurationOverflow {
                duration_us: pulse.duration_us,
            })?;
        }
        Ok(needed)
    }
}

/// Pulse iterator returned by [`NexaFrame::pulses`].
#[derive(Debug, Clone)]
pub struct Encoder {
    bits: u64,
    len: u8,
    dim: bool,
    timing: Timing,
    /// Transmissions not yet finished, including the current one.
    repeats_left: u8,
    /// Symbol index within the current transmission.
    k: usize,
    /// `true` once the current symbol's high pulse has been emitted.
    low_phase: bool,
}

impl Iterator for Encoder {
    type Item = Pulse;

    fn next(&mut self) -> Option<Pulse> {
        if self.repeats_left == 0 {
            return None;
        }
        if !self.low_phase {
            self.low_phase = true;
            return Some(Pulse::high(self.timing.short_us()));
        }
        let low = symbol_at(self.bits, self.len, self.dim, self.k).low_us(&self.timing);
        self.low_phase = false;
        self.k += 1;
        if self.k == symbols_per_frame(self.len) {
            self.k = 0;
            self.repeats_left -= 1;
        }
        Some(Pulse::low(low))
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = if self.repeats_left == 0 {
            0
        } else {
            let per_frame = symbols_per_frame(self.len);
            (self.repeats_left as usize - 1) * 2 * per_frame + 2 * (per_frame - self.k)
                - self.low_phase as usize
        };
        (n, Some(n))
    }
}

impl ExactSizeIterator for Encoder {}
impl core::iter::FusedIterator for Encoder {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nexa::{Command, ID_MAX, Symbol};

    extern crate std;
    use std::vec::Vec;

    const T: Timing = Timing::NEXA;

    fn frame(id: u32, unit: u8, group: bool, cmd: Command) -> NexaFrame {
        NexaFrame::new(id, unit, group, cmd).unwrap()
    }

    /// Reference decoding of a symbol stream back to (bits, len, dim),
    /// written independently of `symbol_at`.
    fn symbols_to_bits(syms: &[Symbol]) -> (u64, u8, bool) {
        assert_eq!(syms.first(), Some(&Symbol::Sync));
        assert_eq!(syms.last(), Some(&Symbol::Pause));
        let body = &syms[1..syms.len() - 1];
        assert_eq!(body.len() % 2, 0);
        let mut bits = 0u64;
        let mut dim = false;
        for (i, pair) in body.chunks(2).enumerate() {
            let b = match (pair[0], pair[1]) {
                (Symbol::Long, Symbol::Short) => 1,
                (Symbol::Short, Symbol::Long) => 0,
                (Symbol::Short, Symbol::Short) => {
                    assert_eq!(i, NexaFrame::DIM_MARKER_INDEX as usize);
                    dim = true;
                    0
                }
                other => panic!("invalid pair {other:?} at {i}"),
            };
            bits = (bits << 1) | b;
        }
        (bits, (body.len() / 2) as u8, dim)
    }

    #[test]
    fn symbols_roundtrip() {
        for cmd in [
            Command::On,
            Command::Off,
            Command::Dim(0),
            Command::Dim(7),
            Command::Dim(15),
        ] {
            for id in [0, 1, 0x155_5555, ID_MAX] {
                for unit in [0, 5, 15] {
                    for group in [false, true] {
                        let plain = frame(id, unit, group, cmd);
                        let with_extra = plain.with_extra(unit ^ 0b1001).ok();
                        for f in [Some(plain), with_extra].into_iter().flatten() {
                            let syms: Vec<_> = f.symbols().collect();
                            assert_eq!(syms.len(), f.symbols().len());
                            let (bits, len, dim) = symbols_to_bits(&syms);
                            assert_eq!(dim, f.is_dim());
                            assert_eq!(NexaFrame::from_bits(bits, len, dim), Ok(f));
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn dim_marker_only_in_dim_frames() {
        let marker_at = |f: NexaFrame| {
            let s: Vec<_> = f.symbols().collect();
            let i = 1 + 2 * NexaFrame::DIM_MARKER_INDEX as usize;
            (s[i], s[i + 1])
        };
        let on = frame(0, 0, false, Command::On);
        let off = frame(0, 0, false, Command::Off);
        let dim = frame(0, 0, false, Command::Dim(3));
        assert_eq!(marker_at(on), (Symbol::Long, Symbol::Short));
        assert_eq!(marker_at(off), (Symbol::Short, Symbol::Long));
        assert_eq!(marker_at(dim), (Symbol::Short, Symbol::Short));
    }

    #[test]
    fn known_waveform_prefix() {
        // id MSB = 1, next bit = 0.
        let f = frame(1 << 25, 0, false, Command::Off);
        let p: Vec<_> = f.pulses(T, 1).take(10).collect();
        assert_eq!(
            p,
            [
                Pulse::high(250),
                Pulse::low(2500), // sync
                Pulse::high(250),
                Pulse::low(1250), // 1: long..
                Pulse::high(250),
                Pulse::low(250), //    ..short
                Pulse::high(250),
                Pulse::low(250), // 0: short..
                Pulse::high(250),
                Pulse::low(1250), //    ..long
            ]
        );
    }

    #[test]
    fn every_pulse_is_t_high_then_symbol_low() {
        let f = frame(0x2AA_AAAA, 9, true, Command::Dim(5));
        let p: Vec<_> = f.pulses(T, 2).collect();
        let s: Vec<_> = f.symbols().chain(f.symbols()).collect();
        assert_eq!(p.len(), 2 * s.len());
        for (pair, sym) in p.chunks(2).zip(&s) {
            assert_eq!(pair[0], Pulse::high(T.short_us()));
            assert_eq!(pair[1], Pulse::low(sym.low_us(&T)));
        }
        assert_eq!(p.last(), Some(&Pulse::low(T.pause_us())));
    }

    #[test]
    fn exact_size_is_accurate_throughout() {
        for (cmd, repeats) in [(Command::On, 0), (Command::On, 1), (Command::Dim(1), 3)] {
            let f = frame(123, 4, false, cmd);
            let mut it = f.pulses(T, repeats);
            assert_eq!(it.len(), f.pulse_count(repeats));
            let mut n = it.len();
            while it.next().is_some() {
                n -= 1;
                assert_eq!(it.len(), n);
            }
            assert_eq!(n, 0);
            assert_eq!(it.next(), None);
        }
    }

    #[test]
    fn pulse_counts() {
        assert_eq!(frame(0, 0, false, Command::On).pulse_count(1), 132);
        assert_eq!(
            frame(0, 0, false, Command::Dim(0)).pulse_count(1),
            MAX_PULSES_PER_FRAME
        );
        assert_eq!(MAX_PULSES_PER_FRAME, 148);
        assert_eq!(
            frame(0, 0, false, Command::On).pulse_count(DEFAULT_REPEATS),
            660
        );
    }

    #[test]
    fn encode_into_matches_iterator() {
        let f = frame(0x123_4567, 2, false, Command::On);
        let mut buf = [0u16; 2 * 132];
        assert_eq!(f.encode_into(T, 2, &mut buf), Ok(264));
        let expected: Vec<u16> = f.pulses(T, 2).map(|p| p.duration_us as u16).collect();
        assert_eq!(&buf[..], &expected[..]);
    }

    #[test]
    fn encode_into_errors() {
        let f = frame(0, 0, false, Command::On);
        let mut small = [0u32; 131];
        assert_eq!(
            f.encode_into(T, 1, &mut small),
            Err(EncodeError::BufferTooSmall { needed: 132 })
        );
        let mut bytes = [0u8; 132];
        assert_eq!(
            f.encode_into(T, 1, &mut bytes),
            Err(EncodeError::DurationOverflow { duration_us: 2500 })
        );
    }

    #[test]
    fn custom_timing() {
        let t = Timing {
            t_us: 270,
            ..Timing::NEXA
        };
        let f = frame(0, 0, false, Command::On);
        let p: Vec<_> = f.pulses(t, 1).collect();
        assert_eq!(p[0], Pulse::high(270));
        assert_eq!(p[1], Pulse::low(2700));
        assert_eq!(p[131], Pulse::low(10_800));
    }
}
