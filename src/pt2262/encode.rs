//! Frame → pulse encoding.

use super::Frame;
use crate::Pulse;
pub use crate::arctech::EncodeError;

/// Base period rc-switch uses by default ("protocol 1"). Real remotes vary
/// widely (the PT2262 clock is set by a resistor): measure yours, e.g.
/// with [`Decoder::last_t_us`](super::Decoder::last_t_us).
pub const DEFAULT_T_US: u16 = 350;

/// Copies sent per button press by default. Remotes repeat for as long as
/// a button is held; PT2272 receivers need several consecutive copies.
pub const DEFAULT_REPEATS: u8 = 10;

/// Long pulse or gap, in multiples of `T`.
pub const LONG: u8 = 3;
/// Sync gap, in multiples of `T`.
pub const SYNC: u8 = 31;

/// Pulses in one copy: 24 bits and the sync, each a high and a low.
pub const PULSES_PER_FRAME: usize = 2 * (Frame::BITS as usize + 1);

impl Frame {
    /// Lazily encodes `repeats` copies of this frame with base period
    /// `t_us`, as alternating high/low pulses starting with high.
    ///
    /// Each copy is the 24 bits followed by the sync, so every copy, the
    /// last one included, ends with the sync gap. `repeats == 0` yields
    /// nothing.
    pub const fn pulses(&self, t_us: u16, repeats: u8) -> Encoder {
        Encoder {
            bits: self.bits(),
            t_us: t_us as u32,
            repeats_left: repeats,
            k: 0,
            low_phase: false,
        }
    }

    /// Total pulses produced by [`pulses`](Self::pulses) with `repeats`.
    pub const fn pulse_count(repeats: u8) -> usize {
        PULSES_PER_FRAME * repeats as usize
    }

    /// Writes the waveform's durations (µs, alternating high/low, starting
    /// with high) into `buf`, e.g. for DMA, RMT or PWM-sequence
    /// peripherals.
    ///
    /// Returns the number of durations written. On error `buf` may be
    /// partially written.
    pub fn encode_into<D: TryFrom<u32>>(
        &self,
        t_us: u16,
        repeats: u8,
        buf: &mut [D],
    ) -> Result<usize, EncodeError> {
        let needed = Self::pulse_count(repeats);
        if buf.len() < needed {
            return Err(EncodeError::BufferTooSmall { needed });
        }
        for (slot, pulse) in buf.iter_mut().zip(self.pulses(t_us, repeats)) {
            *slot = D::try_from(pulse.duration_us).map_err(|_| EncodeError::DurationOverflow {
                duration_us: pulse.duration_us,
            })?;
        }
        Ok(needed)
    }
}

/// Pulse iterator returned by [`Frame::pulses`].
#[derive(Debug, Clone)]
pub struct Encoder {
    bits: u32,
    t_us: u32,
    /// Copies not yet finished, including the current one.
    repeats_left: u8,
    /// Symbol index within the current copy: 0..24 bits, 24 = sync.
    k: usize,
    /// `true` once the current symbol's high pulse has been emitted.
    low_phase: bool,
}

impl Encoder {
    /// (high, low) of symbol `k`, in multiples of `T`.
    const fn symbol(&self, k: usize) -> (u32, u32) {
        if k == Frame::BITS as usize {
            return (1, SYNC as u32);
        }
        let bit = (self.bits >> (Frame::BITS as usize - 1 - k)) & 1;
        if bit == 1 {
            (LONG as u32, 1)
        } else {
            (1, LONG as u32)
        }
    }
}

impl Iterator for Encoder {
    type Item = Pulse;

    fn next(&mut self) -> Option<Pulse> {
        if self.repeats_left == 0 {
            return None;
        }
        let (high, low) = self.symbol(self.k);
        if !self.low_phase {
            self.low_phase = true;
            return Some(Pulse::high(high * self.t_us));
        }
        self.low_phase = false;
        self.k += 1;
        if self.k == Frame::BITS as usize + 1 {
            self.k = 0;
            self.repeats_left -= 1;
        }
        Some(Pulse::low(low * self.t_us))
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = if self.repeats_left == 0 {
            0
        } else {
            (self.repeats_left as usize - 1) * PULSES_PER_FRAME
                + 2 * (Frame::BITS as usize + 1 - self.k)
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

    extern crate std;
    use std::vec::Vec;

    #[test]
    fn waveform_layout() {
        let f: Frame = "01F0 0000 0000".parse().unwrap();
        let p: Vec<_> = f.pulses(100, 1).collect();
        assert_eq!(p.len(), PULSES_PER_FRAME);
        // 0 = T high, 3T low; 1 = 3T high, T low. `0`, `1`, `F` = 00, 11, 01.
        let expect = [
            (100, 300), // 0
            (100, 300),
            (300, 100), // 1
            (300, 100),
            (100, 300), // F
            (300, 100),
        ];
        for (i, &(h, l)) in expect.iter().enumerate() {
            assert_eq!(p[2 * i], Pulse::high(h), "high {i}");
            assert_eq!(p[2 * i + 1], Pulse::low(l), "low {i}");
        }
        assert_eq!(p[48], Pulse::high(100));
        assert_eq!(p[49], Pulse::low(3100));
    }

    #[test]
    fn repeats_and_size_hint() {
        let f = Frame::from_bits(0xA5_5A5A).unwrap();
        let mut it = f.pulses(DEFAULT_T_US, 3);
        assert_eq!(it.len(), Frame::pulse_count(3));
        let mut n = 0;
        while let Some(p) = it.next() {
            n += 1;
            assert_eq!(p.level, n % 2 == 1);
            assert_eq!(it.len(), Frame::pulse_count(3) - n);
        }
        assert_eq!(n, 150);
        assert_eq!(it.next(), None);
        assert_eq!(f.pulses(350, 0).count(), 0);

        let one: Vec<_> = f.pulses(350, 1).collect();
        let three: Vec<_> = f.pulses(350, 3).collect();
        assert_eq!(three, [one.clone(), one.clone(), one].concat());
    }

    #[test]
    fn encode_into_matches_pulses_and_errors() {
        let f = Frame::from_bits(0x12_3456).unwrap();
        let mut buf = [0u16; 100];
        assert_eq!(f.encode_into(434, 2, &mut buf), Ok(100));
        let want: Vec<u16> = f.pulses(434, 2).map(|p| p.duration_us as u16).collect();
        assert_eq!(buf[..], want[..]);
        assert_eq!(
            f.encode_into(434, 3, &mut buf),
            Err(EncodeError::BufferTooSmall { needed: 150 })
        );
        let mut small = [0u8; 50];
        assert_eq!(
            f.encode_into(434, 1, &mut small),
            Err(EncodeError::DurationOverflow { duration_us: 434 })
        );
    }
}
