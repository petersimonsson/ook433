//! On-air symbols and the logical-bit ↔ physical-bit mapping.

use super::NexaFrame;
use crate::Timing;

/// One on-air symbol: a high pulse of `T` followed by a low pulse whose
/// length identifies the symbol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Symbol {
    /// Physical bit with a short (1T) low.
    Short,
    /// Physical bit with a long low ([`Timing::long`]).
    Long,
    /// Frame start ([`Timing::sync`]).
    Sync,
    /// Frame end / inter-frame gap ([`Timing::pause`]).
    Pause,
}

impl Symbol {
    /// Low duration of this symbol in multiples of `T`.
    #[inline]
    pub const fn low_multiple(self, timing: &Timing) -> u8 {
        match self {
            Self::Short => 1,
            Self::Long => timing.long,
            Self::Sync => timing.sync,
            Self::Pause => timing.pause,
        }
    }

    /// Low duration of this symbol in microseconds.
    #[inline]
    pub const fn low_us(self, timing: &Timing) -> u32 {
        timing.us(self.low_multiple(timing))
    }

    /// Classifies a received low duration, within the timing's tolerance.
    ///
    /// Returns `None` for durations that match no symbol.
    pub const fn classify_low(duration_us: u32, timing: &Timing) -> Option<Self> {
        if timing.matches(duration_us, 1) {
            Some(Self::Short)
        } else if timing.matches(duration_us, timing.long) {
            Some(Self::Long)
        } else if timing.matches(duration_us, timing.sync) {
            Some(Self::Sync)
        } else if timing.is_pause(duration_us) {
            Some(Self::Pause)
        } else {
            None
        }
    }
}

/// Inverse of [`logical_bit`]: the logical bit of a physical pair, or
/// `None` for pairs that are not a valid bit (including the dim marker).
#[inline]
pub(crate) const fn pair_to_bit(first: Symbol, second: Symbol) -> Option<bool> {
    match (first, second) {
        (Symbol::Long, Symbol::Short) => Some(true),
        (Symbol::Short, Symbol::Long) => Some(false),
        _ => None,
    }
}

/// Physical encoding of a logical bit.
///
/// Logical `1` = long, short; logical `0` = short, long (the convention of
/// the HomeEasy/NexaCtrl reference implementations).
///
/// This is the single place that defines bit polarity; it must be verified
/// against real captures.
#[inline]
pub(crate) const fn logical_bit(bit: bool) -> [Symbol; 2] {
    if bit {
        [Symbol::Long, Symbol::Short]
    } else {
        [Symbol::Short, Symbol::Long]
    }
}

/// The physical pair that replaces the on/off bit in dim frames, as sent by
/// the encoder (matches the NewRemoteSwitch reference transmitter).
pub(crate) const DIM_MARKER: [Symbol; 2] = [Symbol::Short, Symbol::Short];

/// Alternative dim marker accepted by the decoder. rtl_433's KlikAanKlikUit
/// decoder expects this form; no real device is known to send it, but
/// accepting it costs nothing since the pair is otherwise invalid.
pub(crate) const DIM_MARKER_ALT: [Symbol; 2] = [Symbol::Long, Symbol::Long];

/// Number of symbols in one frame of `len` logical bits: sync + 2 per bit
/// + pause.
#[inline]
pub(crate) const fn symbols_per_frame(len: u8) -> usize {
    2 * len as usize + 2
}

/// Symbol `k` (0-based) of a frame given its packed bits and whether it is
/// a dim frame.
#[inline]
pub(crate) const fn symbol_at(bits: u64, len: u8, dim: bool, k: usize) -> Symbol {
    let last = symbols_per_frame(len) - 1;
    if k == 0 {
        return Symbol::Sync;
    }
    if k >= last {
        return Symbol::Pause;
    }
    let p = k - 1;
    let i = p / 2;
    let pair = if dim && i == NexaFrame::DIM_MARKER_INDEX as usize {
        DIM_MARKER
    } else {
        logical_bit((bits >> (len as usize - 1 - i)) & 1 == 1)
    };
    pair[p % 2]
}

/// Iterator over the symbols of a single frame. See [`NexaFrame::symbols`].
#[derive(Debug, Clone)]
pub struct Symbols {
    bits: u64,
    len: u8,
    dim: bool,
    k: usize,
}

impl Symbols {
    pub(crate) const fn new(frame: &NexaFrame) -> Self {
        let (bits, len) = frame.to_bits();
        Self {
            bits,
            len,
            dim: frame.is_dim(),
            k: 0,
        }
    }
}

impl Iterator for Symbols {
    type Item = Symbol;

    fn next(&mut self) -> Option<Symbol> {
        if self.k >= symbols_per_frame(self.len) {
            return None;
        }
        let s = symbol_at(self.bits, self.len, self.dim, self.k);
        self.k += 1;
        Some(s)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = symbols_per_frame(self.len) - self.k;
        (n, Some(n))
    }
}

impl ExactSizeIterator for Symbols {}
impl core::iter::FusedIterator for Symbols {}
