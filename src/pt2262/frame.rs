//! Frames, tri-state symbols and the rc-switch "type B" layout.

use core::fmt;
use core::str::FromStr;

/// Number of tri-state symbols in a frame.
pub const TRITS: usize = 12;

/// One tri-state symbol: a pair of bits.
///
/// PT2262 address and data pins can be tied low, tied high or left open
/// (floating), which encodes as `00`, `11` and `01`. The pair `10` is not
/// a tri-state symbol; it occurs in binary (EV1527) codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Trit {
    /// `0`: bits `00`.
    Zero,
    /// `1`: bits `11`.
    One,
    /// `F` (floating): bits `01`. rtl_433 shows it as `Z`.
    Float,
}

impl Trit {
    /// The two bits of this symbol, first bit in bit 1.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Zero => 0b00,
            Self::One => 0b11,
            Self::Float => 0b01,
        }
    }

    /// The symbol for a pair of bits (first bit in bit 1), if it is one.
    pub const fn from_bits(bits: u8) -> Option<Self> {
        match bits & 0b11 {
            0b00 => Some(Self::Zero),
            0b11 => Some(Self::One),
            0b01 => Some(Self::Float),
            _ => None,
        }
    }

    /// `'0'`, `'1'` or `'F'`.
    pub const fn as_char(self) -> char {
        match self {
            Self::Zero => '0',
            Self::One => '1',
            Self::Float => 'F',
        }
    }

    /// Parses `'0'`, `'1'`, `'F'` or `'f'`.
    pub const fn from_char(c: char) -> Option<Self> {
        match c {
            '0' => Some(Self::Zero),
            '1' => Some(Self::One),
            'F' | 'f' => Some(Self::Float),
            _ => None,
        }
    }
}

/// Reasons a frame could not be constructed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FrameError {
    /// More than 24 bits.
    BitsOutOfRange,
    /// A character other than `0`, `1`, `F`, space or `_` in a tri-state
    /// string.
    InvalidSymbol,
    /// A tri-state string without exactly 12 symbols.
    WrongLength,
    /// A [`TypeB`] address or channel outside `1..=4`.
    TypeBOutOfRange,
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::BitsOutOfRange => "frame exceeds 24 bits",
            Self::InvalidSymbol => "tri-state symbols are 0, 1 and F",
            Self::WrongLength => "tri-state frames have 12 symbols",
            Self::TypeBOutOfRange => "type B address and channel are 1..=4",
        })
    }
}

impl core::error::Error for FrameError {}

/// A 24-bit PT2262 / EV1527 code word.
///
/// The bits are sent MSB first. PT2262-style remotes are best read as 12
/// tri-state symbols ([`trits`](Self::trits), [`from_tristate`](Self::from_tristate));
/// EV1527-style remotes send a 20-bit id and 4 data bits, available from
/// [`bits`](Self::bits).
///
/// `Display` shows the tri-state form when the code has one, otherwise the
/// bits in hex.
///
/// ```
/// use ook433::pt2262::Frame;
///
/// let frame: Frame = "0FFF FF0F FFF F".parse().unwrap();
/// assert_eq!(frame.bits(), 0x15_5155);
/// assert_eq!(frame.to_string(), "0FFFFF0FFFFF");
/// assert_eq!(Frame::from_bits(0x15_5156).unwrap().to_string(), "0x155156");
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Frame {
    bits: u32,
}

impl Frame {
    /// Bits per frame.
    pub const BITS: u8 = 24;
    /// Largest code word.
    pub const MAX: u32 = (1 << Self::BITS) - 1;

    /// A frame from its 24 bits.
    pub const fn from_bits(bits: u32) -> Result<Self, FrameError> {
        if bits > Self::MAX {
            return Err(FrameError::BitsOutOfRange);
        }
        Ok(Self { bits })
    }

    /// The 24 bits, first sent in bit 23.
    pub const fn bits(&self) -> u32 {
        self.bits
    }

    /// A frame from 12 tri-state symbols, first sent first.
    pub const fn from_trits(trits: [Trit; TRITS]) -> Self {
        let mut bits = 0;
        let mut i = 0;
        while i < TRITS {
            bits = (bits << 2) | trits[i].bits() as u32;
            i += 1;
        }
        Self { bits }
    }

    /// The 12 tri-state symbols, or `None` if a bit pair is `10` (a
    /// binary code, not a tri-state one).
    pub const fn trits(&self) -> Option<[Trit; TRITS]> {
        let mut out = [Trit::Zero; TRITS];
        let mut i = 0;
        while i < TRITS {
            let pair = (self.bits >> (2 * (TRITS - 1 - i))) as u8;
            match Trit::from_bits(pair) {
                Some(t) => out[i] = t,
                None => return None,
            }
            i += 1;
        }
        Some(out)
    }

    /// Parses 12 tri-state symbols (`0`, `1`, `F`), ignoring spaces and
    /// underscores, e.g. `"0FFF FF0F FFF F"`.
    pub fn from_tristate(s: &str) -> Result<Self, FrameError> {
        let mut trits = [Trit::Zero; TRITS];
        let mut n = 0;
        for c in s.chars().filter(|&c| c != ' ' && c != '_') {
            let t = Trit::from_char(c).ok_or(FrameError::InvalidSymbol)?;
            *trits.get_mut(n).ok_or(FrameError::WrongLength)? = t;
            n += 1;
        }
        if n != TRITS {
            return Err(FrameError::WrongLength);
        }
        Ok(Self::from_trits(trits))
    }
}

impl FromStr for Frame {
    type Err = FrameError;

    fn from_str(s: &str) -> Result<Self, FrameError> {
        Self::from_tristate(s)
    }
}

impl fmt::Display for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.trits() {
            Some(trits) => trits.iter().try_for_each(|t| write!(f, "{}", t.as_char())),
            None => write!(f, "{:#08x}", self.bits),
        }
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Frame {
    fn format(&self, f: defmt::Formatter<'_>) {
        match self.trits() {
            Some(t) => {
                let c = t.map(|t| t.as_char() as u8);
                // Tri-state characters are ASCII.
                let s = core::str::from_utf8(&c).unwrap_or("?");
                defmt::write!(f, "{=str}", s)
            }
            None => defmt::write!(f, "{=u32:#08x}", self.bits),
        }
    }
}

/// The rc-switch "type B" code layout: 4 addresses × 4 channels, as on
/// remotes and sockets with two 4-position switches or code wheels
/// (Intertechno and similar).
///
/// ```text
/// address   channel   fixed  command
/// 0 F F F   F F 0 F   F F F  F        address 1, channel 3, on
/// ```
///
/// The address and channel are each four symbols with a `0` in the
/// selected position and `F` elsewhere; the command is `F` for on and `0`
/// for off.
///
/// ```
/// use ook433::pt2262::{Frame, TypeB};
///
/// let on = TypeB::new(1, 3, true).unwrap();
/// assert_eq!(on.frame().to_string(), "0FFFFF0FFFFF");
/// assert_eq!(TypeB::from_frame(&"0FFFFFF0FFF0".parse().unwrap()), TypeB::new(1, 4, false).ok());
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TypeB {
    address: u8,
    channel: u8,
    on: bool,
}

impl TypeB {
    /// A type B command; `address` and `channel` are `1..=4`.
    pub const fn new(address: u8, channel: u8, on: bool) -> Result<Self, FrameError> {
        if address < 1 || address > 4 || channel < 1 || channel > 4 {
            return Err(FrameError::TypeBOutOfRange);
        }
        Ok(Self {
            address,
            channel,
            on,
        })
    }

    /// Address (house code), `1..=4`.
    pub const fn address(&self) -> u8 {
        self.address
    }

    /// Channel (unit), `1..=4`.
    pub const fn channel(&self) -> u8 {
        self.channel
    }

    /// `true` for on, `false` for off.
    pub const fn on(&self) -> bool {
        self.on
    }

    /// The frame that sends this command.
    pub const fn frame(&self) -> Frame {
        let mut trits = [Trit::Float; TRITS];
        trits[self.address as usize - 1] = Trit::Zero;
        trits[4 + self.channel as usize - 1] = Trit::Zero;
        trits[11] = if self.on { Trit::Float } else { Trit::Zero };
        Frame::from_trits(trits)
    }

    /// Reads a frame as a type B command, if it is one.
    pub const fn from_frame(frame: &Frame) -> Option<Self> {
        let Some(t) = frame.trits() else {
            return None;
        };
        let (Some(address), Some(channel)) = (one_hot(&t, 0), one_hot(&t, 4)) else {
            return None;
        };
        if !matches!((t[8], t[9], t[10]), (Trit::Float, Trit::Float, Trit::Float)) {
            return None;
        }
        let on = match t[11] {
            Trit::Float => true,
            Trit::Zero => false,
            Trit::One => return None,
        };
        Some(Self {
            address,
            channel,
            on,
        })
    }
}

/// The 1-based position of the single `0` among four symbols from `start`,
/// the others being `F`.
const fn one_hot(t: &[Trit; TRITS], start: usize) -> Option<u8> {
    let mut found = None;
    let mut i = 0;
    while i < 4 {
        match t[start + i] {
            Trit::Zero if found.is_none() => found = Some(i as u8 + 1),
            Trit::Float => {}
            _ => return None,
        }
        i += 1;
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    extern crate std;
    use std::string::ToString;

    #[test]
    fn trit_bits_roundtrip() {
        for t in [Trit::Zero, Trit::One, Trit::Float] {
            assert_eq!(Trit::from_bits(t.bits()), Some(t));
            assert_eq!(Trit::from_char(t.as_char()), Some(t));
        }
        assert_eq!(Trit::from_bits(0b10), None);
        assert_eq!(Trit::from_char('f'), Some(Trit::Float));
        assert_eq!(Trit::from_char('Z'), None);
    }

    #[test]
    fn bits_range() {
        assert!(Frame::from_bits(Frame::MAX).is_ok());
        assert_eq!(
            Frame::from_bits(Frame::MAX + 1),
            Err(FrameError::BitsOutOfRange)
        );
    }

    #[test]
    fn tristate_roundtrip() {
        for s in [
            "0FFFFF0FFFFF",
            "000000000000",
            "111111111111",
            "01F10F1F0F11",
        ] {
            let f = Frame::from_tristate(s).unwrap();
            assert_eq!(f.to_string(), s);
            assert_eq!(Frame::from_trits(f.trits().unwrap()), f);
        }
        assert_eq!(
            Frame::from_tristate("ffff ffff ffff").unwrap().bits(),
            0x55_5555
        );
    }

    #[test]
    fn tristate_parse_errors() {
        assert_eq!(Frame::from_tristate("0FFF"), Err(FrameError::WrongLength));
        assert_eq!(
            Frame::from_tristate("0FFFFF0FFFFF0"),
            Err(FrameError::WrongLength)
        );
        assert_eq!(
            Frame::from_tristate("0FFFFF0FFFFZ"),
            Err(FrameError::InvalidSymbol)
        );
        assert_eq!("".parse::<Frame>(), Err(FrameError::WrongLength));
    }

    #[test]
    fn binary_codes_have_no_trits() {
        // EV1527-style: a `10` pair in the last position.
        let f = Frame::from_bits(0xA5_5A52).unwrap();
        assert_eq!(f.trits(), None);
        assert_eq!(f.to_string(), "0xa55a52");
    }

    /// Codes recorded from a real remote (address I, channels 3 and 4).
    #[test]
    fn type_b_real_remote() {
        for (code, address, channel, on) in [
            ("0FFFFF0FFFFF", 1, 3, true),
            ("0FFFFF0FFFF0", 1, 3, false),
            ("0FFFFFF0FFFF", 1, 4, true),
            ("0FFFFFF0FFF0", 1, 4, false),
        ] {
            let frame: Frame = code.parse().unwrap();
            let b = TypeB::new(address, channel, on).unwrap();
            assert_eq!(b.frame(), frame, "{code}");
            assert_eq!(TypeB::from_frame(&frame), Some(b), "{code}");
            assert_eq!((b.address(), b.channel(), b.on()), (address, channel, on));
        }
        // The same remote sends this after each press: not a type B command.
        assert_eq!(TypeB::from_frame(&"0FFFFFFFFFF1".parse().unwrap()), None);
    }

    #[test]
    fn type_b_all_roundtrip() {
        for address in 1..=4 {
            for channel in 1..=4 {
                for on in [false, true] {
                    let b = TypeB::new(address, channel, on).unwrap();
                    assert_eq!(TypeB::from_frame(&b.frame()), Some(b));
                }
            }
        }
        for (a, c) in [(0, 1), (5, 1), (1, 0), (1, 5)] {
            assert_eq!(TypeB::new(a, c, true), Err(FrameError::TypeBOutOfRange));
        }
    }

    #[test]
    fn type_b_rejects_other_layouts() {
        for s in [
            "FFFFFF0FFFFF", // no address
            "00FFFF0FFFFF", // two addresses
            "0FFFFF0F0FFF", // fixed field not FFF
            "0FFFFF0FFFF1", // command 1
            "1FFFFF0FFFFF", // 1 in address
        ] {
            assert_eq!(TypeB::from_frame(&s.parse().unwrap()), None, "{s}");
        }
        assert_eq!(
            TypeB::from_frame(&Frame::from_bits(0xA5_5A52).unwrap()),
            None
        );
    }
}
