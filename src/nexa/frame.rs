//! Nexa frame data model and bit packing.

use core::fmt;

/// Largest valid transmitter id (26 bits).
pub const ID_MAX: u32 = (1 << 26) - 1;
/// Largest valid unit code (4 bits).
pub const UNIT_MAX: u8 = 0x0F;
/// Largest valid absolute dim level (4 bits).
pub const DIM_MAX: u8 = 0x0F;
/// Largest valid [`NexaFrame::extra`] value (4 bits).
pub const EXTRA_MAX: u8 = 0x0F;

const ID_SHIFT: u32 = 6;
const GROUP_BIT: u32 = 1 << 5;
const ON_BIT: u32 = 1 << 4;
const UNIT_MASK: u32 = UNIT_MAX as u32;

/// What a frame tells the receiver to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Command {
    /// Turn off.
    Off,
    /// Turn on (dimmers: restore last level).
    On,
    /// Set an absolute dim level, `0..=DIM_MAX`.
    Dim(u8),
}

/// Reasons a frame could not be constructed or unpacked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FrameError {
    /// Transmitter id does not fit in 26 bits.
    IdOutOfRange,
    /// Unit does not fit in 4 bits.
    UnitOutOfRange,
    /// Dim level does not fit in 4 bits.
    DimLevelOutOfRange,
    /// Extra bits do not fit in 4 bits.
    ExtraOutOfRange,
    /// Extra bits were given for a dim frame, whose trailing 4 bits are
    /// the dim level.
    ExtraOnDimFrame,
    /// A dim marker in a 32-bit frame (dim frames carry a level).
    DimMarkerWithoutLevel,
    /// Bit length is neither 32 nor 36.
    InvalidLength,
    /// Bits set above the given length.
    ExcessBits,
}

impl fmt::Display for FrameError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::IdOutOfRange => "transmitter id exceeds 26 bits",
            Self::UnitOutOfRange => "unit exceeds 4 bits",
            Self::DimLevelOutOfRange => "dim level exceeds 4 bits",
            Self::ExtraOutOfRange => "extra bits exceed 4 bits",
            Self::ExtraOnDimFrame => "dim frames cannot carry extra bits",
            Self::DimMarkerWithoutLevel => "dim marker in a 32-bit frame",
            Self::InvalidLength => "frame length must be 32 or 36 bits",
            Self::ExcessBits => "bits set beyond frame length",
        })
    }
}

impl core::error::Error for FrameError {}

/// A decoded/encodable Nexa frame.
///
/// Fields are validated on construction, so every `NexaFrame` can be
/// transmitted as-is.
///
/// Frames are 32 bits, or 36 when four more bits follow the unit: the dim
/// level of a [`Command::Dim`] frame, or device-specific [`extra`](Self::extra)
/// bits on an on/off frame (the Nexa LMST-606 door sensor sends these).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NexaFrame {
    id: u32,
    unit: u8,
    group: bool,
    command: Command,
    /// Trailing 4 bits of a 36-bit on/off frame.
    extra: Option<u8>,
}

impl NexaFrame {
    /// Frame length in bits for on/off commands.
    pub const BITS: u8 = 32;
    /// Frame length in bits for dim frames and frames with extra bits.
    pub const BITS_DIM: u8 = 36;
    /// Index (from the MSB, 0-based) of the on/off bit, which is replaced
    /// by the dim marker in dim frames.
    pub const DIM_MARKER_INDEX: u8 = 27;

    /// Builds a validated frame.
    pub const fn new(id: u32, unit: u8, group: bool, command: Command) -> Result<Self, FrameError> {
        if id > ID_MAX {
            return Err(FrameError::IdOutOfRange);
        }
        if unit > UNIT_MAX {
            return Err(FrameError::UnitOutOfRange);
        }
        if let Command::Dim(level) = command {
            if level > DIM_MAX {
                return Err(FrameError::DimLevelOutOfRange);
            }
        }
        Ok(Self {
            id,
            unit,
            group,
            command,
            extra: None,
        })
    }

    /// Returns this on/off frame with 4 extra trailing bits, making it 36
    /// bits long. Their meaning is device specific.
    pub const fn with_extra(mut self, extra: u8) -> Result<Self, FrameError> {
        if self.is_dim() {
            return Err(FrameError::ExtraOnDimFrame);
        }
        if extra > EXTRA_MAX {
            return Err(FrameError::ExtraOutOfRange);
        }
        self.extra = Some(extra);
        Ok(self)
    }

    /// The 4 extra trailing bits of a 36-bit on/off frame, if present.
    #[inline]
    pub const fn extra(&self) -> Option<u8> {
        self.extra
    }

    /// 26-bit transmitter id.
    #[inline]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// 4-bit unit code as sent on air.
    ///
    /// The mapping from remote buttons to unit codes is brand specific
    /// (some count from 0, some invert); this is the raw field.
    #[inline]
    pub const fn unit(&self) -> u8 {
        self.unit
    }

    /// Group flag: the command applies to every unit paired with [`id`](Self::id).
    #[inline]
    pub const fn group(&self) -> bool {
        self.group
    }

    /// The command.
    #[inline]
    pub const fn command(&self) -> Command {
        self.command
    }

    /// `true` if this frame carries the dim marker and a dim level.
    #[inline]
    pub const fn is_dim(&self) -> bool {
        matches!(self.command, Command::Dim(_))
    }

    /// Number of logical bits this frame occupies on air: 32 or 36.
    #[inline]
    pub const fn bit_len(&self) -> u8 {
        if self.is_dim() || self.extra.is_some() {
            Self::BITS_DIM
        } else {
            Self::BITS
        }
    }

    /// Packs the frame into its logical bits, right-aligned, MSB sent first.
    ///
    /// Returns `(bits, len)` with `len` = [`bit_len`](Self::bit_len). In dim
    /// frames ([`is_dim`](Self::is_dim)) the on/off bit position (index
    /// [`DIM_MARKER_INDEX`](Self::DIM_MARKER_INDEX)) is transmitted as the
    /// dim marker instead; it is `0` in the returned value.
    pub const fn to_bits(&self) -> (u64, u8) {
        let mut word = (self.id << ID_SHIFT) | self.unit as u32;
        if self.group {
            word |= GROUP_BIT;
        }
        if matches!(self.command, Command::On) {
            word |= ON_BIT;
        }
        let tail = match (self.command, self.extra) {
            (Command::Dim(level), _) => Some(level),
            (_, extra) => extra,
        };
        match tail {
            Some(t) => (((word as u64) << 4) | t as u64, Self::BITS_DIM),
            None => (word as u64, Self::BITS),
        }
    }

    /// Unpacks logical bits as produced by [`to_bits`](Self::to_bits).
    ///
    /// `len` is 32 or 36. `dim_marker` says whether the on/off position
    /// carried the dim marker on air: then the frame must be 36 bits, the
    /// trailing 4 bits are the dim level and the on/off bit is ignored.
    /// Otherwise the trailing 4 bits of a 36-bit frame are
    /// [`extra`](Self::extra).
    pub const fn from_bits(bits: u64, len: u8, dim_marker: bool) -> Result<Self, FrameError> {
        if len != Self::BITS && len != Self::BITS_DIM {
            return Err(FrameError::InvalidLength);
        }
        if bits >> len != 0 {
            return Err(FrameError::ExcessBits);
        }
        let (word, tail) = if len == Self::BITS_DIM {
            ((bits >> 4) as u32, Some((bits & 0x0F) as u8))
        } else {
            (bits as u32, None)
        };
        let (command, extra) = match (dim_marker, tail) {
            (true, Some(level)) => (Command::Dim(level), None),
            (true, None) => return Err(FrameError::DimMarkerWithoutLevel),
            (false, extra) => {
                let cmd = if word & ON_BIT != 0 {
                    Command::On
                } else {
                    Command::Off
                };
                (cmd, extra)
            }
        };
        Ok(Self {
            id: word >> ID_SHIFT,
            unit: (word & UNIT_MASK) as u8,
            group: word & GROUP_BIT != 0,
            command,
            extra,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_out_of_range() {
        assert_eq!(
            NexaFrame::new(ID_MAX + 1, 0, false, Command::On),
            Err(FrameError::IdOutOfRange)
        );
        assert_eq!(
            NexaFrame::new(0, UNIT_MAX + 1, false, Command::On),
            Err(FrameError::UnitOutOfRange)
        );
        assert_eq!(
            NexaFrame::new(0, 0, false, Command::Dim(DIM_MAX + 1)),
            Err(FrameError::DimLevelOutOfRange)
        );
        assert!(NexaFrame::new(ID_MAX, UNIT_MAX, true, Command::Dim(DIM_MAX)).is_ok());
    }

    #[test]
    fn known_layout_on() {
        // id = all ones, group = 0, on = 1, unit = 0b1010
        let f = NexaFrame::new(ID_MAX, 0b1010, false, Command::On).unwrap();
        assert_eq!(f.to_bits(), (0xFFFF_FFDA, 32));
    }

    #[test]
    fn known_layout_fields() {
        let f = NexaFrame::new(0x123_4567, 3, true, Command::Off).unwrap();
        let (bits, len) = f.to_bits();
        assert_eq!(len, 32);
        assert_eq!(bits >> 6, 0x123_4567);
        assert_eq!(bits & GROUP_BIT as u64, GROUP_BIT as u64);
        assert_eq!(bits & ON_BIT as u64, 0);
        assert_eq!(bits & 0xF, 3);
    }

    #[test]
    fn known_layout_dim() {
        let f = NexaFrame::new(1, 2, false, Command::Dim(9)).unwrap();
        // word = (1 << 6) | 2 = 0x42, then << 4 | 9
        assert_eq!(f.to_bits(), (0x429, 36));
        assert!(f.is_dim());
        assert_eq!(f.bit_len(), 36);
    }

    #[test]
    fn dim_marker_index_is_on_bit() {
        // MSB index 27 of a 32-bit word is bit 4 from the LSB.
        assert_eq!(1u32 << (31 - NexaFrame::DIM_MARKER_INDEX as u32), ON_BIT);
    }

    #[test]
    fn from_bits_ignores_on_bit_in_dim_frames() {
        let with = NexaFrame::from_bits(0x429 | (ON_BIT as u64) << 4, 36, true).unwrap();
        let without = NexaFrame::from_bits(0x429, 36, true).unwrap();
        assert_eq!(with, without);
    }

    #[test]
    fn from_bits_errors() {
        assert_eq!(
            NexaFrame::from_bits(0, 33, false),
            Err(FrameError::InvalidLength)
        );
        assert_eq!(
            NexaFrame::from_bits(1 << 32, 32, false),
            Err(FrameError::ExcessBits)
        );
        assert_eq!(
            NexaFrame::from_bits(1 << 36, 36, false),
            Err(FrameError::ExcessBits)
        );
    }

    #[test]
    fn extra_bits() {
        let f = NexaFrame::new(1, 2, false, Command::On)
            .unwrap()
            .with_extra(0b1010)
            .unwrap();
        assert_eq!(f.extra(), Some(0b1010));
        assert_eq!(f.bit_len(), 36);
        assert!(!f.is_dim());
        // word = (1 << 6) | ON | 2 = 0x52, then << 4 | 0xA
        assert_eq!(f.to_bits(), (0x52A, 36));
        assert_eq!(NexaFrame::from_bits(0x52A, 36, false), Ok(f));
        // The same bits with a dim marker are a dim frame.
        let dim = NexaFrame::from_bits(0x52A, 36, true).unwrap();
        assert_eq!(dim.command(), Command::Dim(0xA));
        assert_eq!(dim.extra(), None);
    }

    #[test]
    fn extra_errors() {
        let on = NexaFrame::new(0, 0, false, Command::On).unwrap();
        assert_eq!(
            on.with_extra(EXTRA_MAX + 1),
            Err(FrameError::ExtraOutOfRange)
        );
        let dim = NexaFrame::new(0, 0, false, Command::Dim(1)).unwrap();
        assert_eq!(dim.with_extra(0), Err(FrameError::ExtraOnDimFrame));
        assert_eq!(
            NexaFrame::from_bits(0, 32, true),
            Err(FrameError::DimMarkerWithoutLevel)
        );
    }

    #[test]
    fn roundtrip_exhaustive_small_fields() {
        let ids = [0, 1, 0x155_5555, 0x2AA_AAAA, ID_MAX];
        let cmds = (0..=DIM_MAX)
            .map(Command::Dim)
            .chain([Command::On, Command::Off]);
        for cmd in cmds {
            for &id in &ids {
                for unit in 0..=UNIT_MAX {
                    for group in [false, true] {
                        let f = NexaFrame::new(id, unit, group, cmd).unwrap();
                        let (bits, len) = f.to_bits();
                        assert_eq!(NexaFrame::from_bits(bits, len, f.is_dim()), Ok(f));
                        if let Ok(x) = f.with_extra(unit ^ 0b0101) {
                            let (bits, len) = x.to_bits();
                            assert_eq!(NexaFrame::from_bits(bits, len, false), Ok(x));
                        }
                    }
                }
            }
        }
    }
}
