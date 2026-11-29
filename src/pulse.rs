//! Protocol-independent representation of an OOK waveform.

/// A single line level held for a duration.
///
/// An OOK transmission is a sequence of alternating high/low pulses.
/// Encoders produce them, and decoders consume them (typically measured
/// between GPIO edges).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pulse {
    /// `true` = carrier on (high), `false` = carrier off (low).
    pub level: bool,
    /// Duration in microseconds.
    pub duration_us: u32,
}

impl Pulse {
    /// A high (carrier on) pulse.
    #[inline]
    pub const fn high(duration_us: u32) -> Self {
        Self {
            level: true,
            duration_us,
        }
    }

    /// A low (carrier off) pulse.
    #[inline]
    pub const fn low(duration_us: u32) -> Self {
        Self {
            level: false,
            duration_us,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constructors() {
        assert_eq!(
            Pulse::high(250),
            Pulse {
                level: true,
                duration_us: 250
            }
        );
        assert_eq!(
            Pulse::low(10),
            Pulse {
                level: false,
                duration_us: 10
            }
        );
    }
}
