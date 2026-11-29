//! Symbol timing and tolerance helpers.

/// Timing parameters for protocols where every symbol is a high pulse of one
/// base period `T` followed by a low pulse of some multiple of `T`.
///
/// All ratios are multiples of [`t_us`](Self::t_us).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// Base period `T` in microseconds.
    pub t_us: u16,
    /// Low time of a "long" physical bit, in multiples of `T`.
    pub long: u8,
    /// Low time of the sync symbol, in multiples of `T`.
    pub sync: u8,
    /// Low time of the inter-frame pause, in multiples of `T`.
    pub pause: u8,
    /// Accepted deviation when classifying received durations, in percent.
    pub tolerance_pct: u8,
}

impl Timing {
    /// Typical arctech timing: `T` = 250 µs, long = 5T, sync = 10T, pause = 40T,
    /// with ±30 % receive tolerance (the widest that keeps long
    /// and sync windows disjoint).
    pub const ARCTECH: Self = Self {
        t_us: 250,
        long: 5,
        sync: 10,
        pause: 40,
        tolerance_pct: 30,
    };

    /// `multiple × T` in microseconds.
    #[inline]
    pub const fn us(&self, multiple: u8) -> u32 {
        self.t_us as u32 * multiple as u32
    }

    /// Duration of the short (1T) period.
    #[inline]
    pub const fn short_us(&self) -> u32 {
        self.us(1)
    }

    /// Duration of the long physical-bit low period.
    #[inline]
    pub const fn long_us(&self) -> u32 {
        self.us(self.long)
    }

    /// Duration of the sync low period.
    #[inline]
    pub const fn sync_us(&self) -> u32 {
        self.us(self.sync)
    }

    /// Duration of the inter-frame pause low period.
    #[inline]
    pub const fn pause_us(&self) -> u32 {
        self.us(self.pause)
    }

    /// Returns `true` if `duration_us` lies within
    /// `multiple × T ± tolerance_pct %`.
    #[inline]
    pub const fn matches(&self, duration_us: u32, multiple: u8) -> bool {
        within(duration_us, self.us(multiple), self.tolerance_pct)
    }

    /// Returns `true` if `duration_us` is at least the pause duration minus
    /// tolerance. Pauses have no meaningful upper bound (the line simply
    /// stays idle).
    #[inline]
    pub const fn is_pause(&self, duration_us: u32) -> bool {
        let nominal = self.pause_us() as u64;
        let min = nominal - nominal * self.tolerance_pct as u64 / 100;
        duration_us as u64 >= min
    }
}

impl Default for Timing {
    fn default() -> Self {
        Self::ARCTECH
    }
}

/// `true` if `value` is within `nominal ± pct %` (inclusive).
#[inline]
pub const fn within(value: u32, nominal: u32, pct: u8) -> bool {
    // Use u64 so large durations cannot overflow.
    let nominal = nominal as u64;
    let delta = nominal * pct as u64 / 100;
    let value = value as u64;
    value + delta >= nominal && value <= nominal + delta
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arctech_durations() {
        let t = Timing::ARCTECH;
        assert_eq!(t.short_us(), 250);
        assert_eq!(t.long_us(), 1250);
        assert_eq!(t.sync_us(), 2500);
        assert_eq!(t.pause_us(), 10_000);
    }

    #[test]
    fn within_bounds_inclusive() {
        assert!(within(100, 100, 0));
        assert!(!within(101, 100, 0));
        assert!(within(65, 100, 35));
        assert!(within(135, 100, 35));
        assert!(!within(64, 100, 35));
        assert!(!within(136, 100, 35));
    }

    #[test]
    fn within_no_overflow() {
        assert!(!within(u32::MAX, 1000, 100));
        assert!(within(u32::MAX, u32::MAX, 0));
    }

    #[test]
    fn classification_is_unambiguous_at_default_tolerance() {
        let t = Timing::ARCTECH;
        // A short low must never also look like a long or a sync, etc.
        for d in 0..20_000u32 {
            let hits = [t.matches(d, 1), t.matches(d, t.long), t.matches(d, t.sync)]
                .iter()
                .filter(|&&b| b)
                .count();
            assert!(hits <= 1, "{d} µs matches more than one symbol");
        }
    }

    #[test]
    fn pause_detection() {
        let t = Timing::ARCTECH;
        assert!(t.is_pause(10_000));
        assert!(t.is_pause(7_000));
        assert!(!t.is_pause(6_999));
        assert!(t.is_pause(u32::MAX));
        // A sync gap must not be mistaken for a pause.
        assert!(!t.is_pause(t.sync_us() * 135 / 100));
    }
}
