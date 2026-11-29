//! Streaming pulse → frame decoding.

use super::NexaFrame;
use super::symbol::{DIM_MARKER, DIM_MARKER_ALT, Symbol, pair_to_bit};
use crate::timing::within;
use crate::{Pulse, Timing};

/// Clock offset accepted when acquiring a sync with calibration enabled, in
/// percent of the nominal `T`.
pub const CALIBRATION_RANGE_PCT: u8 = 50;

/// A frame being received.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Partial {
    bits: u64,
    /// Logical bits collected so far.
    count: u8,
    /// First half of the current logical bit, if received.
    half: Option<Symbol>,
    /// A dim marker was seen at [`NexaFrame::DIM_MARKER_INDEX`].
    dim: bool,
    /// Total duration of all symbols so far (sync included), for
    /// estimating `T`.
    acc_us: u32,
    /// Total length of those symbols in multiples of `T`.
    acc_mult: u16,
}

impl Partial {
    const fn start(period_us: u32, mult: u16) -> Self {
        Self {
            bits: 0,
            count: 0,
            half: None,
            dim: false,
            acc_us: period_us,
            acc_mult: mult,
        }
    }

    /// Running estimate of the transmitter's `T`.
    const fn t_est(&self) -> u16 {
        let t = self.acc_us / self.acc_mult as u32;
        if t > u16::MAX as u32 {
            u16::MAX
        } else {
            t as u16
        }
    }

    /// Adds a physical bit. Returns `None` if the frame became invalid.
    fn push(mut self, s: Symbol, period_us: u32, mult: u16) -> Option<Self> {
        self.acc_us = self.acc_us.saturating_add(period_us);
        self.acc_mult = self.acc_mult.saturating_add(mult);
        let Some(first) = self.half.take() else {
            self.half = Some(s);
            return Some(self);
        };
        if self.count >= NexaFrame::BITS_DIM {
            return None;
        }
        let bit = match pair_to_bit(first, s) {
            Some(bit) => bit,
            None if (matches!([first, s], DIM_MARKER | DIM_MARKER_ALT))
                && self.count == NexaFrame::DIM_MARKER_INDEX =>
            {
                self.dim = true;
                false
            }
            None => return None,
        };
        self.bits = (self.bits << 1) | bit as u64;
        self.count += 1;
        Some(self)
    }

    /// Completes the frame at a pause.
    const fn finish(&self) -> Option<NexaFrame> {
        match (self.half, self.count, self.dim) {
            (None, NexaFrame::BITS, false) | (None, NexaFrame::BITS_DIM, _) => {
                match NexaFrame::from_bits(self.bits, self.count, self.dim) {
                    Ok(f) => Some(f),
                    Err(_) => None,
                }
            }
            _ => None,
        }
    }
}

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
/// Every repeat of a transmission is returned; wrap the decoder in a
/// [`RepeatFilter`](super::RepeatFilter) to get one frame per button press.
///
/// # Calibration
///
/// By default every duration is matched against the fixed [`Timing`]
/// windows. With [`with_calibration`](Self::with_calibration) the decoder
/// instead accepts a sync from any transmitter whose `T` is within
/// [`CALIBRATION_RANGE_PCT`] of nominal, estimates that `T` from the sync,
/// keeps refining the estimate with every symbol of the frame, and
/// classifies against it. This tolerates remotes with off-nominal clocks,
/// at the cost of less headroom for per-pulse jitter (the first estimate
/// comes from a single symbol).
///
/// # Latency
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
    calibrate: bool,
    state: Option<Partial>,
    /// Duration of the preceding high, consumed by the next low.
    last_high: Option<u32>,
}

impl Decoder {
    /// Creates a decoder that classifies durations with `timing`, without
    /// calibration.
    pub const fn new(timing: Timing) -> Self {
        Self {
            timing,
            calibrate: false,
            state: None,
            last_high: None,
        }
    }

    /// Enables or disables per-frame clock calibration (see
    /// [Calibration](Self#calibration)).
    pub const fn with_calibration(mut self, enabled: bool) -> Self {
        self.calibrate = enabled;
        self
    }

    /// The nominal timing.
    pub const fn timing(&self) -> &Timing {
        &self.timing
    }

    /// Whether calibration is enabled.
    pub const fn is_calibrating(&self) -> bool {
        self.calibrate
    }

    /// The `T` the current frame is being classified against: the running
    /// estimate with calibration, the nominal `T` without. `None` when no
    /// frame is in progress.
    pub const fn active_t_us(&self) -> Option<u16> {
        match &self.state {
            Some(p) => Some(self.active(p).t_us),
            None => None,
        }
    }

    /// Discards any partially received frame.
    pub fn reset(&mut self) {
        self.state = None;
        self.last_high = None;
    }

    /// `true` while a frame is being received (a sync has been seen).
    pub const fn in_frame(&self) -> bool {
        self.state.is_some()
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
            self.last_high = Some(duration_us);
            if let Some(p) = &self.state {
                if !self.active(p).matches(duration_us, 1) {
                    self.state = None;
                }
            }
            return None;
        }

        // A symbol is a high followed by a low; a low without a preceding
        // high (two lows in a row) cannot be one.
        let Some(high) = self.last_high.take() else {
            self.state = None;
            return None;
        };

        if let Some(p) = self.state {
            let t = self.active(&p);
            let symbol = if t.matches(high, 1) {
                Symbol::classify_low(duration_us, &t)
            } else {
                None
            };
            match symbol {
                Some(Symbol::Pause) => {
                    self.state = None;
                    return p.finish();
                }
                Some(s @ (Symbol::Short | Symbol::Long)) => {
                    let mult = 1 + s.low_multiple(&t) as u16;
                    self.state = p.push(s, high.saturating_add(duration_us), mult);
                    return None;
                }
                // A sync (re)starts a frame; anything else may still be one
                // under nominal timing, so fall through to acquisition.
                Some(Symbol::Sync) | None => {}
            }
        }

        self.state = self.acquire(high, duration_us);
        None
    }

    /// Timing to classify the symbols of `p` with.
    const fn active(&self, p: &Partial) -> Timing {
        if self.calibrate {
            Timing {
                t_us: p.t_est(),
                ..self.timing
            }
        } else {
            self.timing
        }
    }

    /// Tries to start a frame from a high/low pair that may be a sync.
    fn acquire(&self, high: u32, low: u32) -> Option<Partial> {
        let nominal = self.timing;
        let period = high.saturating_add(low);
        let mult = 1 + nominal.sync as u16;
        let t = if self.calibrate {
            let t_est = period / mult as u32;
            if !within(t_est, nominal.t_us as u32, CALIBRATION_RANGE_PCT) {
                return None;
            }
            Timing {
                t_us: u16::try_from(t_est).ok()?,
                ..nominal
            }
        } else {
            nominal
        };
        (t.matches(high, 1) && t.matches(low, t.sync)).then(|| Partial::start(period, mult))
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

    /// Decodes with and without calibration; both must agree on nominal
    /// input.
    fn decode_all(pulses: impl IntoIterator<Item = Pulse>) -> Vec<NexaFrame> {
        let pulses: Vec<_> = pulses.into_iter().collect();
        let fixed: Vec<_> = Decoder::new(T).decode(pulses.iter().copied()).collect();
        let calibrated: Vec<_> = Decoder::new(T)
            .with_calibration(true)
            .decode(pulses)
            .collect();
        assert_eq!(fixed, calibrated, "calibration changed the result");
        fixed
    }

    fn decode_with(timing: Timing, calibrate: bool, f: &NexaFrame, tx: Timing) -> Vec<NexaFrame> {
        Decoder::new(timing)
            .with_calibration(calibrate)
            .decode(f.pulses(tx, 2))
            .collect()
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
            if let Ok(x) = f.with_extra(0b0110) {
                assert_eq!(decode_all(x.pulses(T, 1)), [x]);
            }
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
    fn decodes_36_bits_without_dim_marker_as_extra() {
        // Real devices (Nexa LMST-606) send 36-bit on/off frames.
        let dim = frame(0, 0, false, Command::Dim(1));
        let mut l = lows(&dim);
        let i = 1 + 2 * NexaFrame::DIM_MARKER_INDEX as usize;
        l[i] = 1250; // marker → logical 1 (on)
        let expected = frame(0, 0, false, Command::On).with_extra(1).unwrap();
        assert_eq!(decode_all(from_lows(&l)), [expected]);
        // And the encoder produces exactly that waveform.
        assert_eq!(from_lows(&l), expected.pulses(T, 1).collect::<Vec<_>>());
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

    #[test]
    fn calibration_accepts_off_nominal_clocks() {
        let f = frame(0x2AA_AAAA, 6, true, Command::Dim(4));
        for t_us in [130, 170, 330, 370] {
            let tx = Timing { t_us, ..T };
            assert!(decode_with(T, false, &f, tx).is_empty(), "fixed T={t_us}");
            assert_eq!(decode_with(T, true, &f, tx), [f, f], "calibrated T={t_us}");
        }
    }

    #[test]
    fn calibration_range_is_bounded() {
        let f = frame(1, 1, false, Command::On);
        for t_us in [100, 400] {
            let tx = Timing { t_us, ..T };
            assert!(decode_with(T, true, &f, tx).is_empty(), "T={t_us}");
        }
    }

    #[test]
    fn active_t_tracks_transmitter() {
        let tx = Timing { t_us: 310, ..T };
        let f = frame(77, 1, false, Command::Off);
        let mut cal = Decoder::new(T).with_calibration(true);
        assert_eq!(cal.active_t_us(), None);
        for p in f.pulses(tx, 1).take(20) {
            cal.feed_pulse(p);
        }
        assert_eq!(cal.active_t_us(), Some(310));
    }

    #[test]
    fn estimate_refines_after_skewed_sync() {
        // Sync low 20 % long, data nominal: the first estimate is high, the
        // running average pulls it back towards 250.
        let f = frame(0x155_5555, 2, false, Command::On);
        let mut p: Vec<_> = f.pulses(T, 1).collect();
        p[1] = Pulse::low(3000);
        let mut d = Decoder::new(T).with_calibration(true);
        let mut estimates = Vec::new();
        let mut out = None;
        for x in p {
            out = out.or(d.feed_pulse(x));
            if let Some(t) = d.active_t_us() {
                estimates.push(t);
            }
        }
        assert_eq!(out, Some(f));
        assert!(estimates[0] > 285, "{estimates:?}");
        assert!(*estimates.last().unwrap() < 255, "{estimates:?}");
    }

    #[test]
    fn accepts_alternative_dim_marker() {
        let f = frame(0x123_4567, 5, false, Command::Dim(11));
        let mut l = lows(&f);
        let i = 1 + 2 * NexaFrame::DIM_MARKER_INDEX as usize;
        assert_eq!((l[i], l[i + 1]), (250, 250));
        l[i] = 1250;
        l[i + 1] = 1250;
        assert_eq!(decode_all(from_lows(&l)), [f]);
    }

    #[test]
    fn rejects_alternative_dim_marker_outside_its_slot() {
        let f = frame(0, 0, false, Command::Dim(1));
        let mut l = lows(&f);
        l[1 + 2 * 3] = 1250;
        l[2 + 2 * 3] = 1250;
        assert!(decode_all(from_lows(&l)).is_empty());
    }
}
