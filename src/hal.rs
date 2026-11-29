//! Bit-banged transmission over `embedded-hal` traits.
//!
//! Requires the `embedded-hal` feature (`AsyncTransmitter` also needs
//! `embedded-hal-async`).
//!
//! Connect the data input of an OOK transmitter module (FS1000A, STX882,
//! …) to a GPIO and drive it with a pulse iterator such as
//! [`NexaFrame::pulses`](crate::nexa::NexaFrame::pulses).
//!
//! The waveform is only as accurate as the delay. Interrupts that fire
//! mid-transmission stretch pulses; the decoders tolerate ±30 % (≈75 µs on
//! a 250 µs short pulse), so brief interrupts are fine, but long ones may
//! need to be masked for the ≈80 ms a frame takes. On MCUs with suitable
//! peripherals (RP2040 PIO, ESP32 RMT, nRF PWM sequences),
//! [`NexaFrame::encode_into`](crate::nexa::NexaFrame::encode_into) and DMA
//! give exact timing without CPU involvement.

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::OutputPin;

use crate::Pulse;

/// Sets `pin` to `level`.
fn set<P: OutputPin>(pin: &mut P, level: bool) -> Result<(), P::Error> {
    if level { pin.set_high() } else { pin.set_low() }
}

/// Blocking transmitter: sets the pin for each pulse and busy-waits its
/// duration.
///
/// ```
/// # use core::convert::Infallible;
/// # struct Pin; impl embedded_hal::digital::ErrorType for Pin { type Error = Infallible; }
/// # impl embedded_hal::digital::OutputPin for Pin {
/// #     fn set_low(&mut self) -> Result<(), Infallible> { Ok(()) }
/// #     fn set_high(&mut self) -> Result<(), Infallible> { Ok(()) }
/// # }
/// # struct Delay; impl embedded_hal::delay::DelayNs for Delay { fn delay_ns(&mut self, _: u32) {} }
/// # let (pin, delay) = (Pin, Delay);
/// use rcswitch::{Timing, hal::Transmitter, nexa::{Command, NexaFrame, DEFAULT_REPEATS}};
///
/// let mut tx = Transmitter::new(pin, delay);
/// let frame = NexaFrame::new(0x123_4567, 0, false, Command::On).unwrap();
/// tx.send(frame.pulses(Timing::NEXA, DEFAULT_REPEATS))?;
/// # Ok::<(), Infallible>(())
/// ```
#[derive(Debug)]
pub struct Transmitter<P, D> {
    pin: P,
    delay: D,
}

impl<P: OutputPin, D: DelayNs> Transmitter<P, D> {
    /// Wraps a transmitter data pin and a delay provider. The pin should
    /// already be low.
    pub const fn new(pin: P, delay: D) -> Self {
        Self { pin, delay }
    }

    /// Transmits `pulses`, leaving the pin low afterwards (also on error,
    /// as far as the pin allows).
    pub fn send<I: IntoIterator<Item = Pulse>>(&mut self, pulses: I) -> Result<(), P::Error> {
        let result = pulses.into_iter().try_for_each(|p| {
            set(&mut self.pin, p.level)?;
            self.delay.delay_us(p.duration_us);
            Ok(())
        });
        let low = self.pin.set_low();
        result.and(low)
    }

    /// Releases the pin and delay.
    pub fn release(self) -> (P, D) {
        (self.pin, self.delay)
    }
}

/// Async transmitter: like [`Transmitter`], but awaits each delay.
///
/// Timing accuracy depends on the executor and timer: other tasks that run
/// longer than a few tens of µs while a pulse is in progress stretch it.
/// Prefer the blocking [`Transmitter`] unless the other tasks are known to
/// be short, or the delay implementation is interrupt-precise.
#[cfg(feature = "embedded-hal-async")]
#[derive(Debug)]
pub struct AsyncTransmitter<P, D> {
    pin: P,
    delay: D,
}

#[cfg(feature = "embedded-hal-async")]
impl<P: OutputPin, D: embedded_hal_async::delay::DelayNs> AsyncTransmitter<P, D> {
    /// Wraps a transmitter data pin and an async delay provider. The pin
    /// should already be low.
    pub const fn new(pin: P, delay: D) -> Self {
        Self { pin, delay }
    }

    /// Transmits `pulses`, leaving the pin low afterwards (also on error,
    /// as far as the pin allows).
    pub async fn send<I: IntoIterator<Item = Pulse>>(&mut self, pulses: I) -> Result<(), P::Error> {
        let mut result = Ok(());
        for p in pulses {
            if let Err(e) = set(&mut self.pin, p.level) {
                result = Err(e);
                break;
            }
            self.delay.delay_us(p.duration_us).await;
        }
        let low = self.pin.set_low();
        result.and(low)
    }

    /// Releases the pin and delay.
    pub fn release(self) -> (P, D) {
        (self.pin, self.delay)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Timing;
    use crate::nexa::{Command, NexaFrame};

    extern crate std;
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::vec::Vec;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Event {
        Level(bool),
        DelayNs(u64),
    }

    type Log = Rc<RefCell<Vec<Event>>>;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct PinError;

    impl embedded_hal::digital::Error for PinError {
        fn kind(&self) -> embedded_hal::digital::ErrorKind {
            embedded_hal::digital::ErrorKind::Other
        }
    }

    /// Records levels; fails `set_high` after `fail_after` successful sets.
    struct MockPin {
        log: Log,
        fail_after: Option<usize>,
        sets: usize,
    }

    impl embedded_hal::digital::ErrorType for MockPin {
        type Error = PinError;
    }

    impl OutputPin for MockPin {
        fn set_low(&mut self) -> Result<(), PinError> {
            self.log.borrow_mut().push(Event::Level(false));
            self.sets += 1;
            Ok(())
        }

        fn set_high(&mut self) -> Result<(), PinError> {
            if self.fail_after.is_some_and(|n| self.sets >= n) {
                return Err(PinError);
            }
            self.log.borrow_mut().push(Event::Level(true));
            self.sets += 1;
            Ok(())
        }
    }

    struct MockDelay(Log);

    impl DelayNs for MockDelay {
        fn delay_ns(&mut self, ns: u32) {
            self.0.borrow_mut().push(Event::DelayNs(ns as u64));
        }

        // Record µs delays at full width instead of the default chunked
        // `delay_ns` calls.
        fn delay_us(&mut self, us: u32) {
            self.0.borrow_mut().push(Event::DelayNs(us as u64 * 1000));
        }
    }

    #[cfg(feature = "embedded-hal-async")]
    impl embedded_hal_async::delay::DelayNs for MockDelay {
        async fn delay_ns(&mut self, ns: u32) {
            self.0.borrow_mut().push(Event::DelayNs(ns as u64));
        }

        async fn delay_us(&mut self, us: u32) {
            self.0.borrow_mut().push(Event::DelayNs(us as u64 * 1000));
        }
    }

    fn mocks(fail_after: Option<usize>) -> (MockPin, MockDelay, Log) {
        let log = Log::default();
        let pin = MockPin {
            log: log.clone(),
            fail_after,
            sets: 0,
        };
        (pin, MockDelay(log.clone()), log)
    }

    fn expected(pulses: impl Iterator<Item = Pulse>) -> Vec<Event> {
        let mut v: Vec<_> = pulses
            .flat_map(|p| {
                [
                    Event::Level(p.level),
                    Event::DelayNs(p.duration_us as u64 * 1000),
                ]
            })
            .collect();
        v.push(Event::Level(false));
        v
    }

    fn frame() -> NexaFrame {
        NexaFrame::new(0x155_5555, 3, true, Command::Dim(9)).unwrap()
    }

    #[test]
    fn blocking_waveform() {
        let (pin, delay, log) = mocks(None);
        let mut tx = Transmitter::new(pin, delay);
        tx.send(frame().pulses(Timing::NEXA, 2)).unwrap();
        assert_eq!(*log.borrow(), expected(frame().pulses(Timing::NEXA, 2)));
    }

    #[test]
    fn blocking_error_leaves_pin_low() {
        let (pin, delay, log) = mocks(Some(4));
        let mut tx = Transmitter::new(pin, delay);
        assert_eq!(tx.send(frame().pulses(Timing::NEXA, 1)), Err(PinError));
        let log = log.borrow();
        assert_eq!(log.last(), Some(&Event::Level(false)));
        // Four sets succeeded, the fifth (a high) failed, then the final low.
        assert_eq!(
            log.iter().filter(|e| matches!(e, Event::Level(_))).count(),
            5
        );
    }

    #[test]
    fn empty_send_just_sets_low() {
        let (pin, delay, log) = mocks(None);
        Transmitter::new(pin, delay).send([]).unwrap();
        assert_eq!(*log.borrow(), [Event::Level(false)]);
    }

    /// Minimal executor for futures whose delays complete immediately.
    #[cfg(feature = "embedded-hal-async")]
    fn block_on<F: core::future::Future>(f: F) -> F::Output {
        use core::task::{Context, Poll, Waker};
        let mut f = core::pin::pin!(f);
        let mut cx = Context::from_waker(Waker::noop());
        loop {
            if let Poll::Ready(out) = f.as_mut().poll(&mut cx) {
                return out;
            }
        }
    }

    #[cfg(feature = "embedded-hal-async")]
    #[test]
    fn async_waveform() {
        let (pin, delay, log) = mocks(None);
        let mut tx = AsyncTransmitter::new(pin, delay);
        block_on(tx.send(frame().pulses(Timing::NEXA, 2))).unwrap();
        assert_eq!(*log.borrow(), expected(frame().pulses(Timing::NEXA, 2)));
    }

    #[cfg(feature = "embedded-hal-async")]
    #[test]
    fn async_error_leaves_pin_low() {
        let (pin, delay, log) = mocks(Some(2));
        let mut tx = AsyncTransmitter::new(pin, delay);
        assert_eq!(
            block_on(tx.send(frame().pulses(Timing::NEXA, 1))),
            Err(PinError)
        );
        assert_eq!(log.borrow().last(), Some(&Event::Level(false)));
    }
}
