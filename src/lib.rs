//! `no_std`, allocation-free encoding and decoding of 433 MHz OOK
//! remote-control protocols.
//!
//! Currently supported:
//!
//! * [`nexa`]: the Nexa / Proove / Anslut / KlikAanKlikUit (new style)
//!   "self-learning" protocol, also known as *arctech*. The module docs
//!   describe the frame layout and timing.
//!
//! The crate is hardware agnostic. Transmission and reception are expressed
//! as sequences of [`Pulse`]s (a line level held for a number of
//! microseconds), which the application maps onto GPIO, timers, DMA, RMT,
//! PIO, …. There is no allocation, no `unsafe`, and the decoder never
//! panics.
//!
//! # Encoding
//!
//! ```
//! use rcswitch::{Timing, nexa::{Command, NexaFrame, DEFAULT_REPEATS}};
//!
//! let frame = NexaFrame::new(0x123_4567, 0, false, Command::On)?;
//!
//! // Pulse by pulse, e.g. for bit-banging a GPIO:
//! for pulse in frame.pulses(Timing::NEXA, DEFAULT_REPEATS) {
//!     let _ = (pulse.level, pulse.duration_us);
//! }
//!
//! // Or as a buffer of durations (high, low, high, …) for DMA/RMT/PIO:
//! let mut buf = [0u16; 660];
//! frame.encode_into(Timing::NEXA, DEFAULT_REPEATS, &mut buf).unwrap();
//! # Ok::<(), rcswitch::nexa::FrameError>(())
//! ```
//!
//! With the `embedded-hal` feature, `hal::Transmitter` sends a pulse
//! iterator over an `OutputPin` and a `DelayNs`.
//!
//! # Decoding
//!
//! Feed the duration of every level the receiver output holds (e.g. the
//! time between GPIO edges) into a [`nexa::Decoder`], wrapped in a
//! [`nexa::RepeatFilter`] to get one frame per button press:
//!
//! ```
//! use rcswitch::{Timing, nexa::{Command, Decoder, NexaFrame, RepeatFilter}};
//!
//! let mut rx = RepeatFilter::new(Decoder::new(Timing::NEXA).with_calibration(true));
//!
//! // Stand-in for a receiver.
//! let sent = NexaFrame::new(42, 3, false, Command::Off)?;
//! for pulse in sent.pulses(Timing::NEXA, 5) {
//!     if let Some(frame) = rx.feed(pulse.level, pulse.duration_us) {
//!         assert_eq!(frame, sent);
//!     }
//! }
//! # Ok::<(), rcswitch::nexa::FrameError>(())
//! ```
//!
//! # Features
//!
//! None are enabled by default.
//!
//! * `embedded-hal`: blocking `hal::Transmitter` (bit-banged GPIO over
//!   `embedded-hal` 1.0).
//! * `embedded-hal-async`: `hal::AsyncTransmitter` (implies
//!   `embedded-hal`).
//! * `defmt`: `defmt::Format` for all public types.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(feature = "embedded-hal")]
pub mod hal;
pub mod nexa;
pub mod pulse;
pub mod timing;

pub use pulse::Pulse;
pub use timing::Timing;

/// Compiles and runs the code blocks in `README.md` as doc tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;
