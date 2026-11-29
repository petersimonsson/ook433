//! `no_std`, allocation-free encoding and decoding of 433 MHz OOK
//! remote-control protocols.
//!
//! Currently supported:
//!
//! * [`nexa`]: the Nexa / Proove / Anslut / KlikAanKlikUit (new style)
//!   "self-learning" protocol, also known as *arctech*.
//!
//! The crate is hardware agnostic. Transmission and reception are expressed
//! as sequences of [`Pulse`]s (a line level held for a number of
//! microseconds), which the application maps onto GPIO, timers, RMT, PIO, …
//!
//! # Features
//!
//! * `embedded-hal`: blocking `hal::Transmitter` (bit-banged GPIO).
//! * `embedded-hal-async`: `hal::AsyncTransmitter`.
//! * `defmt`: `defmt::Format` for public types.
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
