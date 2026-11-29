//! Nexa / arctech self-learning protocol.
//!
//! Used by Nexa, Proove, Anslut, KlikAanKlikUit (new style), HomeEasy,
//! Intertechno (self-learning) and others.
//!
//! * [`NexaFrame`]: a validated frame; build one with [`NexaFrame::new`],
//!   encode it with [`NexaFrame::pulses`] or [`NexaFrame::encode_into`].
//! * [`Decoder`]: streaming pulse → frame decoder, optionally with clock
//!   calibration.
//! * [`RepeatFilter`]: one frame per button press instead of one per
//!   repeat.
//!
//! # Frame
//!
//! Bits are transmitted MSB first:
//!
//! | bits | field          | notes                                            |
//! |------|----------------|--------------------------------------------------|
//! | 26   | transmitter id | unique per remote; what receivers learn          |
//! | 1    | group          | `1` = applies to all units paired with this id   |
//! | 1    | on/off         | sent as the *dim marker* in dim frames           |
//! | 4    | unit           | raw button/channel code; mapping varies by brand |
//! | (4)  | dim level      | 36-bit frames with the dim marker                |
//! | (4)  | extra bits     | 36-bit frames without it (device specific)       |
//!
//! Brands map buttons onto the unit field differently, for example 0, 1, 2
//! for the rows of a KlikAanKlikUit APA3-1500R, or 15 for the Proove
//! devices tested. rtl_433 shows the field inverted and split into
//! "channel" and "unit" for Proove and Nexa devices.
//!
//! # Air format
//!
//! Every symbol is a high pulse of `T` followed by a low of `n·T`. Each
//! logical bit is two physical bits in opposite order:
//!
//! ```text
//!               1 char = T/2;  █ = carrier on,  _ = carrier off
//!
//! sync          ██____________________                   T high, 10T low
//! logical 1     ██__________██__                         T, 5T, T, T
//! logical 0     ██__██__________                         T, T, T, 5T
//! dim marker    ██__██__                                 T, T, T, T
//! pause         ██________________ … ________________    T high, 40T low
//! ```
//!
//! A transmission is sync, 32 or 36 logical bits, pause; remotes repeat it
//! about 5 times (some devices up to 32). See [`Timing::NEXA`](crate::Timing::NEXA)
//! for the nominal values (`T` = 250 µs; real devices use about 260–290 µs).
//!
//! # Compatibility notes
//!
//! These were found by testing against rtl_433, the NewRemoteSwitch Arduino
//! library and real recordings (see `tests/interop.rs`):
//!
//! * The encoder sends the dim marker as two short physical bits, as
//!   NewRemoteSwitch does. rtl_433's KlikAanKlikUit decoder expects two
//!   long ones. The decoder accepts both.
//! * Some devices send 36-bit frames without a dim marker. The Nexa LMST-606
//!   door sensor sends `ON` with extra bits `1010` and `OFF` as 32 bits.
//!   These decode as [`Command::On`]/[`Command::Off`] with
//!   [`NexaFrame::extra`] set.
//!
//! # Encoding
//!
//! ```
//! use rcswitch::{Timing, nexa::{Command, NexaFrame, DEFAULT_REPEATS}};
//!
//! let frame = NexaFrame::new(0x123_4567, 1, false, Command::On).unwrap();
//!
//! // Lazily, e.g. for bit-banging a GPIO:
//! for pulse in frame.pulses(Timing::NEXA, DEFAULT_REPEATS) {
//!     // set pin to pulse.level, wait pulse.duration_us
//! #   let _ = pulse;
//! }
//!
//! // Or into a buffer for DMA/RMT:
//! let mut buf = [0u16; 660];
//! let n = frame.encode_into(Timing::NEXA, DEFAULT_REPEATS, &mut buf).unwrap();
//! assert_eq!(n, 660);
//! ```

mod decode;
mod encode;
mod filter;
mod frame;
mod symbol;

pub use decode::{CALIBRATION_RANGE_PCT, Decoder, Frames};
pub use encode::{DEFAULT_REPEATS, EncodeError, Encoder, MAX_PULSES_PER_FRAME};
pub use filter::RepeatFilter;
pub use frame::{Command, DIM_MAX, EXTRA_MAX, FrameError, ID_MAX, NexaFrame, UNIT_MAX};
pub use symbol::{Symbol, Symbols};
