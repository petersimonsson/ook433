//! Nexa / arctech self-learning protocol.
//!
//! Used by Nexa, Proove, Anslut, KlikAanKlikUit (new style), HomeEasy and
//! others.
//!
//! # Frame
//!
//! Bits are transmitted MSB first:
//!
//! | bits | field          | notes                                            |
//! |------|----------------|--------------------------------------------------|
//! | 26   | transmitter id | unique per remote                                |
//! | 1    | group          | `1` = applies to all units paired with this id   |
//! | 1    | on/off         | sent as a special *dim marker* in dim frames     |
//! | 4    | unit           | button/channel; mapping varies per brand         |
//! | (4)  | dim level      | in 36-bit frames with the dim marker, otherwise  |
//! |      | / extra bits   | device-specific (e.g. Nexa LMST-606 sensors)     |
//!
//! # Air format
//!
//! Every symbol is a high pulse of `T` (≈250 µs) followed by a low of
//! `n·T`. Each logical bit is two physical bits (Manchester style); the dim
//! marker is two short physical bits. See [`Timing::NEXA`](crate::Timing::NEXA).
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
