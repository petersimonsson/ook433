//! PT2262 / EV1527 fixed-code protocol.
//!
//! Used by countless cheap remotes, wall sockets, doorbells, PIR and door
//! sensors built on the Princeton PT2262 (and SC2262, HX2262, …) or EV1527
//! encoder chips, and by rc-switch's "protocol 1".
//!
//! * [`Frame`]: a 24-bit code word, readable as 12 tri-state symbols
//!   ([`Trit`]) or as plain bits; encode it with [`Frame::pulses`] or
//!   [`Frame::encode_into`].
//! * [`TypeB`]: the 4 × 4 address/channel layout of rc-switch "type B"
//!   (Intertechno-style code wheels).
//! * [`Decoder`]: streaming pulse → frame decoder that measures `T` from
//!   each frame.
//! * [`RepeatFilter`]: one frame per button press instead of one per copy.
//!
//! The codes are fixed, so anyone who receives them can replay them.
//!
//! # Frame
//!
//! A frame is 24 bits, MSB first. PT2262 encoders have 12 address/data pins
//! that are each tied low, tied high or left floating; each pin is sent as
//! two bits:
//!
//! | symbol | bits | pin      |
//! |--------|------|----------|
//! | `0`    | `00` | low      |
//! | `1`    | `11` | high     |
//! | `F`    | `01` | floating |
//!
//! What the symbols mean depends on the device; [`TypeB`] decodes one
//! common layout. EV1527 encoders send a 20-bit id and 4 data bits
//! instead; their codes contain the pair `10` and have no tri-state form.
//!
//! # Air format
//!
//! ```text
//!               1 char = T;  █ = carrier on,  _ = carrier off
//!
//! bit 0         █___                 T high, 3T low
//! bit 1         ███_                 3T high, T low
//! sync          █_______________…    T high, 31T low
//! ```
//!
//! A copy is the 24 bits followed by the sync; remotes send copies back to
//! back for as long as a button is held. `T` is set by a resistor on the
//! encoder chip and differs between remotes: about 100–1000 µs, rc-switch
//! uses 350 µs ([`DEFAULT_T_US`]), and the remote used to test this module
//! sends 434 µs.
//!
//! # Compatibility notes
//!
//! Found by testing against rtl_433 (`tests/interop.rs`) and a recording of
//! a real type B remote (`tests/recordings/pt2262-type-b.ook`):
//!
//! * rtl_433's `Generic-Remote` decoder reports the same codes, with the
//!   floating symbol shown as `Z` and the bits split into a 16-bit `id`
//!   and 8-bit `cmd`. It only accepts `T` of about 400–535 µs (fixed
//!   pulse windows); this decoder measures `T` per frame instead.
//! * The recorded remote follows every press with 1–4 copies of a second
//!   code, `0FFFFFFFFFF1`, which is not a type B command. A
//!   [`RepeatFilter`] reports it as its own frame when two copies arrive.
//!
//! # Example
//!
//! ```
//! use ook433::pt2262::{Decoder, RepeatFilter, TypeB, DEFAULT_REPEATS};
//!
//! let on = TypeB::new(1, 3, true).unwrap().frame();
//! let mut rx = RepeatFilter::new(Decoder::new());
//!
//! // Stand-in for a transmitter and receiver.
//! for pulse in on.pulses(434, DEFAULT_REPEATS) {
//!     if let Some(frame) = rx.feed_pulse(pulse) {
//!         assert_eq!(frame.to_string(), "0FFFFF0FFFFF");
//!         assert_eq!(TypeB::from_frame(&frame).map(|b| b.channel()), Some(3));
//!     }
//! }
//! assert_eq!(rx.decoder().last_t_us(), Some(434));
//! ```

mod decode;
mod encode;
mod filter;
mod frame;

pub use decode::{DEFAULT_MAX_T_US, DEFAULT_MIN_T_US, DEFAULT_TOLERANCE_PCT, Decoder};
pub use encode::{
    DEFAULT_REPEATS, DEFAULT_T_US, EncodeError, Encoder, LONG, PULSES_PER_FRAME, SYNC,
};
pub use filter::RepeatFilter;
pub use frame::{Frame, FrameError, TRITS, Trit, TypeB};
