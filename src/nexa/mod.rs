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
//! | (4)  | dim level      | only in 36-bit (absolute dim) frames             |
//!
//! # Air format
//!
//! Every symbol is a high pulse of `T` (≈250 µs) followed by a low of
//! `n·T`. Each logical bit is two physical bits (Manchester style); the dim
//! marker is two short physical bits. See [`Timing::NEXA`](crate::Timing::NEXA).

mod frame;

pub use frame::{Command, DIM_MAX, FrameError, ID_MAX, NexaFrame, UNIT_MAX};
