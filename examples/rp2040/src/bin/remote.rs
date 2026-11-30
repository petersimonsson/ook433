//! Decodes button presses from a physical 433 MHz remote (Nexa, Proove,
//! KlikAanKlikUit, Intertechno self-learning, … — anything speaking the
//! Arctech self-learning protocol).
//!
//! Wiring:
//!
//! * GPIO17 ← DATA of a 433 MHz OOK receiver (MX-RM-5V, RXB6, …) through a
//!   divider if it runs on 5 V: DATA — 10 kΩ — GPIO17 — 20 kΩ — GND. The
//!   RP2040's pins are not 5 V tolerant.
//! * A 17.3 cm wire antenna on the receiver (quarter wave at 433.92 MHz).
//!
//! Each button press is logged once over defmt RTT with its fields and a
//! `Frame::new(...)` line that reproduces it, so a board running the
//! default example (or your own code) can send the same command and
//! control whatever the remote is paired with.
//!
//! # Noise
//!
//! Super-regenerative receivers such as the MX-RM-5V output a constant
//! stream of noise spikes (10 000+ edges/s, most shorter than 100 µs) that
//! also land inside real frames. Two things keep them out:
//!
//! * The pin is polled in a tight loop instead of waiting for edge
//!   interrupts. Spikes come and go faster than an async task wakes, so
//!   edge-driven timing misses edges and reads levels late.
//! * A [`Debounce`] merges pulses shorter than [`DEBOUNCE_US`] back into
//!   the pulse they interrupted before the decoder sees them.
//!
//! The loop never yields, so this program does nothing else. The default
//! example's edge-driven task with a `Debounce` also decodes this remote
//! through an MX-RM-5V, and leaves the executor free for other work.
//!
//! Run with `cargo run --release --bin remote`.

#![no_std]
#![no_main]

use defmt::info;
use embassy_rp::gpio::{Input, Pull};
use embassy_time::Instant;
use ook433::arctech::{Decoder, RepeatFilter};
use ook433::{Debounce, Timing};
use {defmt_rtt as _, panic_probe as _};

/// Pulses shorter than this are noise. Well below the shortest Arctech
/// pulse (one `T`, ≈ 250 µs).
const DEBOUNCE_US: u32 = 80;

#[cortex_m_rt::entry]
fn main() -> ! {
    let p = embassy_rp::init(Default::default());
    let pin = Input::new(p.PIN_17, Pull::None);

    let mut debounce = Debounce::new(DEBOUNCE_US);
    // Calibration tolerates remotes whose clock is off nominal; the repeat
    // filter turns the burst of copies a remote sends into one press.
    let decoder = Decoder::new(Timing::ARCTECH).with_calibration(true);
    let mut rx = RepeatFilter::new(decoder);

    info!("listening on GPIO17, press a button on the remote");
    let mut presses: u32 = 0;
    let mut level = pin.is_high();
    // When `level` started.
    let mut since = Instant::now();
    loop {
        if pin.is_high() == level {
            continue;
        }
        let now = Instant::now();
        let held_us = u32::try_from((now - since).as_micros()).unwrap_or(u32::MAX);
        let frame = debounce
            .feed(level, held_us)
            .and_then(|pulse| rx.feed_pulse(pulse));
        level = !level;
        since = now;

        let Some(frame) = frame else {
            continue;
        };
        presses += 1;
        info!(
            "#{}: id {=u32:#09x} unit {} {} {}",
            presses,
            frame.id(),
            frame.unit(),
            if frame.group() { "GROUP" } else { "single" },
            frame.command()
        );
        if let Some(extra) = frame.extra() {
            info!("    extra bits: {=u8:#x}", extra);
        }
        info!(
            "    Frame::new({=u32:#09x}, {}, {}, Command::{})",
            frame.id(),
            frame.unit(),
            frame.group(),
            frame.command()
        );
    }
}
