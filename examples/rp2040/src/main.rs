//! Nexa transmit + receive on an RP2040 (e.g. Raspberry Pi Pico) with Embassy.
//!
//! Wiring:
//!
//! * GPIO16 → DATA of a 433 MHz OOK transmitter (FS1000A, STX882, …)
//! * GPIO17 ← DATA of a 433 MHz OOK receiver (RXB6, SRX882, … — the cheap
//!   super-regenerative XY-MK-5V works but has far less range). Most
//!   receivers run on 5 V; level-shift or divide their output to 3.3 V.
//!
//! Every 5 s the board alternately sends ON and OFF for unit 0 of
//! [`TX_ID`]. To pair a Nexa receiver, put it in learning mode (usually by
//! powering it up) and reset the board. Frames from any remote nearby are
//! logged over defmt RTT.
//!
//! Run with `cargo run --release` (requires probe-rs and a debug probe).

#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_time::{Delay, Instant, Timer};
use rcswitch::Timing;
use rcswitch::hal::Transmitter;
use rcswitch::nexa::{Command, DEFAULT_REPEATS, Decoder, NexaFrame, RepeatFilter};
use {defmt_rtt as _, panic_probe as _};

/// Transmitter id this board uses. Pick any 26-bit value.
const TX_ID: u32 = 0x0A5_A5A5;

/// Decodes the receiver output by timing the gap between edges.
#[embassy_executor::task]
async fn receive(mut pin: Input<'static>) {
    let decoder = Decoder::new(Timing::NEXA).with_calibration(true);
    let mut rx = RepeatFilter::new(decoder);
    let mut last_edge = Instant::now();
    loop {
        pin.wait_for_any_edge().await;
        let now = Instant::now();
        // The level that just ended is the opposite of the current one.
        let ended_level = pin.is_low();
        let held_us = u32::try_from((now - last_edge).as_micros()).unwrap_or(u32::MAX);
        last_edge = now;
        if let Some(frame) = rx.feed(ended_level, held_us) {
            info!("received {}", frame);
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let rx_pin = Input::new(p.PIN_17, Pull::None);
    spawner.spawn(receive(rx_pin).unwrap());

    // Blocking bit-bang for accurate timing. While a burst is sent (≈400 ms)
    // the receive task does not run, so the board does not decode itself.
    let mut tx = Transmitter::new(Output::new(p.PIN_16, Level::Low), Delay);

    let mut on = true;
    loop {
        let command = if on { Command::On } else { Command::Off };
        let frame = NexaFrame::new(TX_ID, 0, false, command).unwrap();
        info!("sending {}", frame);
        // GPIO writes on the RP2040 are infallible.
        let Ok(()) = tx.send(frame.pulses(Timing::NEXA, DEFAULT_REPEATS));
        on = !on;
        Timer::after_secs(5).await;
    }
}
