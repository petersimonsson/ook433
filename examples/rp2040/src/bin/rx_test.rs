//! Receiver test: scores the decoder against an MX-RM-5V (or any 433 MHz
//! OOK receiver) using frames this board sends itself.
//!
//! Core 1 bit-bangs a known sequence of frames; core 0 decodes the receiver
//! output and compares every frame with what was sent at that moment. The
//! two cores run independently, so the board can receive its own bursts.
//!
//! Wiring:
//!
//! * GPIO16 → DATA of a 433 MHz OOK transmitter (MX-FS-03V / FS1000A, …).
//!   Leave it out and add a jumper GPIO16 → GPIO17 instead to check the
//!   firmware without radios (expect 100 % everywhere).
//! * GPIO17 ← DATA of the MX-RM-5V through a divider: DATA — 10 kΩ — GPIO17
//!   — 20 kΩ — GND. The module runs on 5 V (VBUS) and its output swings to
//!   5 V; the RP2040's pins are not 5 V tolerant.
//! * Both modules: a 17.3 cm wire antenna (quarter wave at 433.92 MHz).
//!
//! The receiver output goes through a [`Debounce`] (`DEBOUNCE_US`) before
//! the decoders, as a real application would use it.
//!
//! The run has two phases, then a summary over defmt RTT:
//!
//! 1. Idle (`IDLE_SECS`): nothing is sent. Counts the receiver's noise edges
//!    and any frames decoded from it (should be zero, unless a real remote is
//!    used nearby: they are logged).
//! 2. Bursts (`BURSTS`): one burst of `DEFAULT_REPEATS` copies of a
//!    different frame every `GAP_MS`, covering ids, units, group, on/off,
//!    dim levels and 36-bit frames with extra bits.
//!
//! Pass criteria (`PASS:` line): the repeat filter reported at least
//! `MIN_BURST_PCT` of bursts, never reported a wrong frame and never
//! reported one burst twice.
//!
//! Run with `cargo run --release --bin rx_test`.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_rp::multicore::{Stack, spawn_core1};
use embassy_time::{Delay, Duration, Instant, block_for, with_timeout};
use ook433::arctech::{Command, DEFAULT_REPEATS, Decoder, Frame, ID_MAX, RepeatFilter};
use ook433::hal::Transmitter;
use ook433::{Debounce, Pulse, Timing};
use {defmt_rtt as _, panic_probe as _};

/// Pulses shorter than this are receiver noise.
const DEBOUNCE_US: u32 = 80;
/// Length of the idle (noise) phase.
const IDLE_SECS: u64 = 20;
/// Number of bursts sent.
const BURSTS: u32 = 200;
/// Pause between bursts. Must exceed the repeat filter's maximum gap.
const GAP_MS: u64 = 800;
/// Minimum share of bursts the repeat filter must report to pass.
const MIN_BURST_PCT: u32 = 95;

const PHASE_IDLE: u32 = 0;
const PHASE_BURSTS: u32 = 1;
const PHASE_DONE: u32 = 2;

/// Set by core 1, read by core 0.
static PHASE: AtomicU32 = AtomicU32::new(PHASE_IDLE);
/// Index of the burst core 1 is sending (or has just sent).
static BURST: AtomicU32 = AtomicU32::new(0);

static mut CORE1_STACK: Stack<4096> = Stack::new();

/// The frame of burst `i`. Both cores call this, so they agree on what
/// was sent without sharing buffers.
fn frame_for(i: u32) -> Frame {
    // xorshift32 for well-spread 26-bit ids, seeded per burst.
    let mut x = i.wrapping_mul(0x9E37_79B9) | 1;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    let id = x & ID_MAX;
    let unit = (i % 16) as u8;
    let group = i.is_multiple_of(7);
    let command = match i % 4 {
        0 => Command::Off,
        1 => Command::On,
        _ => Command::Dim((i / 4 % 16) as u8),
    };
    let frame = Frame::new(id, unit, group, command).unwrap();
    // Every eighth on/off frame carries 4 extra bits (36-bit frame).
    if i % 8 == 1 {
        frame.with_extra((i / 8 % 16) as u8).unwrap()
    } else {
        frame
    }
}

#[derive(Default)]
struct Stats {
    idle_edges: u32,
    idle_frames: u32,
    /// Raw decoder frames matching the current burst, per burst.
    raw_hist: [u32; DEFAULT_REPEATS as usize + 1],
    raw_wrong: u32,
    bursts_ok: u32,
    events_wrong: u32,
    events_dup: u32,
}

#[embassy_executor::task]
async fn receive(mut pin: Input<'static>) {
    let mut debounce = Debounce::new(DEBOUNCE_US);
    let mut raw = Decoder::new(Timing::ARCTECH).with_calibration(true);
    let mut filtered = RepeatFilter::new(raw.clone());
    let mut s = Stats::default();
    let idle_start = Instant::now();
    let mut idle_len: Option<Duration> = None;
    // State of the burst being scored.
    let mut cur: Option<u32> = None;
    let mut cur_raw: u32 = 0;
    let mut cur_reported = false;

    let mut last_edge = Instant::now();
    // The current low has already been fed by a timeout flush.
    let mut flushed = false;
    loop {
        let phase = PHASE.load(Ordering::Acquire);
        let burst = BURST.load(Ordering::Acquire);

        // Close the previous burst when core 1 moves on (or finishes).
        if let Some(c) = cur
            && (phase == PHASE_DONE || burst != c)
        {
            s.raw_hist[cur_raw.min(DEFAULT_REPEATS as u32) as usize] += 1;
            if !cur_reported {
                warn!("burst {} missed ({} raw frames)", c, cur_raw);
            }
            cur = None;
        }
        if phase == PHASE_DONE {
            report(&s, idle_len.unwrap_or_default());
            return;
        }
        if phase == PHASE_BURSTS && cur.is_none() {
            idle_len.get_or_insert_with(|| idle_start.elapsed());
            cur = Some(burst);
            cur_raw = 0;
            cur_reported = false;
        }

        // Time out now and then so phase changes are seen on a quiet input.
        let edge = with_timeout(Duration::from_millis(50), pin.wait_for_any_edge())
            .await
            .is_ok();
        let now = Instant::now();
        let held_us = u32::try_from((now - last_edge).as_micros()).unwrap_or(u32::MAX);
        let pulses = if edge {
            flushed = false;
            // The level that just ended is the opposite of the current one.
            [debounce.feed(pin.is_low(), held_us), None]
        } else {
            // A burst's last frame ends in a pause that no edge closes. Once
            // the line has been low that long, pass on the pulse the
            // debouncer holds and the low so far to complete the frame now;
            // the next edge then feeds only the rest of the low.
            if flushed || pin.is_high() || held_us < Timing::ARCTECH.pause_us() {
                continue;
            }
            flushed = true;
            [debounce.flush(), Some(Pulse::low(held_us))]
        };
        last_edge = now;
        if edge && cur.is_none() {
            s.idle_edges += 1;
        }

        for pulse in pulses.into_iter().flatten() {
            let raw_frame = raw.feed_pulse(pulse);
            let event = filtered.feed_pulse(pulse);

            match cur {
                None => {
                    if let Some(f) = event {
                        s.idle_frames += 1;
                        warn!("frame while idle: {}", f);
                    }
                }
                Some(c) => {
                    let expected = frame_for(c);
                    if let Some(f) = raw_frame {
                        if f == expected {
                            cur_raw += 1;
                        } else {
                            s.raw_wrong += 1;
                            warn!("burst {}: raw frame {} != sent {}", c, f, expected);
                        }
                    }
                    if let Some(f) = event {
                        if f != expected {
                            s.events_wrong += 1;
                            warn!("burst {}: WRONG event {} != sent {}", c, f, expected);
                        } else if cur_reported {
                            s.events_dup += 1;
                            warn!("burst {}: duplicate event", c);
                        } else {
                            s.bursts_ok += 1;
                            cur_reported = true;
                        }
                    }
                }
            }
        }
    }
}

fn report(s: &Stats, idle: Duration) {
    let idle_ms = idle.as_millis().max(1) as u32;
    info!("==== rx_test summary ====");
    info!(
        "idle: {} edges in {} ms ({} edges/s), {} frames",
        s.idle_edges,
        idle_ms,
        (s.idle_edges as u64 * 1000 / idle_ms as u64) as u32,
        s.idle_frames
    );
    let sent_raw = BURSTS * DEFAULT_REPEATS as u32;
    let got_raw: u32 = s
        .raw_hist
        .iter()
        .enumerate()
        .map(|(n, &c)| n as u32 * c)
        .sum();
    info!(
        "raw frames: {}/{} ({}%), {} wrong",
        got_raw,
        sent_raw,
        got_raw * 100 / sent_raw,
        s.raw_wrong
    );
    info!(
        "raw frames per burst (0..={}): {}",
        DEFAULT_REPEATS, s.raw_hist
    );
    info!(
        "bursts reported: {}/{} ({}%), {} wrong, {} duplicate",
        s.bursts_ok,
        BURSTS,
        s.bursts_ok * 100 / BURSTS,
        s.events_wrong,
        s.events_dup
    );
    let pass =
        s.bursts_ok * 100 >= BURSTS * MIN_BURST_PCT && s.events_wrong == 0 && s.events_dup == 0;
    if pass {
        info!(
            "PASS: >= {}% bursts, no wrong or duplicate events",
            MIN_BURST_PCT
        );
    } else {
        warn!(
            "FAIL: need >= {}% bursts, no wrong or duplicate events",
            MIN_BURST_PCT
        );
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let rx_pin = Input::new(p.PIN_17, Pull::None);
    spawner.spawn(receive(rx_pin).unwrap());

    let tx_pin = Output::new(p.PIN_16, Level::Low);
    // SAFETY: the stack is handed to core 1 once and never touched again.
    let stack = unsafe { &mut *core::ptr::addr_of_mut!(CORE1_STACK) };
    spawn_core1(p.CORE1, stack, move || {
        let mut tx = Transmitter::new(tx_pin, Delay);
        info!("idle phase: {} s", IDLE_SECS);
        block_for(Duration::from_secs(IDLE_SECS));

        info!("sending {} bursts", BURSTS);
        PHASE.store(PHASE_BURSTS, Ordering::Release);
        for i in 0..BURSTS {
            BURST.store(i, Ordering::Release);
            // GPIO writes on the RP2040 are infallible.
            let Ok(()) = tx.send(frame_for(i).pulses(Timing::ARCTECH, DEFAULT_REPEATS));
            block_for(Duration::from_millis(GAP_MS));
        }
        PHASE.store(PHASE_DONE, Ordering::Release);
        loop {
            block_for(Duration::from_secs(1));
        }
    });
}
