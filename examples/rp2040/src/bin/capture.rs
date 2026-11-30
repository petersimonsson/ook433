//! Raw pulse recorder for identifying unknown 433 MHz OOK protocols.
//!
//! Streams every pulse the receiver outputs, after debouncing, to the host
//! over defmt RTT. No decoding happens here: on the host, the
//! `capture_to_ook` example splits the stream into transmissions and
//! writes an rtl_433 pulse file, for rtl_433 (which knows ~250 protocols
//! and has a pulse analyzer) or `decode_capture`:
//!
//! ```text
//! cargo run --release --bin capture > capture.log 2>&1  # Ctrl+C when done
//! cd ../.. && cargo run --example capture_to_ook -- examples/rp2040/capture.log capture.ook
//! rtl_433 -r capture.ook
//! ```
//!
//! Wiring: GPIO17 ← receiver DATA, as in the `remote` example.
//!
//! Output lines:
//!
//! * `P <seq> [<durations>]`: consecutive pulses in µs, positive = high,
//!   negative = low. `seq` counts batches from 0, so the host can tell
//!   when RTT dropped a line.
//! * `S ...`: status every `STATUS_SECS`: pulse rate, pulses dropped
//!   because the queue was full, and the longest polling loop iteration
//!   (the worst-case timing error of a single edge).
//!
//! Core 1 polls the pin in a tight loop and never logs, so logging cannot
//! delay edge timestamps; core 0 batches the pulses and logs them. The
//! cores share a lock-free ring buffer: defmt holds a critical section
//! while it writes a line, and a locked queue would stall core 1 for that
//! long.
//!

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering};

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::multicore::{Stack, spawn_core1};
use embassy_time::{Duration, Instant, Timer};
use ook433::Debounce;
use {defmt_rtt as _, panic_probe as _};

/// Pulses shorter than this are receiver noise. Keeps protocols with
/// pulses down to ~200 µs intact; lower it for faster ones.
const DEBOUNCE_US: u32 = 80;
/// Pulses per `P` line.
const BATCH: usize = 64;
/// A partial batch is sent once its first pulse is this old.
const BATCH_TIMEOUT: Duration = Duration::from_millis(200);
const STATUS_SECS: u64 = 5;

/// Single-producer single-consumer ring of signed pulse durations, from
/// core 1 to core 0. Needs only atomic loads and stores (the Cortex-M0+
/// has no compare-and-swap).
struct Ring {
    buf: [AtomicI32; RING],
    /// Total pushed; written by the producer only.
    head: AtomicU32,
    /// Total popped; written by the consumer only.
    tail: AtomicU32,
}

const RING: usize = 2048;
const _: () = assert!(RING.is_power_of_two());

impl Ring {
    const fn new() -> Self {
        Self {
            buf: [const { AtomicI32::new(0) }; RING],
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
        }
    }

    /// Producer side. `false` if the ring is full.
    fn push(&self, v: i32) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        if head.wrapping_sub(self.tail.load(Ordering::Acquire)) as usize == RING {
            return false;
        }
        self.buf[head as usize % RING].store(v, Ordering::Relaxed);
        self.head.store(head.wrapping_add(1), Ordering::Release);
        true
    }

    /// Consumer side.
    fn pop(&self) -> Option<i32> {
        let tail = self.tail.load(Ordering::Relaxed);
        if tail == self.head.load(Ordering::Acquire) {
            return None;
        }
        let v = self.buf[tail as usize % RING].load(Ordering::Relaxed);
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(v)
    }
}

static PULSES: Ring = Ring::new();
/// Written by core 1 only.
static PULSE_COUNT: AtomicU32 = AtomicU32::new(0);
static DROPPED: AtomicU32 = AtomicU32::new(0);
static MAX_LOOP_US: AtomicU32 = AtomicU32::new(0);
/// Set by core 0 to restart the loop-time maximum.
static RESET_MAX: AtomicBool = AtomicBool::new(false);

static mut CORE1_STACK: Stack<4096> = Stack::new();

/// Core 1: poll, debounce and queue pulses. Never returns.
fn poll(pin: Input<'static>) -> ! {
    let mut debounce = Debounce::new(DEBOUNCE_US);
    let (mut pulses, mut dropped, mut max_loop) = (0u32, 0u32, 0u32);
    let mut level = pin.is_high();
    let mut since = Instant::now();
    let mut prev = since;
    loop {
        let now = Instant::now();
        let loop_us = (now - prev).as_micros() as u32;
        prev = now;
        if RESET_MAX.load(Ordering::Relaxed) {
            RESET_MAX.store(false, Ordering::Relaxed);
            max_loop = 0;
        }
        if loop_us > max_loop {
            max_loop = loop_us;
            MAX_LOOP_US.store(max_loop, Ordering::Relaxed);
        }

        if pin.is_high() == level {
            continue;
        }
        let held_us = u32::try_from((now - since).as_micros()).unwrap_or(u32::MAX);
        if let Some(p) = debounce.feed(level, held_us) {
            let us = i32::try_from(p.duration_us).unwrap_or(i32::MAX);
            let signed = if p.level { us } else { -us };
            if PULSES.push(signed) {
                pulses += 1;
                PULSE_COUNT.store(pulses, Ordering::Relaxed);
            } else {
                dropped += 1;
                DROPPED.store(dropped, Ordering::Relaxed);
            }
        }
        level = !level;
        since = now;
    }
}

#[embassy_executor::task]
async fn status() {
    let (mut last_pulses, mut last_dropped) = (0u32, 0u32);
    loop {
        Timer::after_secs(STATUS_SECS).await;
        let pulses = PULSE_COUNT.load(Ordering::Relaxed);
        let dropped = DROPPED.load(Ordering::Relaxed);
        let max_loop = MAX_LOOP_US.load(Ordering::Relaxed);
        RESET_MAX.store(true, Ordering::Relaxed);
        let rate = pulses.wrapping_sub(last_pulses) / STATUS_SECS as u32;
        let new_drops = dropped.wrapping_sub(last_dropped);
        if new_drops > 0 {
            warn!(
                "S {} pulses/s, {} dropped, max loop {} us",
                rate, new_drops, max_loop
            );
        } else {
            info!("S {} pulses/s, 0 dropped, max loop {} us", rate, max_loop);
        }
        (last_pulses, last_dropped) = (pulses, dropped);
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let pin = Input::new(p.PIN_17, Pull::None);

    // SAFETY: the stack is handed to core 1 once and never touched again.
    let stack = unsafe { &mut *core::ptr::addr_of_mut!(CORE1_STACK) };
    spawn_core1(p.CORE1, stack, move || poll(pin));
    spawner.spawn(status().unwrap());

    info!(
        "capture: GPIO17, debounce {} us, batches of {}",
        DEBOUNCE_US, BATCH
    );
    let mut batch = [0i32; BATCH];
    let mut seq: u32 = 0;
    loop {
        let mut n = 0;
        let mut first_at = Instant::now();
        // Fill a batch, or send what there is once it has waited long enough.
        while n < BATCH {
            if let Some(d) = PULSES.pop() {
                if n == 0 {
                    first_at = Instant::now();
                }
                batch[n] = d;
                n += 1;
            } else if n > 0 && first_at.elapsed() >= BATCH_TIMEOUT {
                break;
            } else {
                Timer::after_millis(2).await;
            }
        }
        info!("P {} {}", seq, &batch[..n]);
        seq = seq.wrapping_add(1);
    }
}
