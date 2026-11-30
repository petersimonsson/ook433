# ook433

`no_std`, allocation-free encoder and decoder for 433 MHz OOK remote-control
protocols:

- the **Nexa / Proove / Anslut / KlikAanKlikUit self-learning** protocol
  (also known as *arctech*), and
- the fixed-code **PT2262 / EV1527** protocol of countless cheap remotes,
  sockets and sensors (rc-switch "protocol 1"), including the rc-switch
  "type B" address/channel layout.

- **Hardware agnostic.** Waveforms are plain sequences of `(level, µs)`
  pulses: bit-bang them, put them in a DMA/RMT/PIO buffer, or feed in
  durations measured between GPIO edges.
- **Small and safe.** No allocation, no `unsafe`, no panics in the decoder,
  no required dependencies. Runs on Cortex-M0 and up.
- **Robust decoding.** Streaming state machine that resynchronises after
  noise, optional per-frame clock calibration, and a repeat filter that
  turns a burst of repeats into one event per button press.
- **Checked against other implementations.** The encoder's output decodes
  identically in [rtl_433], and matches the waveform of the
  [NewRemoteSwitch] Arduino transmitter. The decoder agrees with rtl_433
  on real recordings of Proove, Nexa and KlikAanKlikUit devices (see
  [Testing](#testing)).

```toml
[dependencies]
ook433 = "0.1"
```

## Quick start

### Encoding

```rust
use ook433::{Timing, arctech::{Command, Frame, DEFAULT_REPEATS}};

let frame = Frame::new(0x123_4567, 0, false, Command::On).unwrap();

// Lazily, one pulse at a time (no buffer needed):
for pulse in frame.pulses(Timing::ARCTECH, DEFAULT_REPEATS) {
    // Drive the transmitter pin to `pulse.level` for `pulse.duration_us`.
    let _ = (pulse.level, pulse.duration_us);
}

// Or into a duration buffer for DMA / RMT / PIO (alternating high, low, …):
let mut buf = [0u16; 660];
let n = frame.encode_into(Timing::ARCTECH, DEFAULT_REPEATS, &mut buf).unwrap();
assert_eq!(n, 660);
```

With the `embedded-hal` feature, `hal::Transmitter` bit-bangs any pulse
iterator over an `OutputPin` and a `DelayNs`:

```rust,ignore
use ook433::hal::Transmitter;

let mut tx = Transmitter::new(pin, delay);
tx.send(frame.pulses(Timing::ARCTECH, DEFAULT_REPEATS))?;
```

### Decoding

Measure how long the receiver output stays at each level (e.g. the time
between GPIO edges) and feed it to the decoder:

```rust
use ook433::{Timing, arctech::{Command, Decoder, Frame, RepeatFilter}};

// One frame per button press; calibration tolerates off-nominal remotes.
let mut rx = RepeatFilter::new(Decoder::new(Timing::ARCTECH).with_calibration(true));

// Stand-in for a receiver: (level, duration) of each pulse of a 5-repeat burst.
let sent = Frame::new(42, 3, false, Command::Off).unwrap();
let edges = sent.pulses(Timing::ARCTECH, 5).map(|p| (p.level, p.duration_us));

for (level, duration_us) in edges {
    if let Some(frame) = rx.feed(level, duration_us) {
        // frame.id(), frame.unit(), frame.group(), frame.command(), …
        assert_eq!(frame, sent);
    }
}
```

Cheap receivers, super-regenerative ones (MX-RM-5V, XY-MK-5V) in
particular, split real pulses with short noise spikes. Put a `Debounce`
in front of the decoder to merge them back:

```rust
use ook433::{Debounce, Timing, arctech::{Decoder, RepeatFilter}};

let mut debounce = Debounce::new(80); // µs; about T / 3
let mut rx = RepeatFilter::new(Decoder::new(Timing::ARCTECH).with_calibration(true));

# let (level, duration_us) = (true, 250);
if let Some(frame) = debounce.feed(level, duration_us).and_then(|p| rx.feed_pulse(p)) {
    // …
# let _ = frame;
}
```

`Debounce`, `Decoder` and `RepeatFilter` are plain data with `&mut self`
methods, so they can live in an interrupt handler, an RTIC resource or an
Embassy task.

### PT2262 / EV1527

```rust
use ook433::pt2262::{Decoder, Frame, RepeatFilter, TypeB, DEFAULT_REPEATS};

// Address 1, channel 3, on: "0FFFFF0FFFFF". `T` varies between remotes;
// this one uses 434 µs.
let on = TypeB::new(1, 3, true).unwrap().frame();
let pulses = on.pulses(434, DEFAULT_REPEATS);

// The decoder measures `T` from each frame, so it needs no timing.
let mut rx = RepeatFilter::new(Decoder::new());
for pulse in pulses {
    if let Some(frame) = rx.feed_pulse(pulse) {
        assert_eq!(frame, "0FFF FF0F FFF F".parse::<Frame>().unwrap());
    }
}
assert_eq!(rx.decoder().last_t_us(), Some(434));
```

See the [`pt2262`](https://docs.rs/ook433/latest/ook433/pt2262/) module docs
for the frame and air format.

## Examples

| Example | What it does |
|---|---|
| [`examples/rp2040`](examples/rp2040) | Embassy on an RP2040 (e.g. Raspberry Pi Pico): sends ON/OFF every 5 s on GPIO16 and logs frames received on GPIO17 via defmt. A standalone crate: `cd examples/rp2040 && cargo run --release` (needs probe-rs). Also `--bin remote`, which logs presses from a physical remote with a `Frame::new(…)` line to replay them, and `--bin rx_test`, which scores reception of frames the board sends itself. |
| [`examples/capture_to_ook.rs`](examples/capture_to_ook.rs) | Turns a log from the RP2040 `capture` firmware (raw pulses from any 433 MHz OOK remote) into an rtl_433 `.ook` file, to identify unknown protocols with `rtl_433 -r` / `-A`. Prints the transmissions found and their pulse-width groups. `cargo run --example capture_to_ook -- [--gap-ms N] [--min-pulses N] <LOG\|-> <OUT.ook>` |
| [`examples/decode_capture.rs`](examples/decode_capture.rs) | Decodes a recorded capture on the host: rtl_433 `.ook` pulse files, or signed durations (`+250 -2500 …`). `cargo run --example decode_capture -- [--calibrate] [--all] <file\|->` |

To record a capture with an RTL-SDR, run
`rtl_433 -f 433.92M -w capture.ook` while pressing a button.

## The arctech protocol

### Frame

Bits are sent most significant first:

```text
 0                        25   26   27   28   31   32   35
├──────── transmitter id ──────┼────┼────┼── unit ──┼─ dim level ─┤
        26 bits                 group on/  4 bits     / extra bits
                                      off             (optional)
```

| Bits | Field | Notes |
|---|---|---|
| 26 | Transmitter id | Unique per remote; this is what receivers learn when paired. |
| 1 | Group | `1` = command applies to every unit paired with this id. |
| 1 | On/off | Replaced by the **dim marker** in absolute-dim frames. |
| 4 | Unit | Button/channel, as a raw 4-bit value (see [unit codes](#unit-codes)). |
| (4) | Dim level / extra | Present in 36-bit frames: the dim level `0..=15` if the dim marker was sent, otherwise device-specific extra bits. |

### Timing

Every symbol is a high pulse of one period `T` followed by a low pulse
whose length identifies the symbol. Each logical bit is sent as two
physical bits in opposite order (Manchester style).

```text
              1 char = T/2;  █ = carrier on,  _ = carrier off

sync          ██____________________                   T high, 10T low
logical 1     ██__________██__                         T, 5T, T, T
logical 0     ██__██__________                         T, T, T, 5T
dim marker    ██__██__                                 T, T, T, T
pause         ██________________ … ________________    T high, 40T low
```

| Parameter | Nominal (`Timing::ARCTECH`) | Seen in practice |
|---|---|---|
| `T` | 250 µs | 260–292 µs (median high pulse) on the tested devices |
| Long low | 5 `T` | |
| Sync low | 10 `T` | 10.44–10.5 `T` in other implementations |
| Pause | 40 `T` (≈10 ms) | |
| Repeats per press | 5 (`DEFAULT_REPEATS`) | 5–32 on the tested devices |

A transmission is `sync`, 32 or 36 logical bits, then `pause`, repeated.
One 32-bit frame takes about 80 ms.

### Unit codes

The 4-bit unit field goes out on air as is. How buttons map onto it varies
by brand, so `Frame::unit()` returns the raw value:

- The KlikAanKlikUit APA3-1500R sends units 0, 1, 2 for its button rows, and
  unit 0 with the group bit for "all off".
- Both Proove devices in the test recordings send unit 15, and the Nexa
  LMST-606 door sensor sends unit 9. rtl_433's Proove and Nexa decoders
  show this field with the bits inverted and split into channel and unit,
  so 15 appears there as "channel 0, unit 0".

### Dim frames and extra bits

- **Dim marker.** `Command::Dim(level)` frames replace the on/off bit with
  two short physical bits, as the NewRemoteSwitch library sends them.
  rtl_433's KlikAanKlikUit decoder expects two *long* bits there instead.
  The decoder accepts both forms. No dimmer has been tested yet.
- **Extra bits.** Some devices send 36-bit frames *without* a dim marker.
  The Nexa LMST-606 door sensor sends `ON` as 36 bits ending in `1010` and
  `OFF` as 32 bits. These decode as `Command::On`/`Off` with
  `Frame::extra() == Some(..)`, and `Frame::with_extra` builds them.

## Decoder tuning

| | Behaviour |
|---|---|
| `Decoder::new(timing)` | Fixed windows of `±tolerance_pct` (30 % by default) around each nominal duration. Tolerates large per-pulse jitter (±25 % tested). |
| `.with_calibration(true)` | Accepts a sync from any transmitter with `T` within ±50 % of nominal, estimates `T` from it and refines the estimate over the frame. Tolerates clocks from ≈130 to 370 µs, but less per-pulse jitter (≈±8 % tested with a 170–340 µs clock). |
| `RepeatFilter` | Reports a frame once it has been received twice (`with_min_repeats`) with copies ≤ 200 ms apart (`with_max_gap_us`), and suppresses the rest of the burst, including a held-down button. |

A frame completes on its closing pause, which can only be measured at the
next rising edge. If the line can stay silent after the last repeat, call
`feed(false, elapsed_us)` from a timeout.

## Cargo features

| Feature | Enables |
|---|---|
| `embedded-hal` | `hal::Transmitter`: blocking bit-banged transmission over `embedded-hal` 1.0 `OutputPin` + `DelayNs`. |
| `embedded-hal-async` | `hal::AsyncTransmitter`, using `embedded-hal-async` 1.0 `DelayNs`. Implies `embedded-hal`. |
| `defmt` | `defmt::Format` for all public types. |

None are enabled by default.

## Testing

```sh
cargo test --all-features
```

This runs the unit tests, the doc tests, and property tests that encode,
distort (jitter, clock drift, noise) and decode random frames.

The **interop tests** compare against independent implementations. They
need `rtl_433` and `g++` on `PATH`, plus reference material that is
downloaded at pinned commits rather than committed here (one source has no
license, the other is GPL-3.0):

```sh
scripts/fetch-interop.sh      # into target/interop
cargo test --test interop -- --nocapture
```

| Test | Checks |
|---|---|
| `rtl_433_decodes_our_frames` | rtl_433's Proove, Nexa and KlikAanKlikUit decoders decode 210 encoded frames identically at T = 250 and 270 µs. |
| `decodes_rtl_433_test_samples` | The decoder agrees with rtl_433's reference output on 15 real recordings from [rtl_433_tests]: two Proove devices, a Nexa LMST-606 door sensor and a KlikAanKlikUit APA3-1500R remote. |
| `newremoteswitch_encoder_matches` | NewRemoteSwitch's transmitter, compiled on the host with stubbed Arduino I/O, emits the same symbol sequence as the encoder, and the decoder reads its waveform back. |
| `rtl_433_dim_frames` | Records the dim-marker difference and checks dim levels against rtl_433. |
| `rtl_433_decodes_our_pt2262_frames` | rtl_433's Generic-Remote decoder decodes 75 encoded PT2262 frames (all type B commands, other tri-state codes and binary EV1527-style codes) identically at T = 434 and 464 µs. |

`tests/pt2262.rs` also decodes a recording of a real type B remote
(`tests/recordings/pt2262-type-b.ook`, made with the RP2040 `capture`
example) and needs no tools.

If a prerequisite is missing, these tests print `SKIPPED` and pass. Set
`OOK433_INTEROP_REQUIRED=1` to make them fail instead, as CI does.

## Minimum supported Rust version

The library requires Rust 1.85 (edition 2024).

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <https://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or <https://opensource.org/licenses/MIT>)

at your option.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally
submitted for inclusion in the work by you, as defined in the Apache-2.0
license, shall be dual licensed as above, without any additional terms or
conditions.

[rtl_433]: https://github.com/merbanan/rtl_433
[rtl_433_tests]: https://github.com/merbanan/rtl_433_tests
[NewRemoteSwitch]: https://github.com/1technophile/NewRemoteSwitch
