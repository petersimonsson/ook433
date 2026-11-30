# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `pt2262` module for the fixed-code PT2262 / EV1527 protocol (rc-switch
  protocol 1): `Frame` with tri-state symbols (`Trit`, parsing and
  display such as `0FFFFF0FFFFF`), the rc-switch type B layout (`TypeB`),
  a lazy `Encoder` and `encode_into`, a `Decoder` that measures `T` from
  each frame (`last_t_us`), and a `RepeatFilter`. Checked against
  rtl_433's Generic-Remote decoder and a recording of a real remote.
- `Debounce`: protocol-independent pulse filter that merges noise spikes
  shorter than a threshold back into the pulse they interrupted, for
  super-regenerative receivers such as the MX-RM-5V. Verified on hardware
  with a Nexa-compatible remote.
- RP2040 examples: `remote` (logs presses from a physical remote with a
  `Frame::new(…)` line to replay them) and `rx_test` (scores the receive
  path against frames the board sends itself).
- Protocol discovery without an SDR: the RP2040 `capture` example streams
  raw debounced pulses over defmt, and the `capture_to_ook` example turns
  the log into an rtl_433 `.ook` file and summarises the pulse widths.

### Changed

- The RP2040 example debounces the receiver output before decoding.

## [0.1.0] - 2026-11-29

First release. `no_std`, allocation-free and free of `unsafe`, with no
required dependencies; MSRV 1.85.

### Added

- `arctech` module for the self-learning protocol used by Nexa, Proove,
  Anslut, KlikAanKlikUit (new style), HomeEasy, Intertechno and others:
  - `Frame`: validated frame with a 26-bit transmitter id, group bit, 4-bit
    unit and `Command::On` / `Off` / `Dim(level)`. Device-specific extra
    bits in 36-bit frames are supported through `Frame::with_extra` and
    `Frame::extra`. Raw bit conversion with `Frame::to_bits` and
    `Frame::from_bits`.
  - Encoding: `Frame::pulses` yields pulses lazily (`Encoder`),
    `Frame::encode_into` fills a duration buffer for DMA, RMT or PIO, and
    `Frame::symbols` yields the symbol sequence.
  - `Decoder`: streaming pulse-to-frame state machine that resynchronises
    after noise, with optional per-frame clock calibration
    (`with_calibration`) for transmitters whose `T` is within ±50 % of
    nominal. Accepts the dim marker both as two short physical bits
    (NewRemoteSwitch) and as two long ones (rtl_433).
  - `RepeatFilter`: turns a burst of repeats into one frame per button
    press, with a configurable minimum repeat count and maximum gap.
- `Pulse` and `Timing`, with nominal protocol timing in `Timing::ARCTECH`
  (`T` = 250 µs).
- `embedded-hal` feature: `hal::Transmitter`, a blocking bit-banged
  transmitter over `embedded-hal` 1.0 `OutputPin` and `DelayNs`.
- `embedded-hal-async` feature: `hal::AsyncTransmitter`, using
  `embedded-hal-async` 1.0 `DelayNs`.
- `defmt` feature: `defmt::Format` for all public types.
- Examples: `decode_capture`, which decodes rtl_433 `.ook` files or signed
  duration lists on the host, and a standalone Embassy example for the
  RP2040 in the repository.
- Interop tests against rtl_433, real recordings from rtl_433_tests and
  the NewRemoteSwitch Arduino library.

[0.1.0]: https://crates.io/crates/ook433/0.1.0
