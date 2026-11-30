//! Differential tests against independent implementations.
//!
//! * rtl_433 decodes waveforms produced by our encoder.
//! * Our decoder decodes real recordings from rtl_433_tests and must agree
//!   with the JSON rtl_433 produced for them.
//! * rtl_433 decodes PT2262 waveforms produced by our encoder.
//! * NewRemoteSwitch's transmitter (compiled on the host with stubbed
//!   Arduino I/O) produces the same symbol sequence as our encoder.
//!
//! Prerequisites: `rtl_433` and `g++` on PATH, and the reference material
//! from `scripts/fetch-interop.sh` (in `target/interop`, or the directory in
//! `OOK433_INTEROP_DIR`). Tests whose prerequisites are missing are
//! skipped with a message, unless `OOK433_INTEROP_REQUIRED=1` is set
//! (as in CI), in which case they fail.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command as Cmd;

use ook433::arctech::{Command, Decoder, Frame, ID_MAX, Symbol};
use ook433::pt2262;
use ook433::{Pulse, Timing};
use serde_json::{Value, json};

// ---------------------------------------------------------------------------
// Environment

fn interop_dir() -> PathBuf {
    std::env::var_os("OOK433_INTEROP_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("target/interop"))
}

fn tmp_dir(name: &str) -> PathBuf {
    let d = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("interop")
        .join(name);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Returns `false` (after printing why) if a prerequisite is missing, or
/// panics if prerequisites are required.
fn require(ok: bool, what: &str) -> bool {
    if !ok {
        let msg = format!("{what} not available (see tests/interop.rs header)");
        if std::env::var_os("OOK433_INTEROP_REQUIRED").is_some_and(|v| v == "1") {
            panic!("{msg}");
        }
        eprintln!("SKIPPED: {msg}");
    }
    ok
}

fn has_tool(cmd: &str, arg: &str) -> bool {
    Cmd::new(cmd).arg(arg).output().is_ok()
}

// ---------------------------------------------------------------------------
// rtl_433 OOK pulse files

fn write_ook(path: &Path, bursts: &[Vec<Pulse>]) {
    let mut s = String::from(";pulse data\n;version 1\n;timescale 1us\n");
    for burst in bursts {
        assert!(
            burst.len() % 2 == 0 && burst[0].level,
            "bursts are high/low pairs"
        );
        writeln!(s, ";ook {} pulses\n;freq1 433920000", burst.len() / 2).unwrap();
        for pair in burst.chunks(2) {
            writeln!(s, "{} {}", pair[0].duration_us, pair[1].duration_us).unwrap();
        }
        s.push_str(";end\n");
    }
    std::fs::write(path, s).unwrap();
}

fn read_ook(path: &Path) -> Vec<Pulse> {
    let text = std::fs::read_to_string(path).unwrap();
    let mut out = Vec::new();
    for line in text
        .lines()
        .filter(|l| !l.starts_with(';') && !l.trim().is_empty())
    {
        let mut it = line.split_whitespace().map(|t| t.parse::<u32>().unwrap());
        let (high, low) = (it.next().unwrap(), it.next().unwrap());
        out.extend([Pulse::high(high), Pulse::low(low)]);
    }
    out
}

/// Runs rtl_433 with one decoder on `file`, returning its JSON events.
fn rtl_433_json(file: &Path, decoder: u32) -> Vec<Value> {
    let out = Cmd::new("rtl_433")
        .args(["-R", &decoder.to_string(), "-F", "json", "-r"])
        .arg(file)
        .output()
        .expect("run rtl_433");
    assert!(
        out.status.success(),
        "rtl_433 failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    parse_json_lines(&String::from_utf8(out.stdout).unwrap())
}

fn parse_json_lines(s: &str) -> Vec<Value> {
    s.lines()
        .filter(|l| l.starts_with('{'))
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}

// ---------------------------------------------------------------------------
// Field mapping between Frame and rtl_433 models

/// rtl_433 decoder numbers.
const R_NEWKAKU: u32 = 15;
const R_PROOVE: u32 = 51;
const R_NEXA: u32 = 96;
const R_GENERIC_REMOTE: u32 = 30;

/// `frame` as rtl_433 reports it for `model` (without the `time` field).
fn expected_json(model: &str, frame: &Frame) -> Value {
    let on = !matches!(frame.command(), Command::Off);
    match model {
        // Channel and unit are the two halves of the 4-bit unit field,
        // inverted.
        "Proove-Security" | "Nexa-Security" => json!({
            "model": model,
            "id": frame.id(),
            "channel": (!frame.unit() >> 2) & 3,
            "state": if on { "ON" } else { "OFF" },
            "unit": !frame.unit() & 3,
            "group": frame.group() as u8,
        }),
        "KlikAanKlikUit-Switch" => {
            // rtl_433 reports the trailing 4 bits as `dim_value` whether
            // or not the dim marker was present.
            let (dim, level) = match frame.command() {
                Command::Dim(level) => ("Yes", level),
                _ => ("No", frame.extra().unwrap_or(0)),
            };
            json!({
                "model": model,
                "id": frame.id(),
                "unit": frame.unit(),
                "group_call": if frame.group() { "Yes" } else { "No" },
                "command": if on { "On" } else { "Off" },
                "dim": dim,
                "dim_value": level,
            })
        }
        _ => panic!("unexpected model {model}"),
    }
}

fn without_time(mut v: Value) -> Value {
    v.as_object_mut().unwrap().remove("time");
    v
}

/// Deterministic pseudo-random frames plus edge cases.
fn test_frames(with_dim: bool) -> Vec<Frame> {
    let mut frames = Vec::new();
    for id in [0, 1, ID_MAX, 0x155_5555, 0x2AA_AAAA] {
        for unit in 0..=15 {
            for group in [false, true] {
                frames.push((
                    id,
                    unit,
                    group,
                    if unit % 2 == 0 {
                        Command::On
                    } else {
                        Command::Off
                    },
                    None,
                ));
            }
        }
    }
    let mut x: u64 = 0x9E37_79B9_7F4A_7C15;
    for _ in 0..100 {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        let cmd = match (x >> 40) % if with_dim { 3 } else { 2 } {
            0 => Command::On,
            1 => Command::Off,
            _ => Command::Dim(((x >> 50) & 15) as u8),
        };
        let extra = ((x >> 54) & 1 == 1).then_some(((x >> 58) & 15) as u8);
        frames.push((
            (x as u32) & ID_MAX,
            ((x >> 32) & 15) as u8,
            (x >> 36) & 1 == 1,
            cmd,
            extra,
        ));
    }
    frames
        .into_iter()
        .map(|(id, unit, group, cmd, extra)| {
            let f = Frame::new(id, unit, group, cmd).unwrap();
            match extra {
                Some(x) if !f.is_dim() => f.with_extra(x).unwrap(),
                _ => f,
            }
        })
        .collect()
}

/// Replaces the encoder's short/short dim marker with long/long, the form
/// rtl_433's KlikAanKlikUit decoder expects.
fn with_alt_dim_marker(frame: &Frame, timing: Timing, repeats: u8) -> Vec<Pulse> {
    let mut pulses: Vec<Pulse> = frame.pulses(timing, repeats).collect();
    let per_frame = frame.pulse_count(1);
    // Pulse index of the marker's first low: sync (2) + 2 pulses per
    // physical bit, low is the second of each pair.
    let first_low = 2 + 2 * (2 * Frame::DIM_MARKER_INDEX as usize) + 1;
    for r in 0..repeats as usize {
        for i in [first_low, first_low + 2] {
            let p = &mut pulses[r * per_frame + i];
            assert_eq!(*p, Pulse::low(timing.short_us()));
            *p = Pulse::low(timing.long_us());
        }
    }
    pulses
}

// ---------------------------------------------------------------------------
// rtl_433 decodes our encoder's output

#[test]
fn rtl_433_decodes_our_frames() {
    if !require(has_tool("rtl_433", "-V"), "rtl_433") {
        return;
    }
    let dir = tmp_dir("encode");
    let frames = test_frames(false);
    assert!(frames.iter().filter(|f| f.extra().is_some()).count() > 20);
    const REPEATS: u8 = 2;

    for t_us in [250, 270] {
        let timing = Timing {
            t_us,
            ..Timing::ARCTECH
        };
        let file = dir.join(format!("frames-{t_us}us.ook"));
        let bursts: Vec<Vec<Pulse>> = frames
            .iter()
            .map(|f| f.pulses(timing, REPEATS).collect())
            .collect();
        write_ook(&file, &bursts);

        for (decoder, model) in [
            (R_PROOVE, "Proove-Security"),
            (R_NEXA, "Nexa-Security"),
            (R_NEWKAKU, "KlikAanKlikUit-Switch"),
        ] {
            let got: Vec<Value> = rtl_433_json(&file, decoder)
                .into_iter()
                .map(without_time)
                .collect();
            // rtl_433's Proove decoder only accepts 32-bit frames.
            let want: Vec<Value> = frames
                .iter()
                .filter(|f| decoder != R_PROOVE || f.bit_len() == Frame::BITS)
                .flat_map(|f| std::iter::repeat_n(expected_json(model, f), REPEATS as usize))
                .collect();
            assert_eq!(got.len(), want.len(), "{model} at T={t_us}: event count");
            for (i, (g, w)) in got.iter().zip(&want).enumerate() {
                assert_eq!(g, w, "{model} at T={t_us}: event {i}");
            }
        }
    }
}

#[test]
fn rtl_433_dim_frames() {
    if !require(has_tool("rtl_433", "-V"), "rtl_433") {
        return;
    }
    let dir = tmp_dir("dim");
    let frames: Vec<Frame> = test_frames(true)
        .into_iter()
        .filter(|f| f.is_dim())
        .collect();
    assert!(frames.len() > 20);
    let timing = Timing::ARCTECH;

    // Our canonical marker (short, short; as NewRemoteSwitch sends) is not
    // understood by rtl_433's KlikAanKlikUit decoder, which expects
    // long, long. Document that rather than silently differ.
    let file = dir.join("canonical.ook");
    let bursts: Vec<_> = frames
        .iter()
        .map(|f| f.pulses(timing, 1).collect())
        .collect();
    write_ook(&file, &bursts);
    assert!(
        rtl_433_json(&file, R_NEWKAKU).is_empty(),
        "rtl_433 now decodes short/short dim markers"
    );

    // With the long/long marker rtl_433 decodes them, and must agree on the
    // id, unit, group and dim level; our decoder accepts that form too.
    let file = dir.join("alt-marker.ook");
    let bursts: Vec<_> = frames
        .iter()
        .map(|f| with_alt_dim_marker(f, timing, 1))
        .collect();
    write_ook(&file, &bursts);
    let got: Vec<Value> = rtl_433_json(&file, R_NEWKAKU)
        .into_iter()
        .map(without_time)
        .collect();
    let want: Vec<Value> = frames
        .iter()
        .map(|f| expected_json("KlikAanKlikUit-Switch", f))
        .collect();
    assert_eq!(got, want);

    let ours: Vec<Frame> = Decoder::new(timing).decode(bursts.concat()).collect();
    assert_eq!(ours, frames);
}

// ---------------------------------------------------------------------------
// Our decoder on real recordings

#[test]
fn decodes_rtl_433_test_samples() {
    let samples_dir = interop_dir().join("rtl_433_tests");
    if !require(has_tool("rtl_433", "-V"), "rtl_433")
        || !require(samples_dir.is_dir(), "rtl_433_tests samples")
    {
        return;
    }
    let out_dir = tmp_dir("samples");
    let mut samples: Vec<PathBuf> = walk(&samples_dir)
        .into_iter()
        .filter(|p| p.extension().is_some_and(|e| e == "cu8"))
        .collect();
    samples.sort();
    assert!(
        !samples.is_empty(),
        "no .cu8 files in {}",
        samples_dir.display()
    );

    let mut report = String::new();
    for cu8 in &samples {
        let name = cu8
            .strip_prefix(&samples_dir)
            .unwrap()
            .display()
            .to_string();
        // Pulses as rtl_433's own demodulator sees them.
        let ook = out_dir.join(name.replace('/', "_")).with_extension("ook");
        let _ = std::fs::remove_file(&ook);
        let status = Cmd::new("rtl_433")
            .args(["-R", &R_PROOVE.to_string(), "-F", "null", "-r"])
            .arg(cu8)
            .arg("-w")
            .arg(&ook)
            .output()
            .unwrap();
        assert!(status.status.success(), "{name}: rtl_433 conversion failed");
        let pulses = read_ook(&ook);

        let reference: Vec<Value> =
            parse_json_lines(&std::fs::read_to_string(cu8.with_extension("json")).unwrap())
                .into_iter()
                .map(without_time)
                .collect();
        assert!(!reference.is_empty(), "{name}: empty reference");

        for calibrate in [false, true] {
            let ours: Vec<Frame> = Decoder::new(Timing::ARCTECH)
                .with_calibration(calibrate)
                .decode(pulses.iter().copied())
                .collect();
            let ours: Vec<Value> = ours
                .iter()
                .map(|f| expected_json(reference[0]["model"].as_str().unwrap(), f))
                .collect();
            assert_eq!(ours, reference, "{name} (calibrate={calibrate})");
        }
        writeln!(
            report,
            "  {name}: {} frames, {}",
            reference.len(),
            reference[0]
        )
        .unwrap();
    }
    eprintln!(
        "decoded {} real recordings identically to rtl_433:\n{report}",
        samples.len()
    );
}

fn walk(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    for e in std::fs::read_dir(dir).unwrap() {
        let p = e.unwrap().path();
        if p.is_dir() {
            out.extend(walk(&p));
        } else {
            out.push(p);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// NewRemoteSwitch's encoder vs ours

const ARDUINO_STUB: &str = r#"
#pragma once
#include <stdint.h>
typedef uint8_t byte;
typedef bool boolean;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t, uint8_t);
void delayMicroseconds(unsigned int);
"#;

/// Records the pin waveform and prints it as signed durations.
const HARNESS: &str = r#"
#include "Arduino.h"
#include "NewRemoteTransmitter.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

static int level = 0;
static long long acc = 0;
static void flush() { if (acc) printf("%c%lld\n", level ? '+' : '-', acc); acc = 0; }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t v) { if (v != level) { flush(); level = v; } }
void delayMicroseconds(unsigned int us) { acc += us; }

// harness <address> <period_us> unit <u> <on> | group <on> | dim <u> <level> | groupdim <level>
int main(int argc, char **argv) {
    if (argc < 4) return 2;
    NewRemoteTransmitter tx(strtoul(argv[1], 0, 0), 0, atoi(argv[2]), 1); // 2^1 = 2 transmissions
    const char *cmd = argv[3];
    if (!strcmp(cmd, "unit") && argc == 6) tx.sendUnit(atoi(argv[4]), atoi(argv[5]));
    else if (!strcmp(cmd, "group") && argc == 5) tx.sendGroup(atoi(argv[4]));
    else if (!strcmp(cmd, "dim") && argc == 6) tx.sendDim(atoi(argv[4]), atoi(argv[5]));
    else if (!strcmp(cmd, "groupdim") && argc == 5) tx.sendGroupDim(atoi(argv[4]));
    else return 2;
    flush();
    return 0;
}
"#;

fn build_harness(src: &Path) -> PathBuf {
    let dir = tmp_dir("newremoteswitch");
    std::fs::write(dir.join("Arduino.h"), ARDUINO_STUB).unwrap();
    std::fs::write(dir.join("harness.cpp"), HARNESS).unwrap();
    let exe = dir.join("harness");
    let out = Cmd::new("g++")
        .args(["-std=c++11", "-O1", "-w", "-o"])
        .arg(&exe)
        .arg("-I")
        .arg(&dir)
        .arg("-I")
        .arg(src)
        .arg(dir.join("harness.cpp"))
        .arg(src.join("NewRemoteTransmitter.cpp"))
        .output()
        .expect("run g++");
    assert!(
        out.status.success(),
        "g++ failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    exe
}

/// Waveform NewRemoteSwitch emits for `frame`, if it can express it.
fn newremoteswitch_pulses(exe: &Path, frame: &Frame, period_us: u16) -> Option<Vec<Pulse>> {
    let unit = frame.unit().to_string();
    let args: Vec<String> = match (frame.group(), frame.command()) {
        // NewRemoteSwitch cannot send extra bits, and always sends unit 0
        // with the group bit.
        _ if frame.extra().is_some() => return None,
        (true, _) if frame.unit() != 0 => return None,
        (true, Command::Dim(l)) => vec!["groupdim".into(), l.to_string()],
        (true, c) => vec!["group".into(), ((c == Command::On) as u8).to_string()],
        (false, Command::Dim(l)) => vec!["dim".into(), unit, l.to_string()],
        (false, c) => vec!["unit".into(), unit, ((c == Command::On) as u8).to_string()],
    };
    let out = Cmd::new(exe)
        .arg(frame.id().to_string())
        .arg(period_us.to_string())
        .args(&args)
        .output()
        .unwrap();
    assert!(out.status.success(), "harness {args:?} failed");
    let mut pulses: Vec<Pulse> = String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .map(|l| {
            let v: i64 = l.parse().unwrap();
            Pulse {
                level: v > 0,
                duration_us: v.unsigned_abs() as u32,
            }
        })
        .collect();
    // The final stop-pulse low is only flushed as a duration of the last
    // delay; nothing follows it, so it is complete.
    assert!(pulses.first().is_some_and(|p| p.level) && pulses.last().is_some_and(|p| !p.level));
    pulses.shrink_to_fit();
    Some(pulses)
}

#[test]
fn newremoteswitch_encoder_matches() {
    let src = interop_dir().join("NewRemoteSwitch");
    if !require(has_tool("g++", "--version"), "g++")
        || !require(
            src.join("NewRemoteTransmitter.cpp").is_file(),
            "NewRemoteSwitch source",
        )
    {
        return;
    }
    let exe = build_harness(&src);
    let period: u16 = 260; // NewRemoteSwitch's default
    let timing = Timing {
        t_us: period,
        ..Timing::ARCTECH
    };

    let mut compared = 0;
    for frame in test_frames(true) {
        let Some(theirs) = newremoteswitch_pulses(&exe, &frame, period) else {
            continue;
        };
        // Same symbol sequence. Exact durations differ only in the sync
        // (NewRemoteSwitch: 10.5T, ours: 10T).
        let classified: Vec<Option<Symbol>> = theirs
            .chunks(2)
            .map(|p| {
                assert_eq!(p[0], Pulse::high(period as u32), "{frame:?}: high width");
                Symbol::classify_low(p[1].duration_us, &timing)
            })
            .collect();
        let ours: Vec<Option<Symbol>> = frame.symbols().chain(frame.symbols()).map(Some).collect();
        assert_eq!(classified, ours, "{frame:?}: symbol sequence");

        // And our decoder reads their waveform back.
        let decoded: Vec<Frame> = Decoder::new(Timing::ARCTECH).decode(theirs).collect();
        assert_eq!(decoded, [frame, frame], "{frame:?}: decode");
        compared += 1;
    }
    assert!(compared > 100, "only {compared} frames compared");
    eprintln!("{compared} frames: NewRemoteSwitch and ook433 waveforms agree");
}

// ---------------------------------------------------------------------------
// rtl_433 decodes our PT2262 encoder's output

/// `frame` as rtl_433's Generic-Remote decoder reports it.
fn generic_remote_json(frame: &pt2262::Frame) -> Value {
    let bits = frame.bits();
    let tristate: String = (0..12)
        .map(|i| match (bits >> (22 - 2 * i)) & 0b11 {
            0b00 => '0',
            0b11 => '1',
            0b01 => 'Z',
            _ => 'X',
        })
        .collect();
    json!({
        "model": "Generic-Remote",
        "id": bits >> 8,
        "cmd": bits & 0xff,
        "tristate": tristate,
    })
}

#[test]
fn rtl_433_decodes_our_pt2262_frames() {
    if !require(has_tool("rtl_433", "-V"), "rtl_433") {
        return;
    }
    let dir = tmp_dir("pt2262");
    let mut frames: Vec<pt2262::Frame> = Vec::new();
    for address in 1..=4 {
        for channel in 1..=4 {
            for on in [false, true] {
                frames.push(pt2262::TypeB::new(address, channel, on).unwrap().frame());
            }
        }
    }
    // rtl_433 rejects the all-zero code, so it is left out.
    for s in ["0FFFFFFFFFF1", "111111111111", "F0F01F1F0FF1"] {
        frames.push(s.parse().unwrap());
    }
    // Binary (EV1527-style) codes, spread over the 24-bit range.
    let mut x: u32 = 0x9E37_79B9;
    for _ in 0..40 {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        frames.push(pt2262::Frame::from_bits(x & pt2262::Frame::MAX).unwrap());
    }
    const REPEATS: u8 = 3;

    // rtl_433's decoder has fixed windows (long pulse 1404 ± 200 µs), so it
    // only accepts T of about 400–535 µs: test the recorded remote's T and
    // rtl_433's nominal one.
    for t_us in [434, 464] {
        let file = dir.join(format!("frames-{t_us}us.ook"));
        let bursts: Vec<Vec<Pulse>> = frames
            .iter()
            .map(|f| f.pulses(t_us, REPEATS).collect())
            .collect();
        write_ook(&file, &bursts);
        let got: Vec<Value> = rtl_433_json(&file, R_GENERIC_REMOTE)
            .into_iter()
            .map(without_time)
            .collect();
        let want: Vec<Value> = frames
            .iter()
            .flat_map(|f| std::iter::repeat_n(generic_remote_json(f), REPEATS as usize))
            .collect();
        assert_eq!(got.len(), want.len(), "T={t_us}: event count");
        for (i, (g, w)) in got.iter().zip(&want).enumerate() {
            assert_eq!(g, w, "T={t_us}: event {i}");
        }
    }
}
