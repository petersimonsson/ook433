//! Decode Nexa frames from a recorded pulse capture.
//!
//! ```text
//! cargo run --example decode_capture -- [--calibrate] [--all] <FILE|->
//! ```
//!
//! Accepted input (comments start with `;` or `#`):
//!
//! * rtl_433 OOK pulse data (`rtl_433 -w capture.ook`, or `-W`): one
//!   `<high_us> <low_us>` pair per line.
//! * Signed durations, any number per line: `+250 -2500 +250 -1250 …`
//!   (positive = high, negative = low).
//!
//! By default each button press is printed once (via `RepeatFilter`);
//! `--all` prints every decoded repeat. `--calibrate` enables per-frame
//! clock calibration.

use std::io::{self, BufRead, BufReader, Read, Write};
use std::process::ExitCode;

use rcswitch::nexa::{Command, Decoder, NexaFrame, RepeatFilter};
use rcswitch::{Pulse, Timing};

fn parse_line(line: &str, out: &mut Vec<Pulse>) -> Result<(), String> {
    let line = line.trim();
    if line.is_empty() || line.starts_with(';') || line.starts_with('#') {
        return Ok(());
    }
    let tokens: Vec<&str> = line.split_whitespace().collect();
    let num = |t: &str| {
        t.parse::<i64>()
            .map_err(|e| format!("bad number {t:?}: {e}"))
    };

    if tokens
        .iter()
        .any(|t| t.starts_with('+') || t.starts_with('-'))
    {
        for t in tokens {
            let v = num(t)?;
            let duration_us =
                u32::try_from(v.unsigned_abs()).map_err(|_| format!("{t} too large"))?;
            out.push(Pulse {
                level: v > 0,
                duration_us,
            });
        }
    } else {
        let [high, low] = tokens[..] else {
            return Err(format!("expected `<high> <low>`, got {line:?}"));
        };
        for (level, t) in [(true, high), (false, low)] {
            let duration_us = u32::try_from(num(t)?).map_err(|_| format!("{t} out of range"))?;
            out.push(Pulse { level, duration_us });
        }
    }
    Ok(())
}

fn describe(f: &NexaFrame) -> String {
    let cmd = match f.command() {
        Command::On => "on".to_string(),
        Command::Off => "off".to_string(),
        Command::Dim(level) => format!("dim {level}/15"),
    };
    let extra = f
        .extra()
        .map_or(String::new(), |x| format!(" extra={x:#06b}"));
    format!(
        "id=0x{:07x} unit={:<2} group={} {cmd}{extra}",
        f.id(),
        f.unit(),
        if f.group() { 1 } else { 0 },
    )
}

fn median(mut v: Vec<u32>) -> Option<u32> {
    v.sort_unstable();
    v.get(v.len() / 2).copied()
}

fn main() -> ExitCode {
    let mut calibrate = false;
    let mut all = false;
    let mut path = None;
    for arg in std::env::args().skip(1) {
        match arg.as_str() {
            "--calibrate" => calibrate = true,
            "--all" => all = true,
            "-h" | "--help" => {
                eprintln!("usage: decode_capture [--calibrate] [--all] <FILE|->");
                return ExitCode::SUCCESS;
            }
            _ if path.is_none() => path = Some(arg),
            _ => {
                eprintln!("unexpected argument {arg:?}");
                return ExitCode::FAILURE;
            }
        }
    }
    let Some(path) = path else {
        eprintln!("usage: decode_capture [--calibrate] [--all] <FILE|->");
        return ExitCode::FAILURE;
    };

    let input: Box<dyn Read> = if path == "-" {
        Box::new(io::stdin())
    } else {
        match std::fs::File::open(&path) {
            Ok(f) => Box::new(f),
            Err(e) => {
                eprintln!("{path}: {e}");
                return ExitCode::FAILURE;
            }
        }
    };

    let mut pulses = Vec::new();
    for (n, line) in BufReader::new(input).lines().enumerate() {
        let parsed = line
            .map_err(|e| e.to_string())
            .and_then(|l| parse_line(&l, &mut pulses));
        if let Err(e) = parsed {
            eprintln!("{path}:{}: {e}", n + 1);
            return ExitCode::FAILURE;
        }
    }

    let decoder = Decoder::new(Timing::NEXA).with_calibration(calibrate);
    let mut filter = RepeatFilter::new(decoder.clone());
    let mut decoder = decoder;
    let mut elapsed_us: u64 = 0;
    let mut count = 0;
    let mut stdout = io::stdout().lock();
    // Captures often end on the last high; a final long low completes a
    // trailing frame (and is ignored after a low).
    for p in pulses.iter().copied().chain([Pulse::low(u32::MAX)]) {
        let frame = if all {
            decoder.feed_pulse(p)
        } else {
            filter.feed_pulse(p)
        };
        if let Some(f) = frame {
            count += 1;
            // Timestamp = end of the frame's last bit (start of its pause).
            let line = format!("{:>10.3} ms  {}", elapsed_us as f64 / 1000.0, describe(&f));
            if writeln!(stdout, "{line}").is_err() {
                return ExitCode::SUCCESS; // e.g. closed pipe
            }
        }
        elapsed_us += p.duration_us as u64;
    }

    let highs: Vec<u32> = pulses
        .iter()
        .filter(|p| p.level)
        .map(|p| p.duration_us)
        .collect();
    eprintln!(
        "{} pulses, {} frame(s){}; median high {} µs",
        pulses.len(),
        count,
        if all { "" } else { " (repeats merged)" },
        median(highs).map_or("-".into(), |m| m.to_string()),
    );
    ExitCode::SUCCESS
}
