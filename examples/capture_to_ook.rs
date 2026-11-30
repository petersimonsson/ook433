//! Turn a capture from the RP2040 `capture` firmware into an rtl_433 OOK
//! pulse file, to identify an unknown protocol.
//!
//! ```text
//! cargo run --example capture_to_ook -- [--gap-ms N] [--min-pulses N] <LOG|-> <OUT.ook>
//! rtl_433 -r OUT.ook                # known protocol? rtl_433 names it
//! rtl_433 -A -r OUT.ook             # otherwise: timing analysis, flex decoder hint
//! cargo run --example decode_capture -- --calibrate OUT.ook   # arctech
//! ```
//!
//! `LOG` is the probe-rs output of `cargo run --release --bin capture`: the
//! `P <seq> [durations]` lines are read and everything else is ignored.
//!
//! The stream is split into transmissions at every low of at least
//! `--gap-ms` (default 20 ms, longer than the gaps between repeats of
//! typical remotes, so a whole button press stays together), and at lost
//! log lines. Transmissions with fewer than `--min-pulses` (default 24)
//! pulses are noise and dropped. A summary of the transmissions and of the
//! pulse widths in them goes to stderr.

use std::fmt::Write as _;
use std::io::{self, Read};
use std::process::ExitCode;

struct Args {
    gap_us: u32,
    min_pulses: usize,
    input: String,
    output: String,
}

fn parse_args() -> Result<Args, String> {
    let mut gap_us = 20_000;
    let mut min_pulses = 24;
    let mut positional = Vec::new();
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut value = |name: &str| {
            it.next()
                .ok_or(format!("{name} needs a value"))?
                .parse::<u32>()
                .map_err(|e| format!("{name}: {e}"))
        };
        match a.as_str() {
            "--gap-ms" => gap_us = value("--gap-ms")?.saturating_mul(1000),
            "--min-pulses" => min_pulses = value("--min-pulses")? as usize,
            "-h" | "--help" => return Err(String::new()),
            _ if a.starts_with("--") => return Err(format!("unknown option {a}")),
            _ => positional.push(a),
        }
    }
    let [input, output] = <[String; 2]>::try_from(positional)
        .map_err(|_| "expected <LOG|-> <OUT.ook>".to_string())?;
    Ok(Args {
        gap_us,
        min_pulses,
        input,
        output,
    })
}

/// One `P` line: batch sequence number and signed durations.
fn parse_batch(line: &str) -> Option<Result<(u32, Vec<i64>), String>> {
    let rest = &line[line.find("P ")? + 2..];
    let (seq, rest) = rest.split_once(' ')?;
    let seq = seq.parse::<u32>().ok()?;
    let list = rest.strip_prefix('[')?;
    let list = &list[..list.find(']')?];
    let values = list
        .split(',')
        .map(str::trim)
        .filter(|t| !t.is_empty())
        .map(|t| {
            t.parse::<i64>()
                .map_err(|e| format!("bad duration {t:?}: {e}"))
        })
        .collect::<Result<Vec<_>, _>>();
    Some(values.map(|v| (seq, v)))
}

/// A transmission: alternating high/low durations, starting high, ending
/// with the low that ended it.
struct Package {
    start_us: u64,
    pulses: Vec<u32>,
}

/// Splits the pulse stream into packages.
struct Splitter {
    gap_us: u32,
    now_us: u64,
    cur: Option<Package>,
    done: Vec<Package>,
}

impl Splitter {
    fn feed(&mut self, d: i64) {
        let high = d > 0;
        let us = u32::try_from(d.unsigned_abs()).unwrap_or(u32::MAX);
        let start_us = self.now_us;
        self.now_us += u64::from(us);
        match (&mut self.cur, high) {
            // A package starts with a high.
            (None, false) => {}
            (None, true) => {
                self.cur = Some(Package {
                    start_us,
                    pulses: vec![us],
                })
            }
            (Some(p), _) => {
                p.pulses.push(us);
                if !high && us >= self.gap_us {
                    self.end();
                }
            }
        }
    }

    /// Ends the current package (at a long gap or lost data).
    fn end(&mut self) {
        if let Some(mut p) = self.cur.take() {
            if p.pulses.len() % 2 == 1 {
                // Ended on a high (lost data): close it with a gap.
                p.pulses.push(self.gap_us);
            }
            self.done.push(p);
        }
    }
}

/// A group of similar durations: (count, mean, min, max).
type Cluster = (usize, u32, u32, u32);

/// Finds the durations that occur often. Durations are put in bins 5 %
/// wide (on a log scale); bins holding at least `min_count` of them are
/// kept, and runs of kept bins (allowing one empty bin between) form a
/// group. Scattered noise falls in sparse bins and is left out. Returns
/// the groups shortest first, and how many durations were left out.
fn clusters(v: &[u32], min_count: usize) -> (Vec<Cluster>, usize) {
    use std::collections::BTreeMap;
    let bin = |d: u32| (f64::from(d.max(1)).ln() / 1.05f64.ln()) as i64;
    let mut bins: BTreeMap<i64, Vec<u32>> = BTreeMap::new();
    for &d in v {
        bins.entry(bin(d)).or_default().push(d);
    }
    let mut groups: Vec<(i64, Vec<u32>)> = Vec::new();
    for (b, ds) in bins {
        if ds.len() < min_count {
            continue;
        }
        match groups.last_mut() {
            Some((last, g)) if b - *last <= 2 => {
                g.extend(ds);
                *last = b;
            }
            _ => groups.push((b, ds)),
        }
    }
    let mut kept = 0;
    let out = groups
        .into_iter()
        .map(|(_, g)| {
            kept += g.len();
            let sum: u64 = g.iter().map(|&d| u64::from(d)).sum();
            let (min, max) = (*g.iter().min().unwrap(), *g.iter().max().unwrap());
            (g.len(), (sum / g.len() as u64) as u32, min, max)
        })
        .collect();
    (out, v.len() - kept)
}

/// Prints the durations that make up at least 0.2 % of all pulses:
/// frequent enough to include a sync or gap that occurs once per frame.
fn print_clusters(name: &str, v: &[u32], total: usize) {
    let (groups, other) = clusters(v, (total / 500).max(2));
    eprintln!("{name} widths:");
    for (count, mean, min, max) in groups {
        eprintln!("  {mean:>7} µs  ×{count:<6} [{min}–{max}]");
    }
    eprintln!("  (other: {other})");
}

fn run(args: Args) -> Result<(), String> {
    let mut text = String::new();
    if args.input == "-" {
        io::stdin().read_to_string(&mut text)
    } else {
        std::fs::File::open(&args.input).and_then(|mut f| f.read_to_string(&mut text))
    }
    .map_err(|e| format!("{}: {e}", args.input))?;

    let mut split = Splitter {
        gap_us: args.gap_us,
        now_us: 0,
        cur: None,
        done: Vec::new(),
    };
    let (mut batches, mut lost) = (0usize, 0u32);
    let mut next_seq = None;
    for (n, line) in text.lines().enumerate() {
        let Some(batch) = parse_batch(line) else {
            continue;
        };
        let (seq, values) = batch.map_err(|e| format!("line {}: {e}", n + 1))?;
        match next_seq {
            Some(expected) if seq != expected => {
                // Lines were lost: the stream is not continuous here.
                lost += seq.wrapping_sub(expected);
                split.end();
            }
            _ => {}
        }
        next_seq = Some(seq.wrapping_add(1));
        batches += 1;
        for d in values {
            split.feed(d);
        }
    }
    split.end();
    if batches == 0 {
        return Err("no `P <seq> [...]` lines found; is this a capture log?".into());
    }

    let packages: Vec<_> = split
        .done
        .into_iter()
        .filter(|p| p.pulses.len() >= args.min_pulses)
        .collect();
    eprintln!(
        "{batches} batches ({lost} lost), {:.1} s; {} transmission(s) of ≥ {} pulses:",
        split.now_us as f64 / 1e6,
        packages.len(),
        args.min_pulses
    );
    let mut ook = String::from(";pulse data\n;version 1\n;timescale 1us\n");
    let (mut highs, mut lows) = (Vec::new(), Vec::new());
    for p in &packages {
        let duration_us: u64 = p.pulses.iter().map(|&d| u64::from(d)).sum();
        eprintln!(
            "  {:>9.3} s  {:>4} pulses  {:>5.0} ms",
            p.start_us as f64 / 1e6,
            p.pulses.len(),
            // The final gap is not part of the transmission.
            (duration_us - u64::from(*p.pulses.last().unwrap())) as f64 / 1e3
        );
        let _ = writeln!(ook, ";ook {} pulses\n;freq1 433920000", p.pulses.len() / 2);
        for pair in p.pulses.chunks(2) {
            let _ = writeln!(ook, "{} {}", pair[0], pair[1]);
        }
        ook.push_str(";end\n");
        highs.extend(p.pulses.iter().step_by(2));
        // Leave out each package's final gap.
        lows.extend(p.pulses[1..p.pulses.len() - 1].iter().step_by(2));
    }
    if !packages.is_empty() {
        let total = highs.len() + lows.len();
        print_clusters("high", &highs, total);
        print_clusters("low", &lows, total);
    }
    std::fs::write(&args.output, ook).map_err(|e| format!("{}: {e}", args.output))?;
    eprintln!("wrote {}", args.output);
    Ok(())
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("error: {e}");
            }
            eprintln!("usage: capture_to_ook [--gap-ms N] [--min-pulses N] <LOG|-> <OUT.ook>");
            return ExitCode::from(2);
        }
    };
    match run(args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_probe_rs_lines() {
        let line = "[INFO ] P 7 [250, -2500, 250, -1250] (capture src/bin/capture.rs:200)";
        assert_eq!(
            parse_batch(line).unwrap().unwrap(),
            (7, vec![250, -2500, 250, -1250])
        );
        assert!(parse_batch("[INFO ] S 584 pulses/s, 0 dropped").is_none());
        assert!(parse_batch("[INFO ] P 1 [12, x]").unwrap().is_err());
    }

    #[test]
    fn splits_at_gaps_and_drops_leading_low() {
        let mut s = Splitter {
            gap_us: 20_000,
            now_us: 0,
            cur: None,
            done: Vec::new(),
        };
        for d in [-5000, 250, -10_000, 250, -30_000, 300, -400] {
            s.feed(d);
        }
        s.end();
        let got: Vec<_> = s
            .done
            .iter()
            .map(|p| (p.start_us, p.pulses.clone()))
            .collect();
        assert_eq!(
            got,
            [
                (5000, vec![250, 10_000, 250, 30_000]),
                (45_500, vec![300, 400]),
            ]
        );
    }

    #[test]
    fn clusters_group_nearby_widths() {
        let mut v = vec![250; 10];
        // Neighbouring bins join the group; lone values are left out.
        v.extend([240, 240, 262, 262, 1250, 1300, 1280, 2500, 600]);
        let (c, other) = clusters(&v, 2);
        assert_eq!(c, [(14, 250, 240, 262), (3, 1276, 1250, 1300)]);
        assert_eq!(other, 2);
    }
}
