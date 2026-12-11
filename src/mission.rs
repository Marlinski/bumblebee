//! Tiny open-loop mission language.
//!
//! ```text
//! # comments start with '#'
//! calibrate            # gyro calibration (on the ground)
//! takeoff              # then waits 3 s for the climb
//! hover 2              # neutral sticks for 2 s
//! move pitch=50 for 1.5        # forward
//! move yaw=60 for 2            # rotate
//! move roll=-40 throttle=20 for 1
//! repeat 4             # repeat the block until 'end'
//!   move pitch=40 for 1
//!   move yaw=60 for 1.2
//! end
//! land
//! ```
//! Offsets are in [-127, 127] around stick centre. No position feedback: this is
//! open loop, the drone WILL drift. Closed loop (visual odometry) is the next step.

use crate::drone::Drone;
use anyhow::{bail, Context, Result};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, PartialEq)]
pub enum Step {
    Calibrate,
    Takeoff,
    Land,
    Stop,
    Hover(f64),
    Move { roll: i32, pitch: i32, throttle: i32, yaw: i32, secs: f64 },
    Flip { roll: i32, pitch: i32 },
    Repeat(u32, Vec<Step>),
}

pub fn parse(src: &str) -> Result<Vec<Step>> {
    let mut stack: Vec<(u32, Vec<Step>)> = vec![(1, Vec::new())];
    for (ln, line) in src.lines().enumerate() {
        let line = line.split('#').next().unwrap().trim();
        if line.is_empty() {
            continue;
        }
        let ctx = || format!("line {}: {line}", ln + 1);
        let words: Vec<&str> = line.split_whitespace().collect();
        let num = |i: usize| -> Result<f64> { words.get(i).context("missing number")?.parse::<f64>().context("bad number") };
        let step = match words[0] {
            "calibrate" => Step::Calibrate,
            "takeoff" => Step::Takeoff,
            "land" => Step::Land,
            "stop" => Step::Stop,
            "hover" | "wait" => Step::Hover(num(1).with_context(ctx)?),
            "flip" => {
                let dir = *words.get(1).unwrap_or(&"forward");
                let (roll, pitch) = match dir {
                    "forward" => (0, 1),
                    "back" => (0, -1),
                    "left" => (-1, 0),
                    "right" => (1, 0),
                    _ => bail!("{}: flip forward|back|left|right", ctx()),
                };
                Step::Flip { roll, pitch }
            }
            "move" => {
                let (mut roll, mut pitch, mut throttle, mut yaw, mut secs) = (0, 0, 0, 0, None);
                let mut i = 1;
                while i < words.len() {
                    if words[i] == "for" {
                        secs = Some(num(i + 1).with_context(ctx)?);
                        i += 2;
                        continue;
                    }
                    let (k, v) = words[i].split_once('=').with_context(|| format!("{}: expected key=value", ctx()))?;
                    let v: i32 = v.parse().with_context(ctx)?;
                    if !(-127..=127).contains(&v) {
                        bail!("{}: value out of [-127,127]", ctx());
                    }
                    match k {
                        "roll" => roll = v,
                        "pitch" => pitch = v,
                        "throttle" | "thr" => throttle = v,
                        "yaw" => yaw = v,
                        _ => bail!("{}: unknown axis {k}", ctx()),
                    }
                    i += 1;
                }
                let secs = secs.with_context(|| format!("{}: missing 'for <seconds>'", ctx()))?;
                Step::Move { roll, pitch, throttle, yaw, secs }
            }
            "repeat" => {
                stack.push((num(1).with_context(ctx)? as u32, Vec::new()));
                continue;
            }
            "end" => {
                if stack.len() < 2 {
                    bail!("{}: 'end' without 'repeat'", ctx());
                }
                let (n, body) = stack.pop().unwrap();
                Step::Repeat(n, body)
            }
            other => bail!("{}: unknown command {other}", ctx()),
        };
        stack.last_mut().unwrap().1.push(step);
    }
    if stack.len() != 1 {
        bail!("missing 'end'");
    }
    Ok(stack.pop().unwrap().1)
}

/// Sleep in small slices so an abort (Ctrl+C) is honoured quickly.
fn wait(secs: f64, abort: &AtomicBool) -> Result<()> {
    let end = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < end {
        if abort.load(Ordering::Relaxed) {
            bail!("aborted");
        }
        sleep(Duration::from_millis(20));
    }
    Ok(())
}

pub fn run(drone: &Drone, steps: &[Step], abort: &AtomicBool) -> Result<()> {
    for s in steps {
        eprintln!("[mission] {s:?}");
        match s {
            Step::Calibrate => {
                drone.calibrate();
                wait(1.5, abort)?;
            }
            Step::Takeoff => {
                drone.neutral();
                drone.takeoff();
                wait(3.0, abort)?;
            }
            Step::Land => {
                drone.neutral();
                drone.land();
                wait(3.0, abort)?;
            }
            Step::Stop => drone.emergency_stop(),
            Step::Hover(t) => {
                drone.neutral();
                wait(*t, abort)?;
            }
            Step::Move { roll, pitch, throttle, yaw, secs } => {
                drone.set_offsets(*roll, *pitch, *throttle, *yaw);
                let r = wait(*secs, abort);
                drone.neutral();
                r?;
            }
            Step::Flip { roll, pitch } => {
                drone.flip(*roll, *pitch);
                wait(1.5, abort)?;
            }
            Step::Repeat(n, body) => {
                for _ in 0..*n {
                    run(drone, body, abort)?;
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example() {
        let m = parse(
            "calibrate\ntakeoff\nhover 2 # x\nrepeat 2\n move pitch=50 for 1.5\n move yaw=-60 thr=10 for 2\nend\nflip left\nland\n",
        )
        .unwrap();
        assert_eq!(m.len(), 6);
        match &m[3] {
            Step::Repeat(2, b) => assert_eq!(b[1], Step::Move { roll: 0, pitch: 0, throttle: 10, yaw: -60, secs: 2.0 }),
            x => panic!("{x:?}"),
        }
    }

    #[test]
    fn rejects_bad() {
        assert!(parse("move pitch=500 for 1").is_err());
        assert!(parse("move pitch=5").is_err());
        assert!(parse("repeat 2\nland").is_err());
        assert!(parse("dance").is_err());
    }
}
