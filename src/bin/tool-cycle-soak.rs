//! Soak of the cyclic hot loop through osc-client: `Client::step` against
//! the live fleet, a goal position write to every servo and one telemetry
//! read back each step, with the echo checked per step. `span` reads the
//! goal position back as a group read. `profile` first configures profile
//! slot 0 on every servo and reads the slot back. Prints each step that is
//! not clean and the step rate.
//!
//! No servo moves: torque goes off on every servo first, the goals walk
//! inside each servo's own travel limits (a goal outside them is refused,
//! and its echo would not match), and each goal is put back at the end.
//! The boot goal (0) sits outside a calibrated servo's limits, where the
//! rule refuses it; the last written value stands then.

use std::time::Instant;

use anyhow::{Result, anyhow, bail};
use clap::{Parser, Subcommand};
use osc_client::blocking::Client;
use osc_client::cyclic::{Cycle, Group, Telemetry};
use osc_client::nusb::NusbPipe;
use osc_client::{Id, ResultCode};
use osc_servo_abi::table;
use osc_servo_abi::table::config::field::pos_phys::{POS_MAX_PHYS_COUNTS, POS_MIN_PHYS_COUNTS};
use osc_servo_abi::table::control::addr::lifecycle::TORQUE_ENABLE;
use osc_servo_abi::table::control::field::lifecycle::GOAL_POSITION;

const PROFILE_SLOT0: u16 = table::PROFILE_BASE_ADDR;

#[derive(Parser, Debug)]
#[command(about = "Soak Client::step against the live fleet and check every step's echo.")]
struct Args {
    #[command(subcommand)]
    mode: Mode,
}

#[derive(Subcommand, Debug)]
enum Mode {
    /// Read the goal position back as a group read.
    Span(Soak),
    /// Configure profile slot 0 on every servo, then read the slot back.
    Profile(Soak),
}

#[derive(clap::Args, Debug)]
struct Soak {
    /// Steps to run.
    steps: u32,
    /// Servo ids.
    #[arg(required = true)]
    ids: Vec<u8>,
}

fn span_word(addr: u16, count: u8) -> u16 {
    table::profile::SpanWord::new(addr, count)
        .expect("span within the word's bits")
        .to_bits()
}

/// One little-endian i32 register of `id`.
fn read_i32(c: &mut Client<NusbPipe>, id: Id, addr: u16) -> Result<i32> {
    let bytes = c.read(id, addr, 4)?;
    let word: [u8; 4] = bytes
        .get(..4)
        .and_then(|b| b.try_into().ok())
        .ok_or_else(|| anyhow!("id {}: short read of {addr:#06x}", id.as_byte()))?;
    Ok(i32::from_le_bytes(word))
}

fn main() -> Result<()> {
    let args = Args::parse();
    let (mode, soak) = match &args.mode {
        Mode::Span(s) => ("span", s),
        Mode::Profile(s) => ("profile", s),
    };
    let steps = soak.steps;
    let ids: Vec<Id> = soak.ids.iter().copied().map(Id::new).collect();
    let width = u8::try_from(GOAL_POSITION.width())?;
    let mut c = Client::connect(NusbPipe::open()?)?;

    // Per servo: the goal as found (kept only when the rule would accept it
    // back), the lowest goal the rule accepts and how many values the walk has.
    let mut walk = Vec::with_capacity(ids.len());
    for &id in &ids {
        c.write(id, TORQUE_ENABLE, &[0])?;
        let found = read_i32(&mut c, id, GOAL_POSITION.addr())?;
        let lo = read_i32(&mut c, id, POS_MIN_PHYS_COUNTS.addr())?;
        let hi = read_i32(&mut c, id, POS_MAX_PHYS_COUNTS.addr())?;
        if hi < lo {
            bail!(
                "id {}: travel limits {lo}..={hi} hold no goal",
                id.as_byte()
            );
        }
        walk.push((
            (lo..=hi).contains(&found).then_some(found),
            lo,
            hi.abs_diff(lo) + 1,
        ));
    }

    let telemetry = match args.mode {
        Mode::Span(_) => Telemetry::Span {
            ids: ids.clone(),
            addr: GOAL_POSITION.addr(),
            count: GOAL_POSITION.width(),
        },
        Mode::Profile(_) => {
            let words = [
                span_word(GOAL_POSITION.addr(), width),
                span_word(table::addr::telemetry::common::FAULT_FLAGS, 2),
            ];
            let mut spans = Vec::new();
            for w in words {
                spans.extend_from_slice(&w.to_le_bytes());
            }
            for &id in &ids {
                c.write(id, PROFILE_SLOT0, &spans)?;
            }
            Telemetry::Profile {
                ids: ids.clone(),
                slot: 0,
            }
        }
    };
    let cycle = Cycle::new(
        vec![Group {
            addr: GOAL_POSITION.addr(),
            count: GOAL_POSITION.width(),
            ids: ids.clone(),
        }],
        telemetry,
    )?;

    let mut bad = 0u32;
    let start = Instant::now();
    for i in 0..steps {
        let vals: Vec<[u8; 4]> = walk
            .iter()
            .enumerate()
            .map(|(k, &(_, lo, count))| {
                let step = i.wrapping_mul(31).wrapping_add(k as u32) % count;
                lo.wrapping_add_unsigned(step).to_le_bytes()
            })
            .collect();
        let payloads: Vec<&[u8]> = vals.iter().map(|v| &v[..]).collect();
        let chain = c.step(&cycle, &payloads)?;
        let clean = chain.timeout_slot.is_none()
            && chain.statuses.len() == ids.len()
            && chain.statuses.iter().all(|s| {
                s.result == Some(ResultCode::Ok)
                    && s.payload.get(..4) == Some(&vals[s.slot as usize][..])
            });
        if !clean {
            bad += 1;
            println!(
                "step {i}: {} statuses, timeout {:?}",
                chain.statuses.len(),
                chain.timeout_slot
            );
        }
    }
    let dt = start.elapsed();
    for (&id, (found, _, _)) in ids.iter().zip(&walk) {
        if let Some(goal) = found {
            c.write(id, GOAL_POSITION.addr(), &goal.to_le_bytes())?;
        }
    }
    println!(
        "{mode}: {}/{steps} clean in {:.2?} ({:.0} steps/s)",
        steps - bad,
        dt,
        steps as f64 / dt.as_secs_f64()
    );
    Ok(())
}
