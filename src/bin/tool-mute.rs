//! Dead time of a bus rate change through osc-client: write each servo's
//! `baud_rate_idx`, move the bus controller to the new rate, then ping the
//! servos round-robin until every one answers, and print how long each
//! stayed silent. A 200 ms tail of pings after each reunion prints any
//! servo that falls silent again.

use std::time::{Duration, Instant};

use anyhow::Result;
use clap::{Parser, Subcommand};
use osc_client::blocking::Client;
use osc_client::nusb::NusbPipe;
use osc_client::{BaudRate, Error, Id};
use osc_servo_abi::table;

#[derive(Parser, Debug)]
#[command(about = "Time how long each servo stays silent after a bus rate change.")]
struct Args {
    #[command(subcommand)]
    mode: Mode,
}

#[derive(Subcommand, Debug)]
enum Mode {
    /// Cycles of 1M -> 3M -> 1M, the dead time of every servo each way.
    Cycles(Fleet),
    /// As `cycles`, with the write order reversed on every odd cycle.
    Order(Fleet),
    /// One servo alone through 1M -> 3M -> 1M.
    Solo {
        /// Cycles to run.
        n: u32,
        /// Servo id.
        id: u8,
    },
    /// Move the fleet to 3M, then run the rescue sweep while it is silent.
    Rescue {
        /// Servo ids.
        #[arg(required = true)]
        ids: Vec<u8>,
    },
}

#[derive(clap::Args, Debug)]
struct Fleet {
    /// Cycles to run.
    n: u32,
    /// Servo ids.
    #[arg(required = true)]
    ids: Vec<u8>,
}

/// Round-robin ping until every id answers; per-id dead time from `t0`.
fn wait_reunion(
    c: &mut Client<NusbPipe>,
    ids: &[Id],
    t0: Instant,
    cap: Duration,
) -> Result<Vec<(Id, Option<Duration>)>, Error> {
    let mut dead: Vec<(Id, Option<Duration>)> = ids.iter().map(|&id| (id, None)).collect();
    while dead.iter().any(|(_, d)| d.is_none()) && t0.elapsed() < cap {
        for slot in dead.iter_mut().filter(|(_, d)| d.is_none()) {
            match c.ping(slot.0) {
                Ok(_) => slot.1 = Some(t0.elapsed()),
                Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(e),
            }
        }
    }
    Ok(dead)
}

fn report(tag: &str, dead: &[(Id, Option<Duration>)]) {
    for (id, d) in dead {
        match d {
            Some(d) => println!("  {tag} id {}: back after {:>9.3?}", id.as_byte(), d),
            None => println!("  {tag} id {}: NEVER (cap hit)", id.as_byte()),
        }
    }
}

/// Write baud registers in the given order, switch the bus controller, stamp
/// t0. A timed-out baud write is INDETERMINATE (the servo may have applied it
/// with the ack lost - silicon-observed); never retry, let the reunion
/// sweep at the new rate decide.
fn migrate(c: &mut Client<NusbPipe>, order: &[Id], rate: BaudRate) -> Result<Instant, Error> {
    for &id in order {
        match c.write(
            id,
            table::addr::config::common::BAUD_RATE_IDX,
            &[rate.as_idx()],
        ) {
            Ok(()) => {}
            Err(Error::Timeout { .. }) => {
                println!("  (baud ack LOST from id {} - indeterminate)", id.as_byte());
            }
            Err(e) => return Err(e),
        }
    }
    c.bus_baud(rate)?;
    Ok(Instant::now())
}

/// Post-reunion stability tail: sweep everyone for `span`, report relapses.
fn stability_tail(
    c: &mut Client<NusbPipe>,
    ids: &[Id],
    t0: Instant,
    span: Duration,
) -> Result<(), Error> {
    let start = Instant::now();
    while start.elapsed() < span {
        for &id in ids {
            match c.ping(id) {
                Ok(_) => {}
                Err(Error::Timeout { .. }) => {
                    println!("  RELAPSE id {} at +{:.3?}", id.as_byte(), t0.elapsed());
                }
                Err(e) => return Err(e),
            }
        }
    }
    Ok(())
}

const CAP: Duration = Duration::from_secs(10);

fn to_ids(raw: &[u8]) -> Vec<Id> {
    raw.iter().copied().map(Id::new).collect()
}

fn main() -> Result<()> {
    let args = Args::parse();
    let mut c = Client::connect(NusbPipe::open()?)?;

    match &args.mode {
        Mode::Cycles(f) | Mode::Order(f) => {
            let reverse_odd = matches!(args.mode, Mode::Order(_));
            let ids = to_ids(&f.ids);
            for i in 0..f.n {
                let mut order = ids.clone();
                if reverse_odd && i % 2 == 1 {
                    order.reverse();
                }
                let t0 = migrate(&mut c, &order, BaudRate::B3000000)?;
                println!(
                    "cycle {i} -> 3M (write order {:?}):",
                    order.iter().map(|d| d.as_byte()).collect::<Vec<_>>()
                );
                report("3M", &wait_reunion(&mut c, &ids, t0, CAP)?);
                stability_tail(&mut c, &ids, t0, Duration::from_millis(200))?;
                let t0 = migrate(&mut c, &ids, BaudRate::B1000000)?;
                println!("cycle {i} -> 1M:");
                report("1M", &wait_reunion(&mut c, &ids, t0, CAP)?);
                stability_tail(&mut c, &ids, t0, Duration::from_millis(200))?;
            }
        }
        Mode::Solo { n, id } => {
            let id = Id::new(*id);
            for i in 0..*n {
                let t0 = migrate(&mut c, &[id], BaudRate::B3000000)?;
                println!("solo {i} -> 3M:");
                report("3M", &wait_reunion(&mut c, &[id], t0, CAP)?);
                let t0 = migrate(&mut c, &[id], BaudRate::B1000000)?;
                println!("solo {i} -> 1M:");
                report("1M", &wait_reunion(&mut c, &[id], t0, CAP)?);
            }
        }
        Mode::Rescue { ids } => {
            let ids = to_ids(ids);
            let t0 = migrate(&mut c, &ids, BaudRate::B3000000)?;
            // One quick sweep to confirm the mute is on, then rescue into it.
            let mut muted = Vec::new();
            for &id in &ids {
                match c.ping(id) {
                    Ok(_) => {}
                    Err(Error::Timeout { .. }) => muted.push(id.as_byte()),
                    Err(e) => return Err(e.into()),
                }
            }
            println!("muted at +{:.3?}: {muted:?}", t0.elapsed());
            let t1 = Instant::now();
            let roster = c.rescue_sweep(&ids)?;
            println!("rescue at +{:.3?} -> roster {:?}", t0.elapsed(), roster);
            println!("rescue sweep took {:.3?}", t1.elapsed());
            // Leave the bench at 1M.
            for &id in &ids {
                c.write(
                    id,
                    table::addr::config::common::BAUD_RATE_IDX,
                    &[BaudRate::B1000000.as_idx()],
                )?;
            }
            c.bus_baud(BaudRate::B1000000)?;
            let t0 = Instant::now();
            report("1M", &wait_reunion(&mut c, &ids, t0, CAP)?);
        }
    }
    Ok(())
}
