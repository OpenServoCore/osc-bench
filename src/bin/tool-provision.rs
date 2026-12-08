//! Fleet provisioning through osc-client: the first boot of factory-fresh
//! servos, which all answer on the board-default id, and a view of the
//! common register blocks. One subcommand for each step: wipe, walk, assign
//! ids, ping, status, the response deadline, the counters, save, reboot,
//! CAL trains, the bus rate change and a status chain soak.

use anyhow::{Result, bail};
use clap::{Parser, Subcommand};
use osc_client::blocking::Client;
use osc_client::nusb::NusbPipe;
use osc_client::{Error, Id};
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table;
use osc_servo_abi::table::control::field::lifecycle::GOAL_POSITION;

#[derive(Parser, Debug)]
#[command(about = "Provision a fleet: wipe, walk, assign ids, check, save and soak.")]
struct Args {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand, Debug)]
enum Cmd {
    /// Wipe the saved config. Each servo reboots to its defaults.
    Factory(Ids),
    /// ENUM walk. Prints each UID with its id.
    Discover,
    /// Walk, then assign ids from `base` up in UID order, and ping each.
    Assign {
        /// The first id to assign.
        base: u8,
    },
    /// Liveness sweep.
    Ping(Ids),
    /// Decode the identity and health fronts of the common blocks.
    Status(Ids),
    /// Write response_deadline_us (volatile, reads unsaved).
    Deadline {
        /// Servo id.
        id: u8,
        /// Deadline in us.
        us: u16,
    },
    /// Zero the telemetry counters (rw-clear).
    Clear(Ids),
    /// Persist the config. Clears the unsaved bit.
    Save(Ids),
    /// MGMT REBOOT.
    Reboot(Ids),
    /// CAL trains and each servo's convergence trace.
    Cal {
        /// Trains to send.
        trains: u8,
        /// Break spacing in us.
        gap_us: u16,
        /// Measured gaps per train.
        gaps: u8,
        /// Servo ids.
        #[arg(required = true)]
        ids: Vec<u8>,
    },
    /// Servo-first bus rate change and the reunion sweep.
    Migrate {
        /// The new rate's `baud_rate_idx`.
        baud_idx: u8,
        /// Servo ids.
        #[arg(required = true)]
        ids: Vec<u8>,
    },
    /// GREAD chain soak. Prints each chain that is not clean.
    Chain {
        /// Chains to read.
        count: u32,
        /// Servo ids, in chain order.
        #[arg(required = true)]
        ids: Vec<u8>,
    },
}

#[derive(clap::Args, Debug)]
struct Ids {
    /// Servo ids.
    #[arg(required = true)]
    ids: Vec<u8>,
}

fn ids(raw: &[u8]) -> Vec<Id> {
    raw.iter().copied().map(Id::new).collect()
}

fn main() -> Result<()> {
    let args = Args::parse();
    let mut c = Client::connect(NusbPipe::open()?)?;

    match &args.cmd {
        Cmd::Factory(t) => {
            for id in ids(&t.ids) {
                c.factory(id)?;
                println!("id {}: factory ack (wiped, rebooting)", id.as_byte());
            }
        }
        Cmd::Discover => {
            for f in c.discover()? {
                println!("id {:<3} uid {:?}", f.id.as_byte(), f.uid);
            }
        }
        Cmd::Assign { base } => {
            let found = c.discover()?;
            println!("{} servos found", found.len());
            for (i, f) in found.iter().enumerate() {
                let id = Id::new(base + i as u8);
                c.assign(&f.uid, id)?;
                println!("uid {:?} -> id {}", f.uid, id.as_byte());
            }
            for (i, _) in found.iter().enumerate() {
                let id = Id::new(base + i as u8);
                match c.ping(id) {
                    Ok(p) => println!("ping {}: model {:#06x} fw {}", id.as_byte(), p.model, p.fw),
                    Err(Error::Timeout { .. }) => println!("ping {}: ABSENT", id.as_byte()),
                    Err(e) => return Err(e.into()),
                }
            }
        }
        Cmd::Ping(t) => {
            for id in ids(&t.ids) {
                match c.ping(id) {
                    Ok(_) => println!("ping {}: ok", id.as_byte()),
                    Err(Error::Timeout { .. }) => println!("ping {}: ABSENT", id.as_byte()),
                    Err(e) => return Err(e.into()),
                }
            }
        }
        Cmd::Status(t) => {
            for id in ids(&t.ids) {
                let i = c.identity(id)?;
                let h = c.health(id)?;
                println!(
                    "id {}: model {:#06x} fw {} hw {} cap {:#010x}",
                    id.as_byte(),
                    i.model,
                    i.fw,
                    i.hw,
                    i.capabilities,
                );
                println!(
                    "      fault {:#04x} dirty {} trim {} | crc_fail {} framing_drop {}",
                    h.fault_flags, h.unsaved, h.trim_steps, h.crc_fail_count, h.framing_drop_count,
                );
            }
        }
        Cmd::Deadline { id, us } => {
            let id = Id::new(*id);
            c.write(
                id,
                table::addr::config::common::RESPONSE_DEADLINE_US,
                &us.to_le_bytes(),
            )?;
            println!("id {}: response_deadline_us = {us}", id.as_byte());
        }
        Cmd::Clear(t) => {
            for id in ids(&t.ids) {
                c.clear_counters(id)?;
                println!("id {}: counters cleared", id.as_byte());
            }
        }
        Cmd::Save(t) => {
            for id in ids(&t.ids) {
                c.save(id)?;
                println!("id {}: save ack", id.as_byte());
            }
        }
        Cmd::Reboot(t) => {
            for id in ids(&t.ids) {
                c.reboot(id)?;
                println!("id {}: reboot ack", id.as_byte());
            }
        }
        Cmd::Migrate { baud_idx, ids: raw } => {
            let Some(rate) = BaudRate::from_idx(*baud_idx) else {
                bail!("bad baud idx");
            };
            for (id, alive) in c.set_baud(&ids(raw), rate)? {
                let verdict = if alive { "ok" } else { "ABSENT" };
                println!("ping {} at {}: {verdict}", id.as_byte(), rate.as_hz());
            }
        }
        Cmd::Chain { count, ids: raw } => {
            let n = *count;
            let targets = ids(raw);
            let mut bad = 0u32;
            for i in 0..n {
                let chain = c.gread(&targets, GOAL_POSITION.addr(), GOAL_POSITION.width())?;
                let clean = chain.timeout_slot.is_none()
                    && chain.statuses.len() == targets.len()
                    && chain
                        .statuses
                        .iter()
                        .all(|s| s.result == Some(osc_protocol::wire::ResultCode::Ok));
                if !clean {
                    bad += 1;
                    println!(
                        "chain {i}: {} statuses, timeout_slot {:?}",
                        chain.statuses.len(),
                        chain.timeout_slot
                    );
                }
            }
            println!("chains: {}/{n} clean", n - bad);
        }
        Cmd::Cal {
            trains,
            gap_us,
            gaps,
            ids: raw,
        } => {
            for t in c.cal_verify(&ids(raw), *trains, *gap_us, *gaps)? {
                let verdict = if t.converged() { "converged" } else { "MOVING" };
                println!("id {}: trims {:?} {verdict}", t.id.as_byte(), t.trims);
            }
        }
    }
    Ok(())
}
