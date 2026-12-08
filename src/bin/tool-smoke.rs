//! Fleet smoke test through osc-client: pings ids 1 to 5 with their model
//! and firmware, reads one status chain across the servos that answered,
//! and walks the bus by ENUM to list every UID. Read-only against the bus
//! (pings, reads, broadcast ENUM probes).

use anyhow::Result;
use clap::Parser;
use osc_client::blocking::Client;
use osc_client::nusb::NusbPipe;
use osc_client::{Error, Id};
use osc_servo_abi::table::control::field::lifecycle::GOAL_POSITION;

#[derive(Parser, Debug)]
#[command(about = "Ping ids 1 to 5, read one status chain, and list every UID by ENUM walk.")]
struct Args {}

fn main() -> Result<()> {
    Args::parse();
    let mut c = Client::connect(NusbPipe::open()?)?;
    let info = c.info();
    println!(
        "INFO: {} ticks/us, bus at {} bps",
        info.ticks_per_us, info.bps
    );

    let mut fleet = Vec::new();
    for raw in 1u8..=5 {
        let id = Id::new(raw);
        match c.ping(id) {
            Ok(p) => {
                println!(
                    "ping {raw}: model {:#06x} fw {} alert {}",
                    p.model, p.fw, p.alert
                );
                fleet.push(id);
            }
            Err(Error::Timeout { .. }) => println!("ping {raw}: absent"),
            Err(e) => return Err(e.into()),
        }
    }

    if fleet.len() > 1 {
        let chain = c.gread(&fleet, GOAL_POSITION.addr(), GOAL_POSITION.width())?;
        println!(
            "chain: {} statuses, timeout_slot {:?}",
            chain.statuses.len(),
            chain.timeout_slot
        );
    }

    println!("discover: walking...");
    let found = c.discover()?;
    for f in &found {
        println!("  id {:<3} uid {:?}", f.id.as_byte(), f.uid);
    }
    println!(
        "discover: {} servos found vs {} pinged",
        found.len(),
        fleet.len()
    );
    Ok(())
}
