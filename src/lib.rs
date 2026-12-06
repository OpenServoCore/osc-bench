//! Host-side bench library. [`wire`] drives the osc-adapter's instrument
//! surface (raw TX + edge capture) through osc-client, [`edges`] decodes
//! captures into stamps, [`osc`] turns OSC protocol frames into wire bytes
//! and parses captured exchanges back into timing + status, and [`probe`]
//! reads a bench image's budget probe over the debug link.

pub mod cli;
pub mod clock;
pub mod discover;
pub mod edges;
pub mod osc;
pub mod probe;
pub mod run;
pub mod stall;
pub mod wire;

use osc_servo_abi::baud::BaudRate;

/// Wire bauds the firmware supports, in ascending order.
pub const SUPPORTED_BAUDS: [u32; BaudRate::ALL.len()] = {
    let mut hz = [0; BaudRate::ALL.len()];
    let mut i = 0;
    while i < hz.len() {
        hz[i] = BaudRate::ALL[i].as_hz();
        i += 1;
    }
    hz
};

/// Default baud the chip boots at.
pub const BOOT_BAUD: u32 = 1_000_000;

/// Rate every servo listens at after a rescue break (protocol sec 8.1). It is
/// the lowest of the four rates, entered only through the rescue pulse.
pub const RESCUE_BAUD: u32 = BaudRate::RESCUE.as_hz();

/// Returns the `baud_rate_idx` register value that selects `baud`, its index
/// in [`SUPPORTED_BAUDS`].
pub fn baud_index(baud: u32) -> Option<u8> {
    BaudRate::from_hz(baud).map(BaudRate::as_idx)
}
