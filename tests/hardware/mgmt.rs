use osc_bench::BOOT_BAUD;
use osc_bench::osc::{
    REBOOT_SETTLE_MS, SAVE_SETTLE_MS, build_assign, build_enum, build_factory, build_ping,
    build_read, build_reboot, build_save, build_write,
};
use osc_bench::stall::{PLACEMENT_SPAN_TICKS, Spread, StallError, stall_ticks};
use osc_protocol::wire::UID_LEN;
use osc_servo_abi::table::config::addr::common::RESPONSE_DEADLINE_US;
use osc_servo_abi::table::control::addr::lifecycle::TORQUE_ENABLE;
use osc_servo_abi::table::field;
use osc_servo_abi::table::telemetry::StatusFlags;
use osc_servo_abi::table::telemetry::addr::common::STATUS_FLAGS;
use serial_test::serial;

use crate::support::{Bench, bench};

/// ENUM prefix matching, fleet-safe: the DUT's UID comes from the prefix
/// walk (collision descent -- a root query collides on a fleet BY DESIGN,
/// protocol sec 8.2, so no test may assert a clean root reply). The UID is the fixed
/// 16-byte field: the V006's 96-bit ESIG in the low 12 bytes (not the
/// all-zero pattern a missed ESIG read would seed), zero pad above. An
/// exact 128-bit prefix selects exactly the DUT; one flipped bit nobody.
#[serial]
#[test]
fn enum_prefix_selects_exactly_the_dut() {
    let mut b = bench();

    let uid = b.dut_uid();
    assert_eq!(uid.len(), UID_LEN);
    assert_ne!(uid[..12], [0u8; 12], "ESIG read seeded nothing");
    assert_eq!(uid[12..], [0u8; 4], "pad above the 96-bit ESIG");
    println!("ESIG UID: {uid:02x?}");

    let full = b.status_ok(&build_enum(128, &uid));
    assert_eq!(full.id, b.id(), "the reply carries the responder's id");
    assert_eq!(full.payload, uid);
    let mut miss = uid;
    miss[0] ^= 1;
    b.expect_no_reply(&build_enum(128, &miss));
}

/// Broadcast ASSIGN moves the servo to a new id -- the ack already leaves from
/// it (protocol sec 8.2) -- then back. PINGs prove the swap on the wire both ways.
/// Fleet-safe: ASSIGN is UID-addressed (one matcher on any bus), and the
/// away id sits outside every bench and fleet id map.
#[serial]
#[test]
fn assign_moves_the_id_and_acks_from_it() {
    let mut b = bench();
    let home = b.id();
    let away = if home == 42 { 43 } else { 42 };

    let uid = b.dut_uid();

    let ack = b.status_ok(&build_assign(&uid, away));
    assert_eq!(ack.id, away, "the ack leaves from the new id");
    b.status_ok(&build_ping(away));
    b.expect_no_reply(&build_ping(home));

    // Restore before asserting anything else -- a failure here must not leave
    // the bench off its configured id.
    let back = b.status_ok(&build_assign(&uid, home));
    assert_eq!(back.id, home);
    b.status_ok(&build_ping(home));
}

/// The full protocol sec 8.4/sec 8.5 silicon round trip: a config marker survives SAVE +
/// REBOOT (real erase, page program, and boot overlay on real flash), then
/// FACTORY wipes both slots and its self-reboot restores board defaults.
/// Fleet-safe tail: factory also resets the DUT's ID to the board default
/// (which may collide with a live fleet id) and its baud to the boot baud,
/// so the first post-factory exchange is a UID-addressed ASSIGN back home,
/// then the home baud, then a SAVE re-persists both, so the bus leaves
/// exactly as found. Reads are collected
/// first and asserted only after the restore, so a bad marker never
/// strands a saved image on the bench.
#[serial]
#[test]
fn save_persists_across_reboot_until_factory() {
    const MARKER: u16 = 123; // response_deadline_us; any non-default value

    let mut b = bench();
    let id = b.id();
    let home_baud = b.home_baud();
    let uid = b.dut_uid();

    b.status_ok(&build_write(
        id,
        RESPONSE_DEADLINE_US,
        &MARKER.to_le_bytes(),
    ));
    let dirty_before = b
        .status_ok(&build_read(
            id,
            STATUS_FLAGS,
            field::telemetry::common::STATUS_FLAGS.width(),
        ))
        .payload[0]
        & StatusFlags::UNSAVED.bits();

    b.status_ok_within(&build_save(id), SAVE_SETTLE_MS);
    let dirty_after = b
        .status_ok(&build_read(
            id,
            STATUS_FLAGS,
            field::telemetry::common::STATUS_FLAGS.width(),
        ))
        .payload[0]
        & StatusFlags::UNSAVED.bits();

    // REBOOT acks first, then resets; the marker must come back from flash.
    b.status_ok(&build_reboot(id));
    std::thread::sleep(std::time::Duration::from_millis(REBOOT_SETTLE_MS));
    let persisted = b
        .status_ok(&build_read(
            id,
            RESPONSE_DEADLINE_US,
            field::config::common::RESPONSE_DEADLINE_US.width(),
        ))
        .payload;

    // FACTORY wipes both slots and reboots itself back to board defaults.
    // Re-home by UID BEFORE any id-addressed exchange: the board-default id
    // the DUT booted with may belong to another servo on a fleet.
    b.status_ok_within(&build_factory(id), SAVE_SETTLE_MS);
    std::thread::sleep(std::time::Duration::from_millis(REBOOT_SETTLE_MS));
    b.follow_baud(BOOT_BAUD);
    let rehomed = b.status_ok(&build_assign(&uid, id));
    let restored = b
        .status_ok(&build_read(
            id,
            RESPONSE_DEADLINE_US,
            field::config::common::RESPONSE_DEADLINE_US.width(),
        ))
        .payload;
    b.switch_baud(home_baud);
    b.status_ok_within(&build_save(id), SAVE_SETTLE_MS);

    assert_eq!(dirty_before, 1, "config write marks modified-since-save");
    assert_eq!(dirty_after, 0, "SAVE clears the dirty bit");
    assert_eq!(
        persisted,
        MARKER.to_le_bytes(),
        "marker survived the reboot"
    );
    assert_eq!(rehomed.id, id, "post-factory re-home acks from the id");
    assert_ne!(restored, MARKER.to_le_bytes(), "factory dropped the image");
}

/// Longest wait for one timed SAVE or FACTORY ack; the exchange ends early
/// once the ack parses.
const STALL_WINDOW_MS: u64 = 250;
/// SAVEs timed with nothing changed since the last SAVE.
const UNCHANGED_SAVES: usize = 3;

fn env_count(key: &str, default: usize) -> usize {
    std::env::var(key)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// One timed exchange of `sent`: the stall in us, `None` for a sample the
/// drain check refuses (printed, not counted).
fn time_stall(b: &mut Bench, label: &str, sent: &[u8]) -> Result<Option<f64>, StallError> {
    let cap = b.timed(sent, STALL_WINDOW_MS);
    let hz = f64::from(b.hz_per_us());
    let widest_us = f64::from(cap.widest_drain_spacing()) / hz;
    match stall_ticks(&cap, sent, b.bit_ticks()) {
        Ok(ticks) => {
            let us = f64::from(ticks) / hz;
            println!("{label}  stall {us:10.2} us  (widest drain gap {widest_us:.0} us)");
            Ok(Some(us))
        }
        Err(e @ StallError::Unplaced { .. }) => {
            println!("{label}  not counted: {e}");
            Ok(None)
        }
        Err(e) => Err(e),
    }
}

/// Up to `count` counted samples from `one(k)`, `k` the 1-based sample
/// number. Refused samples are retried, at most `count` of them.
fn samples(count: usize, mut one: impl FnMut(usize) -> Option<f64>) -> (Vec<f64>, usize) {
    let (mut xs, mut uncounted) = (Vec::new(), 0);
    while xs.len() < count && uncounted < count {
        match one(xs.len() + 1) {
            Some(us) => xs.push(us),
            None => uncounted += 1,
        }
    }
    (xs, uncounted)
}

fn print_spread(label: &str, xs: &[f64], uncounted: usize) {
    match Spread::of(xs) {
        Some(s) => println!(
            "{label}  n {}  min {:.2}  median {:.2}  max {:.2} us  (not counted {uncounted})",
            s.n, s.min, s.median, s.max
        ),
        None => println!("{label}  no counted sample  (not counted {uncounted})"),
    }
}

/// FACTORY's re-home, as in [`save_persists_across_reboot_until_factory`]:
/// the servo boots at the board-default id and the boot baud, so the first
/// exchange is a UID-addressed ASSIGN back to `id`, then the home baud, then
/// a SAVE that persists both.
fn rehome_after_factory(b: &mut Bench, uid: &[u8; UID_LEN], id: u8, home_baud: u32) {
    std::thread::sleep(std::time::Duration::from_millis(REBOOT_SETTLE_MS));
    b.follow_baud(BOOT_BAUD);
    let rehomed = b.status_ok(&build_assign(uid, id));
    assert_eq!(rehomed.id, id, "post-factory re-home acks from the id");
    b.switch_baud(home_baud);
    b.status_ok_within(&build_save(id), STALL_WINDOW_MS);
}

/// MGMT SAVE and FACTORY stall times (protocol sec 8.4, sec 8.5): request
/// stop-bit end to ack break fall, off the edge capture. SAVE runs
/// `STALL_SAVES` times (default 10), each after a CONFIG write and its
/// restore, then `UNCHANGED_SAVES` times with nothing changed; FACTORY runs
/// `STALL_FACTORIES` times (default 2), each followed by the re-home. Needs
/// torque off and never drives the motor. Leaves the servo at factory state,
/// re-homed to its id and baud and saved: restore its stored set after.
///
/// ```text
/// cargo test --test hardware mgmt::save_and_factory_stall_times -- --ignored --nocapture --test-threads=1
/// ```
#[serial]
#[test]
#[ignore = "bench measurement run by name: leaves the servo at factory state"]
fn save_and_factory_stall_times() {
    const MARKER: u16 = 123;

    let saves = env_count("STALL_SAVES", 10);
    let factories = env_count("STALL_FACTORIES", 2);
    let mut b = bench();
    let id = b.id();
    let home_baud = b.home_baud();

    let torque = b
        .status_ok(&build_read(
            id,
            TORQUE_ENABLE,
            field::control::lifecycle::TORQUE_ENABLE.width(),
        ))
        .payload[0];
    assert_eq!(
        torque, 0,
        "torque is on: the servo refuses SAVE and FACTORY with torque on. Turn torque off and \
         run again."
    );
    let uid = b.dut_uid();
    let hz = b.hz_per_us();
    println!(
        "stall meter: id {id} at {home_baud} baud; stall = ack break fall - request stop-bit \
         end, capture tick {:.4} us; a sample counts while drains stay under {:.0} us apart",
        1.0 / f64::from(hz),
        f64::from(PLACEMENT_SPAN_TICKS) / f64::from(hz)
    );

    let orig: [u8; 2] = b
        .status_ok(&build_read(
            id,
            RESPONSE_DEADLINE_US,
            field::config::common::RESPONSE_DEADLINE_US.width(),
        ))
        .payload[..]
        .try_into()
        .expect("response_deadline_us is 2 bytes");
    let marker = if u16::from_le_bytes(orig) == MARKER {
        MARKER + 1
    } else {
        MARKER
    };

    let label = "save (config write + restore)";
    let (xs, uncounted) = samples(saves, |k| {
        b.status_ok(&build_write(
            id,
            RESPONSE_DEADLINE_US,
            &marker.to_le_bytes(),
        ));
        b.status_ok(&build_write(id, RESPONSE_DEADLINE_US, &orig));
        let label = format!("save {k:>2} (config write + restore)");
        time_stall(&mut b, &label, &build_save(id)).unwrap_or_else(|e| panic!("{label}: {e}"))
    });
    print_spread(label, &xs, uncounted);

    let label = "save (nothing changed)";
    let (xs, uncounted) = samples(UNCHANGED_SAVES, |k| {
        let label = format!("save {k:>2} (nothing changed)");
        time_stall(&mut b, &label, &build_save(id)).unwrap_or_else(|e| panic!("{label}: {e}"))
    });
    print_spread(label, &xs, uncounted);

    let (xs, uncounted) = samples(factories, |k| {
        let label = format!("factory {k:>2}");
        let timed = time_stall(&mut b, &label, &build_factory(id));
        // A refused FACTORY does not reboot; any other outcome may have.
        if let Err(e @ StallError::Refused(_)) = timed {
            panic!("{label}: {e}");
        }
        rehome_after_factory(&mut b, &uid, id, home_baud);
        timed.unwrap_or_else(|e| panic!("{label}: {e}"))
    });
    print_spread("factory", &xs, uncounted);

    println!(
        "servo left at factory state, re-homed to id {id} at {home_baud} baud and saved: \
         restore its stored set"
    );
}
