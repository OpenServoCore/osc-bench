//! The adapter's host-session boundary on silicon: a client that opens
//! without SET_CONFIGURATION (WebUSB skips it when configuration 1 is
//! already active) must not inherit the previous session's records once it
//! sends OPEN_SESSION. Its own test binary: every test claims the adapter
//! itself, which the hardware suite's shared wire would hold.
//!
//! ```text
//! cargo test --test usb_session -- --test-threads=1
//! ```
//!
//! The ignored tests settle two controller facts the adapter's data path
//! leans on, 200 rounds each. Whether the controller writes an OUT packet
//! it refuses with NAK into the buffer, or latches a moved address late:
//! at full speed the host resends the data for every NAK, so a refused
//! packet arrives at every park (the adapter image built with its
//! `full-speed` feature, or a full-speed hub in front of it). And whether
//! a bulk completion that latches together with a SETUP is still served:
//! control requests fired into a running TEL stream (a servo at
//! `BENCH_ID`, its bus rate `BENCH_BAUD`, default 1000000). The batch
//! tests need the adapter alone: many requests in one OUT transfer, and one
//! request split across two.
//!
//! ```text
//! cargo test --test usb_session -- --ignored --test-threads=1
//! ```

use std::env;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::thread::{self, sleep};
use std::time::{Duration, Instant};

use futures_lite::future;
use futures_timer::Delay;
use nusb::transfer::{Control, ControlType, Recipient, RequestBuffer, TransferError};
use nusb::{Interface, Speed};
use osc_adapter_link::record::{
    ERR_BAD_ID, ExchangeResult, GET_INFO, HEADER, INFO_LEN, OSC_EXCHANGE, RAILS, SET_BUS,
};
use osc_adapter_link::request::{Command, Outcome};
use osc_adapter_link::usb::{PID, USB_REQ_OPEN_SESSION, VID};
use osc_client::session::{Record, Session};
use osc_client::{Id, Inst, Opcode};
use osc_host::link::MAX_RESPONSE;
use osc_host::pipe::{IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use osc_protocol::build;
use osc_protocol::tel::{CHUNKS_MAX, Chunk, Chunks};
use osc_servo_abi::table::control::addr::tel::TEL_CHUNK0_ADDR;
use osc_servo_abi::table::telemetry::addr::tick::{CURRENT_RAW, POS};
use serial_test::serial;

const EP_OUT: u8 = 0x01;
const EP_IN: u8 = 0x81;
/// Longer than any reply the tests provoke takes to start arriving.
const QUIET: Duration = Duration::from_millis(300);

fn bench_id() -> Id {
    Id::new(
        env::var("BENCH_ID")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(1),
    )
}

/// Claim the adapter the way WebUSB reopens it: no SET_CONFIGURATION.
fn claim() -> Interface {
    nusb::list_devices()
        .expect("list USB devices")
        .find(|d| d.vendor_id() == VID && d.product_id() == PID)
        .expect("an osc-adapter on USB")
        .open()
        .expect("open the osc-adapter")
        .claim_interface(0)
        .expect("claim the osc-adapter")
}

fn open_session(i: &Interface) -> Result<usize, TransferError> {
    let control = Control {
        control_type: ControlType::Vendor,
        recipient: Recipient::Interface,
        request: USB_REQ_OPEN_SESSION,
        value: 0,
        index: 0,
    };
    i.control_out_blocking(control, &[], Duration::from_secs(1))
}

fn send(i: &Interface, bytes: Vec<u8>) {
    future::block_on(i.bulk_out(EP_OUT, bytes))
        .into_result()
        .expect("bulk OUT");
}

fn get_info(i: &Interface) {
    let mut out = Vec::new();
    Session::new().encode_get_info(&mut out);
    send(i, out);
}

/// Every record the adapter delivers until it goes quiet.
fn records(i: &Interface) -> Vec<Record> {
    let mut q = i.bulk_in_queue(EP_IN);
    q.submit(RequestBuffer::new(4096));
    let mut session = Session::new();
    let mut out = Vec::new();
    loop {
        let done = future::block_on(future::or(async { Some(q.next_complete().await) }, async {
            Delay::new(QUIET).await;
            None
        }));
        let Some(done) = done else {
            break;
        };
        session.on_bytes(&done.into_result().expect("bulk IN"));
        q.submit(RequestBuffer::new(4096));
        while let Some(r) = session.next_record().expect("records parse") {
            out.push(r);
        }
    }
    q.cancel_all();
    out
}

/// A session that queues a PING's responses and an INFO, then closes
/// without reading them.
fn abandon_with_replies_queued() {
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    let mut out = Vec::new();
    session.encode_submit(
        &mut out,
        &Command::Exchange {
            id: bench_id(),
            inst: Inst::instruction(Opcode::Ping, 0),
            payload: &[],
        },
    );
    session.encode_get_info(&mut out);
    send(&i, out);
    sleep(Duration::from_millis(50));
}

fn only_info(records: &[Record]) -> bool {
    matches!(records, [Record::Done { kind: GET_INFO, .. }])
}

/// The control for the tests below: without OPEN_SESSION the old records
/// lead the new session, so they would catch a request that does nothing.
#[serial]
#[test]
fn a_reopen_without_open_session_inherits_the_old_records() {
    abandon_with_replies_queued();
    let i = claim();
    get_info(&i);
    let got = records(&i);
    assert!(
        got.len() > 1,
        "expected stale records ahead of INFO, got {got:?}"
    );
}

#[serial]
#[test]
fn open_session_drops_the_old_sessions_records() {
    abandon_with_replies_queued();
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    get_info(&i);
    let got = records(&i);
    assert!(only_info(&got), "expected INFO alone, got {got:?}");
}

#[serial]
#[test]
fn open_session_drops_a_half_received_record() {
    {
        let i = claim();
        open_session(&i).expect("OPEN_SESSION");
        // An OSC_EXCHANGE whose length promises 10 bytes, cut after 3.
        send(&i, vec![10, 0, OSC_EXCHANGE, 0, 0]);
    }
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    get_info(&i);
    let got = records(&i);
    assert!(only_info(&got), "expected INFO alone, got {got:?}");
}

/// The client's own open path sends the request and the adapter accepts
/// it. A rails readback, not a PING: its reply needs no servo at the
/// adapter's current baud, and a stale DONE ahead of it is a desync.
#[serial]
#[test]
fn client_open_sends_open_session() {
    abandon_with_replies_queued();
    let pipe = osc_client::nusb::NusbPipe::open().expect("open with OPEN_SESSION");
    let mut c = osc_client::blocking::Client::connect(pipe).expect("GET_INFO answered");
    c.rails()
        .expect("rails readback after an abandoned session");
}

/// Rounds of each controller-fact test.
const ROUNDS: usize = 200;
/// Top of the unicast range: never assigned, so no servo answers it.
const PHANTOM_ID: u8 = 249;
/// One request of the refused-packet tests: a full-speed packet and one
/// byte, so requests straddle packets and the adapter moves request starts,
/// to the base among them.
const STALL_REQUEST_LEN: usize = 65;
/// The high-speed bulk packet size (link sec 8).
const BULK_MPS_HS: usize = 512;
/// The bench soaks' TEL burst: `pos` and `current_raw..=current_trough`,
/// 12 B rows, 4000 of them within 600 ms.
const TEL_FIELDS: Chunks = Chunks::two(Chunk::new(POS, 2), Chunk::new(CURRENT_RAW, 10));
const TEL_ROWS: u16 = 4000;
const TEL_WINDOW_US: u32 = 600_000;

fn speed() -> Option<Speed> {
    nusb::list_devices()
        .expect("list USB devices")
        .find(|d| d.vendor_id() == VID && d.product_id() == PID)
        .expect("an osc-adapter on USB")
        .speed()
}

/// `n` requests of [`STALL_REQUEST_LEN`] bytes: NOREPLY WRITEs of zeros to
/// id 0, which is no target. The adapter refuses each before the bus and
/// answers it at once with an ERROR BAD_ID. So no frame is ever held in its
/// request buffer, and a request start moved to the base lies under the
/// room the OUT endpoint is parked on. Bus requests would hold a frame at
/// nearly every move, and the park room would then lie elsewhere. Returns
/// the bytes and the seqs in order.
fn stall_requests(session: &mut Session, n: usize) -> (Vec<u8>, Vec<u16>) {
    let inst = Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY);
    // The record head, the exchange head and the write's address.
    let data = [0u8; STALL_REQUEST_LEN - HEADER - 7 - 2];
    let mut p = [0u8; STALL_REQUEST_LEN];
    let len = build::write(&mut p, 0, &data).expect("write payload");
    let mut out = Vec::new();
    let seqs = (0..n)
        .map(|_| {
            let at = out.len();
            let tag = session.encode_submit(
                &mut out,
                &Command::Exchange {
                    id: Id::new(0),
                    inst,
                    payload: &p[..len],
                },
            );
            assert_eq!(out.len() - at, STALL_REQUEST_LEN);
            tag.seq
        })
        .collect();
    (out, seqs)
}

/// Requests per transfer, so that the OUT endpoint parks with twice the
/// request buffer of the transfer unsent until the host reads. The adapter
/// takes a request only while its IN queue has a slot of `MAX_RESPONSE`
/// bytes, and the smallest answer is an ERROR of 7 bytes, so the queue is
/// full after at most `(IN_QUEUE_LEN - MAX_RESPONSE) / 7 + 1` answers. One
/// more request is counted for a bus request still out. Behind the
/// requests taken, the adapter holds the start of one request and one
/// packet.
fn requests_per_transfer() -> usize {
    let answers = (IN_QUEUE_LEN - MAX_RESPONSE) / (HEADER + 2) + 1;
    let accepted = (answers + 1) * STALL_REQUEST_LEN + STALL_REQUEST_LEN - 1 + BULK_MPS_HS;
    (accepted + 2 * REQUEST_BUFFER_LEN).div_ceil(STALL_REQUEST_LEN)
}

/// The first break of the pass rule in `got`, each request answered once,
/// in order, by an ERROR BAD_ID and by nothing else.
fn first_wrong(got: &[Record], want: &[u16]) -> Option<String> {
    let at = got.iter().zip(want).position(|(r, &seq)| {
        !matches!(
            r,
            Record::Error { seq: s, kind: OSC_EXCHANGE, code: ERR_BAD_ID } if *s == seq
        )
    });
    match at {
        Some(at) => Some(format!(
            "answer {at} is {:?} where an ERROR BAD_ID on seq {} was due",
            got[at], want[at]
        )),
        None => (got.len() != want.len())
            .then(|| format!("{} answers to {} requests", got.len(), want.len())),
    }
}

/// Writes `transfers` back to back without reading until they stall, then
/// reads. Panics unless the OUT transfer stalls and every request is
/// answered once, in order, by an ERROR BAD_ID. A refused packet written
/// over a request start breaks the framing, and the adapter then takes and
/// ignores every byte up to the next session, so the transfer ends unread.
/// That panic names the first wrong answer too.
fn stall_then_read(i: &Interface, session: &mut Session, transfers: usize, round: usize) {
    let n = requests_per_transfer();
    let mut out = i.bulk_out_queue(EP_OUT);
    let mut want = Vec::new();
    let start = Instant::now();
    for _ in 0..transfers {
        let (bytes, seqs) = stall_requests(session, n);
        want.extend(seqs);
        out.submit(bytes);
    }
    let early = future::block_on(future::or(
        async { Some(out.next_complete().await) },
        async {
            Delay::new(QUIET).await;
            None
        },
    ));
    if let Some(done) = early {
        let elapsed = start.elapsed();
        let answers = first_wrong(&records(i), &want);
        panic!(
            "round {round}: the OUT transfer ended unread after {elapsed:?} ({:?}, {} of {} \
             bytes sent), so it never stalled; {}",
            done.status,
            done.data.actual_length(),
            n * STALL_REQUEST_LEN,
            answers.as_deref().unwrap_or("every answer as due")
        );
    }
    let got = records(i);
    for _ in 0..transfers {
        future::block_on(out.next_complete())
            .into_result()
            .expect("bulk OUT");
    }
    if let Some(wrong) = first_wrong(&got, &want) {
        panic!("round {round}: {wrong}");
    }
}

/// At full speed: the host resends the data for every NAK, so every
/// park meets refused packets, at the move to the base and at the address
/// rewrite among them.
#[serial]
#[test]
#[ignore = "needs the adapter at full speed"]
fn refused_packets_at_full_speed_leave_every_request_whole() {
    assert_eq!(
        speed(),
        Some(Speed::Full),
        "the adapter must run at full speed: flash the image built with \
         `--features full-speed`, or put a full-speed hub in front of it"
    );
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    for round in 0..ROUNDS {
        stall_then_read(&i, &mut session, 1, round);
    }
}

/// At high speed: two transfers queued back to back, so the first packet
/// after an ACK comes without a PING.
#[serial]
#[test]
#[ignore = "needs the adapter at high speed"]
fn two_queued_transfers_at_high_speed_leave_every_request_whole() {
    assert_eq!(
        speed(),
        Some(Speed::High),
        "the adapter must run at high speed"
    );
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    for round in 0..ROUNDS {
        stall_then_read(&i, &mut session, 2, round);
    }
}

/// Sets the adapter's bus rate to `BENCH_BAUD`.
fn set_bus(i: &Interface, session: &mut Session) {
    let bps = env::var("BENCH_BAUD")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1_000_000);
    let mut out = Vec::new();
    session.encode_submit(&mut out, &Command::HostBaud { bps });
    send(i, out);
    let got = records(i);
    assert!(
        matches!(got[..], [Record::Done { kind: SET_BUS, .. }]),
        "SET_BUS {bps}: {got:?}"
    );
}

/// Arms one TEL burst on the bench servo. Returns its seq.
fn arm_tel(i: &Interface, session: &mut Session) -> u16 {
    let mut arm = [0u8; 4 * CHUNKS_MAX + 2];
    let (regs, count) = arm.split_at_mut(4 * CHUNKS_MAX);
    regs.copy_from_slice(&TEL_FIELDS.to_le_bytes());
    count.copy_from_slice(&TEL_ROWS.to_le_bytes());
    let mut p = [0u8; 2 + 4 * CHUNKS_MAX + 2];
    let n = build::write(&mut p, TEL_CHUNK0_ADDR, &arm).expect("tel arm");
    let mut out = Vec::new();
    let tag = session.encode_submit(
        &mut out,
        &Command::ExchangeStream {
            id: bench_id(),
            inst: Inst::instruction(Opcode::Write, 0),
            payload: &p[..n],
            window_us: TEL_WINDOW_US,
        },
    );
    send(i, out);
    tag.seq
}

fn get_status(i: &Interface) -> Result<usize, TransferError> {
    let control = Control {
        control_type: ControlType::Standard,
        recipient: Recipient::Interface,
        request: 0,
        value: 0,
        index: 0,
    };
    i.control_in_blocking(control, &mut [0; 2], Duration::from_secs(1))
}

/// B2, the SETUP flag beside a bulk completion: GET_STATUS in a loop on a
/// second thread while TEL streams run.
#[serial]
#[test]
#[ignore = "needs a servo at BENCH_ID"]
fn a_tel_stream_goes_on_under_control_requests() {
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    set_bus(&i, &mut session);
    let stop = Arc::new(AtomicBool::new(false));
    let (ok, failed) = (Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0)));
    let poller = {
        let (i, stop, ok, failed) = (i.clone(), stop.clone(), ok.clone(), failed.clone());
        thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                let n = if get_status(&i).is_ok() { &ok } else { &failed };
                n.fetch_add(1, Ordering::Relaxed);
            }
        })
    };
    let mut ended = Vec::new();
    for round in 0..ROUNDS {
        let seq = arm_tel(&i, &mut session);
        let done = records(&i).into_iter().find_map(|r| match r {
            Record::Done { seq: s, result, .. } if s == seq => ExchangeResult::parse(&result),
            _ => None,
        });
        ended.push((round, done.map(|d| d.outcome)));
    }
    stop.store(true, Ordering::Relaxed);
    poller.join().expect("the GET_STATUS loop");
    let (ok, failed) = (ok.load(Ordering::Relaxed), failed.load(Ordering::Relaxed));
    let stopped: Vec<_> = ended
        .iter()
        .filter(|(_, o)| *o != Some(Outcome::Complete))
        .collect();
    assert!(ok > 0, "no GET_STATUS answered ({failed} failed)");
    assert!(
        stopped.is_empty(),
        "streams that did not end COMPLETE (GET_STATUS {ok} answered, {failed} failed): {stopped:?}"
    );
}

/// B2, the SETUP flag beside an IN completion at a new session:
/// OPEN_SESSION fired into a running TEL stream with a read pending. The
/// first GET_INFO of each new session is answered once, and no record of
/// the old session arrives in the new one.
#[serial]
#[test]
#[ignore = "needs a servo at BENCH_ID"]
fn open_session_into_a_running_stream_answers_the_first_get_info() {
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    set_bus(&i, &mut Session::new());
    for round in 0..ROUNDS {
        // The old session's seqs start at 1, so none of its records can
        // pass for the new session's first answer.
        let mut old = Session::new();
        old.encode_get_info(&mut Vec::new());
        arm_tel(&i, &mut old);
        let mut reader = i.bulk_in_queue(EP_IN);
        reader.submit(RequestBuffer::new(4096));
        // The burst is running and the reader is pending.
        sleep(Duration::from_millis(50 + (round % 5) as u64 * 20));
        open_session(&i).expect("OPEN_SESSION");
        reader.cancel_all();
        while reader.pending() > 0 {
            let _ = future::block_on(reader.next_complete());
        }
        let mut session = Session::new();
        let mut out = Vec::new();
        let info = session.encode_get_info(&mut out).seq;
        send(&i, out);
        let got = records(&i);
        assert!(
            matches!(
                got[..],
                [Record::Done { seq, kind: GET_INFO, .. }] if seq == info
            ),
            "round {round}: the new session read {got:?}, where its GET_INFO's DONE alone was due"
        );
    }
}

/// One GET_INFO DONE and one RAILS read DONE, `len` included.
const INFO_DONE_LEN: usize = HEADER + 1 + INFO_LEN;
const RAILS_DONE_LEN: usize = HEADER + 1 + 1;
/// GET_INFOs and RAILS reads whose DONEs fill one high-speed packet exactly,
/// so the adapter must end the IN transfer with a zero-length packet.
const PACKET_INFOS: usize = 6;
const PACKET_RAILS: usize = 26;
const PACKET_LEN: usize = 512;
const PACKET_ROUNDS: usize = 200;
const LONG_INFOS: usize = 102;
const LONG_ROUNDS: usize = 20;
/// The 12-byte PING record's first transfer.
const SPLIT_AT: usize = 5;

/// The seqs of `got` in arrival order and the records' total length.
/// Panics on any record but a DONE.
fn done_seqs(got: &[Record], round: usize) -> (Vec<u16>, usize) {
    let mut seqs = Vec::new();
    let mut total = 0;
    for r in got {
        let Record::Done { seq, result, .. } = r else {
            panic!("round {round}: {r:?} where a DONE was due");
        };
        seqs.push(*seq);
        total += HEADER + 1 + result.len();
    }
    (seqs, total)
}

#[serial]
#[test]
#[ignore = "needs the adapter"]
fn a_transfer_whose_responses_fill_a_packet_is_answered_whole() {
    assert_eq!(
        PACKET_INFOS * INFO_DONE_LEN + PACKET_RAILS * RAILS_DONE_LEN,
        PACKET_LEN,
        "the DONE sizes moved: choose counts whose DONEs total {PACKET_LEN} bytes"
    );
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    for round in 0..PACKET_ROUNDS {
        let mut out = Vec::new();
        let mut want = Vec::new();
        for _ in 0..PACKET_INFOS {
            want.push(session.encode_get_info(&mut out).seq);
        }
        for _ in 0..PACKET_RAILS {
            want.push(session.encode_rails(&mut out, 0, 0).seq);
        }
        send(&i, out);
        let got = records(&i);
        let (seqs, total) = done_seqs(&got, round);
        assert_eq!(seqs, want, "round {round}: DONEs missing or out of order");
        assert_eq!(
            total, PACKET_LEN,
            "round {round}: the DONEs total {total} bytes, not one packet"
        );
        assert!(
            got.iter().enumerate().all(|(n, r)| matches!(
                r,
                Record::Done { kind, .. }
                    if *kind == if n < PACKET_INFOS { GET_INFO } else { RAILS }
            )),
            "round {round}: a DONE echoes the wrong kind: {got:?}"
        );
    }
}

#[serial]
#[test]
#[ignore = "needs the adapter"]
fn a_transfer_of_102_requests_is_answered_in_full() {
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    for round in 0..LONG_ROUNDS {
        let mut out = Vec::new();
        let want: Vec<u16> = (0..LONG_INFOS)
            .map(|_| session.encode_get_info(&mut out).seq)
            .collect();
        send(&i, out);
        let (seqs, _) = done_seqs(&records(&i), round);
        assert_eq!(seqs, want, "round {round}: DONEs missing or out of order");
    }
}

/// A PING to [`PHANTOM_ID`]: 12 bytes, and its DONE (a TIMEOUT) needs no
/// servo.
#[serial]
#[test]
#[ignore = "needs the adapter"]
fn a_request_split_across_two_transfers_is_answered() {
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    for round in 0..ROUNDS {
        let mut out = Vec::new();
        let seq = session
            .encode_submit(
                &mut out,
                &Command::Exchange {
                    id: Id::new(PHANTOM_ID),
                    inst: Inst::instruction(Opcode::Ping, 0),
                    payload: &[],
                },
            )
            .seq;
        assert_eq!(out.len(), 12);
        let tail = out.split_off(SPLIT_AT);
        send(&i, out);
        send(&i, tail);
        let got = records(&i);
        assert!(
            matches!(
                got[..],
                [Record::Done { seq: s, kind: OSC_EXCHANGE, .. }] if s == seq
            ),
            "round {round}: the PING drew {got:?}, where one DONE was due"
        );
    }
}
