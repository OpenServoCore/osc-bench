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
//!
//! The receiver turn-on tests put masked work across the end of a bus
//! frame. The adapter turns its receiver back on from a vector that the main
//! loop masks while it serves one OUT packet, and it arms a frame while it
//! serves that packet. So the immediate requests behind a PING in one packet
//! are served under the mask while the PING's frame is on the wire. Each
//! round sends every variant once: the PING alone, the PING followed by k
//! GET_INFOs, and with the image's `instrument` feature the PING followed by k
//! GET_INFOs and one EDGE_DRAIN, by n EDGE_DRAINs, or behind one
//! EDGE_DRAIN. A variant with a drain also gives its reach. The capture is
//! reset ahead of the transfer and drained dry behind it, and the reach is
//! the time from the reply's captured break fall to the last drain served
//! inside the transfer. A reach of zero or more means the masked work was
//! still running when the reply began. They need a servo at `BENCH_ID` at
//! `BENCH_BAUD` and the adapter at high speed, and run once per bus rate.
//! The counts per variant print as one table, so `--nocapture` belongs on
//! the command line.
//!
//! ```text
//! BENCH_BAUD=3000000 cargo test --test usb_session masked_work_behind_a_ping \
//!     -- --ignored --nocapture --test-threads=1
//! ```
//!
//! Three ignored tests check the adapter's device side. A panic forced by
//! the instrument request leaves its cause in the crash record, the configuration
//! can be taken down and put back, and the descriptors the host read at
//! enumeration print for a comparison between two images.
//!
//! ```text
//! cargo test --test usb_session -- --ignored --nocapture --test-threads=1 \
//!     a_panic_leaves set_configuration_0 the_device_enumerates
//! ```

use std::collections::VecDeque;
use std::env;
use std::fmt::Write as _;
use std::ops::Range;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::thread::{self, sleep};
use std::time::{Duration, Instant};

use futures_lite::future;
use futures_timer::Delay;
use nusb::descriptors::language_id::US_ENGLISH;
use nusb::transfer::{Control, ControlType, Queue, Recipient, RequestBuffer, TransferError};
use nusb::{Device, DeviceId, DeviceInfo, Interface, Speed};
use osc_adapter_core::pipe::{IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use osc_adapter_core::server::{DRAIN_MAX, MAX_RESPONSE};
use osc_adapter_protocol::code::{BusMode, ErrorCode, Features, Outcome};
use osc_adapter_protocol::envelope::HEADER;
use osc_adapter_protocol::kind::{CAPTURE_RESET, GET_INFO, OSC_EXCHANGE, RAILS, SET_BUS};
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::result::{CAUSE_PANIC, Exchange, Info, RESET_SOFTWARE, RESET_WATCHDOG};
use osc_adapter_protocol::usb::{
    EP_IN, EP_OUT, INTERFACE, INTERFACE_CLASS, INTERFACE_PROTOCOL, INTERFACE_SUBCLASS,
    OPEN_SESSION, PID, VID,
};
use osc_bench::edges::{ReachError, capture_reach};
use osc_bench::osc::build_ping;
use osc_client::session::{Record, Session};
use osc_client::{BaudRate, Id, Inst, Opcode};
use osc_protocol::build;
use osc_protocol::tel::{CHUNKS_MAX, Chunk, Chunks};
use osc_servo_abi::table::control::addr::tel::TEL_CHUNK0_ADDR;
use osc_servo_abi::table::telemetry::addr::tick::{CURRENT_RAW, POS};
use serial_test::serial;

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

/// The adapter by its IDs and the class of its interface: other devices
/// share the test PID (adapter-protocol sec 11.1). The listing carries the
/// interfaces on Linux and macOS.
fn is_adapter(d: &DeviceInfo) -> bool {
    d.vendor_id() == VID
        && d.product_id() == PID
        && d.interfaces().any(|i| {
            (i.interface_number(), i.class(), i.subclass(), i.protocol())
                == (
                    INTERFACE,
                    INTERFACE_CLASS,
                    INTERFACE_SUBCLASS,
                    INTERFACE_PROTOCOL,
                )
        })
}

/// One request, encoded under `session`'s next seq.
fn encode(session: &mut Session, out: &mut Vec<u8>, req: &Request<'_>) -> u16 {
    session.encode(out, req).expect("the request encodes").seq
}

/// A PING to `id`.
fn ping(id: Id) -> Request<'static> {
    Request::OscExchange {
        id: id.as_byte(),
        inst: Inst::instruction(Opcode::Ping, 0).as_byte(),
        payload: &[],
    }
}

/// Claim the adapter the way WebUSB reopens it: no SET_CONFIGURATION.
fn claim() -> Interface {
    adapter_device()
        .open()
        .expect("open the osc-adapter")
        .claim_interface(INTERFACE)
        .expect("claim the osc-adapter")
}

fn open_session(i: &Interface) -> Result<usize, TransferError> {
    let control = Control {
        control_type: ControlType::Vendor,
        recipient: Recipient::Interface,
        request: OPEN_SESSION,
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
    encode(&mut Session::new(), &mut out, &Request::GetInfo);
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
    encode(&mut session, &mut out, &ping(bench_id()));
    encode(&mut session, &mut out, &Request::GetInfo);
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
/// The high-speed bulk packet size (adapter-protocol sec 11.2).
const BULK_MPS_HS: usize = 512;
/// The bench soaks' TEL burst: `pos` and `current_raw..=current_trough`,
/// 12 B rows, 4000 of them within 600 ms.
const TEL_FIELDS: Chunks = Chunks::two(Chunk::new(POS, 2), Chunk::new(CURRENT_RAW, 10));
const TEL_ROWS: u16 = 4000;
const TEL_WINDOW_US: u32 = 600_000;

fn speed() -> Option<Speed> {
    adapter_device().speed()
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
    // The record head, the exchange's id and inst, and the write's address.
    let data = [0u8; STALL_REQUEST_LEN - HEADER - 2 - 2];
    let mut p = [0u8; STALL_REQUEST_LEN];
    let len = build::write(&mut p, 0, &data).expect("write payload");
    let mut out = Vec::new();
    let seqs = (0..n)
        .map(|_| {
            let at = out.len();
            let req = Request::OscExchange {
                id: 0,
                inst: inst.as_byte(),
                payload: &p[..len],
            };
            let seq = encode(session, &mut out, &req);
            assert_eq!(out.len() - at, STALL_REQUEST_LEN);
            seq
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
            Record::Error { seq: s, kind: OSC_EXCHANGE, code: ErrorCode::BadId } if *s == seq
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

/// Sets the adapter's bus rate to `BENCH_BAUD` and returns it.
fn set_bus(i: &Interface, session: &mut Session) -> u32 {
    let bps = env::var("BENCH_BAUD")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1_000_000);
    let mut out = Vec::new();
    let req = Request::SetBus {
        mode: BusMode::Osc,
        bps,
    };
    encode(session, &mut out, &req);
    send(i, out);
    let got = records(i);
    assert!(
        matches!(got[..], [Record::Done { kind: SET_BUS, .. }]),
        "SET_BUS {bps}: {got:?}"
    );
    bps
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
    let req = Request::OscStream {
        window_us: TEL_WINDOW_US,
        id: bench_id().as_byte(),
        inst: Inst::instruction(Opcode::Write, 0).as_byte(),
        payload: &p[..n],
    };
    let seq = encode(session, &mut out, &req);
    send(i, out);
    seq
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
            Record::Done { seq: s, result, .. } if s == seq => Exchange::parse(&result).ok(),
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
        encode(&mut old, &mut Vec::new(), &Request::GetInfo);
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
        let info = encode(&mut session, &mut out, &Request::GetInfo);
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

/// One GET_INFO DONE, one RAILS read DONE and one CAPTURE_RESET DONE, `len`
/// included.
const INFO_DONE_LEN: usize = HEADER + 1 + Info::LEN;
const RAILS_DONE_LEN: usize = HEADER + 1 + 1;
const RESET_DONE_LEN: usize = HEADER + 1;
/// GET_INFOs, RAILS reads and CAPTURE_RESETs whose DONEs fill one high-speed
/// packet exactly, so the adapter must end the IN transfer with a
/// zero-length packet. GET_INFO and RAILS alone cannot: both DONEs are
/// multiples of 7 bytes.
const PACKET_INFOS: usize = 6;
const PACKET_RAILS: usize = 20;
const PACKET_RESETS: usize = 6;
const PACKET_LEN: usize = 512;
const PACKET_ROUNDS: usize = 200;
const LONG_INFOS: usize = 102;
const LONG_ROUNDS: usize = 20;
/// The 7-byte PING record's first transfer: its header.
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
#[ignore = "needs the adapter and its `instrument` feature"]
fn a_transfer_whose_responses_fill_a_packet_is_answered_whole() {
    assert_eq!(
        PACKET_INFOS * INFO_DONE_LEN
            + PACKET_RAILS * RAILS_DONE_LEN
            + PACKET_RESETS * RESET_DONE_LEN,
        PACKET_LEN,
        "the DONE sizes moved: choose counts whose DONEs total {PACKET_LEN} bytes"
    );
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    let info = adapter_info(&i, &mut session);
    assert!(
        info.features.has(Features::INSTRUMENT),
        "the adapter image lacks its `instrument` feature"
    );
    let kind_of = |n: usize| match n {
        _ if n < PACKET_INFOS => GET_INFO,
        _ if n < PACKET_INFOS + PACKET_RAILS => RAILS,
        _ => CAPTURE_RESET,
    };
    for round in 0..PACKET_ROUNDS {
        let mut out = Vec::new();
        let mut want = Vec::new();
        for _ in 0..PACKET_INFOS {
            want.push(encode(&mut session, &mut out, &Request::GetInfo));
        }
        for _ in 0..PACKET_RAILS {
            let rails = Request::Rails { state: 0, mask: 0 };
            want.push(encode(&mut session, &mut out, &rails));
        }
        for _ in 0..PACKET_RESETS {
            want.push(encode(&mut session, &mut out, &Request::CaptureReset));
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
            got.iter()
                .enumerate()
                .all(|(n, r)| matches!(r, Record::Done { kind, .. } if *kind == kind_of(n))),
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
            .map(|_| encode(&mut session, &mut out, &Request::GetInfo))
            .collect();
        send(&i, out);
        let (seqs, _) = done_seqs(&records(&i), round);
        assert_eq!(seqs, want, "round {round}: DONEs missing or out of order");
    }
}

/// A PING to [`PHANTOM_ID`]: 7 bytes, and its DONE (a TIMEOUT) needs no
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
        let seq = encode(&mut session, &mut out, &ping(Id::new(PHANTOM_ID)));
        assert_eq!(out.len(), 7);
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

/// Rounds of the receiver turn-on tests. Each round sends every variant
/// once, so drift over the sitting reaches every variant alike.
const TURN_ON_ROUNDS: usize = 1000;
/// GET_INFOs behind the PING. A GET_INFO's cost under the mask is not
/// counted, so the sweep runs up to the most the IN queue takes in one
/// section.
const TURN_ON_INFOS: [usize; 7] = [1, 2, 4, 8, 16, 32, 64];
/// EDGE_DRAINs of [`DRAIN_MAX`] behind the PING, up to the most the IN
/// queue takes in one section at the largest answer.
const TURN_ON_DRAINS: [usize; 3] = [1, 4, 15];
/// The host's bound on one exchange's records, far past the adapter's
/// window for a PING.
const TURN_ON_WAIT: Duration = Duration::from_millis(100);
/// Longer than the pacing gap that garble arms (64 byte times, protocol sec
/// 3.4). Past it, the next PING's frame starts while its packet is served,
/// not later from the pump.
const PACING_CLEAR: Duration = Duration::from_millis(2);
/// The largest EDGE_DRAIN answer holds `flags now fall_n rise_n` and
/// [`DRAIN_MAX`] ticks of each edge.
const DRAIN_DONE_MAX: usize = HEADER + 1 + 7 + 4 * DRAIN_MAX;
/// The PING request holds the record head and `id inst`.
const PING_REQUEST_LEN: usize = HEADER + 2;

/// An immediate request the turn-on variants put beside the PING.
#[derive(Clone, Copy)]
enum Immediate {
    Info,
    Drain,
}

impl Immediate {
    fn encode(self, session: &mut Session, out: &mut Vec<u8>) -> u16 {
        match self {
            Immediate::Info => encode(session, out, &Request::GetInfo),
            Immediate::Drain => drain_request(session, out),
        }
    }

    fn request_len(self) -> usize {
        match self {
            Immediate::Info => HEADER,
            Immediate::Drain => HEADER + 1,
        }
    }

    fn done_max(self) -> usize {
        match self {
            Immediate::Info => INFO_DONE_LEN,
            Immediate::Drain => DRAIN_DONE_MAX,
        }
    }
}

#[derive(Default)]
struct Tally {
    exchanges: u32,
    ok: u32,
    timeouts: u32,
    other: u32,
    garbled: u32,
    rtt_sum: Duration,
    rtt_n: u32,
    rtt_worst: Duration,
    /// Exchanges whose last drain ran at or after the reply's break fall.
    reached: u32,
    lost_reached: u32,
    /// Exchanges whose last drain ran before the reply's break fall.
    short: u32,
    lost_short: u32,
    unknown: u32,
    /// The least and the most reach in ticks.
    reach: Option<(i32, i32)>,
    /// The least and the most reach in ticks over the lost exchanges, and
    /// over the kept ones.
    lost_reach: Option<(i32, i32)>,
    kept_reach: Option<(i32, i32)>,
}

impl Tally {
    fn lost(&self) -> u32 {
        self.timeouts + self.other
    }
}

/// One arrangement of the transfer: the immediates ahead of the PING and
/// behind it.
struct Variant {
    label: String,
    ahead: Vec<Immediate>,
    behind: Vec<Immediate>,
    tally: Tally,
}

impl Variant {
    fn new(label: String, ahead: Vec<Immediate>, behind: Vec<Immediate>) -> Self {
        Self {
            label,
            ahead,
            behind,
            tally: Tally::default(),
        }
    }

    fn drains(&self) -> bool {
        self.ahead
            .iter()
            .chain(&self.behind)
            .any(|m| matches!(m, Immediate::Drain))
    }

    /// Whether one high-speed packet holds the transfer and an empty IN
    /// queue has a slot for every answer, so the adapter serves the whole
    /// transfer in one masked section.
    fn fits_one_section(&self) -> bool {
        let all: Vec<_> = self.ahead.iter().chain(&self.behind).collect();
        let len = PING_REQUEST_LEN + all.iter().map(|m| m.request_len()).sum::<usize>();
        let ahead_of_last: usize = all.iter().rev().skip(1).map(|m| m.done_max()).sum();
        len <= BULK_MPS_HS && ahead_of_last + MAX_RESPONSE <= IN_QUEUE_LEN
    }
}

/// The variants, the control first. The control is the PING alone in its
/// transfer.
fn turn_on_variants(instrument: bool) -> Vec<Variant> {
    let mut v = vec![Variant::new("PING alone".into(), vec![], vec![])];
    for k in TURN_ON_INFOS {
        v.push(Variant::new(
            format!("PING + {k} GET_INFO"),
            vec![],
            vec![Immediate::Info; k],
        ));
    }
    if instrument {
        for k in TURN_ON_INFOS {
            let mut behind = vec![Immediate::Info; k];
            behind.push(Immediate::Drain);
            v.push(Variant::new(
                format!("PING + {k} GET_INFO + EDGE_DRAIN"),
                vec![],
                behind,
            ));
        }
        for n in TURN_ON_DRAINS {
            v.push(Variant::new(
                format!("PING + {n} EDGE_DRAIN"),
                vec![],
                vec![Immediate::Drain; n],
            ));
        }
        v.push(Variant::new(
            "EDGE_DRAIN + PING".into(),
            vec![Immediate::Drain],
            vec![],
        ));
    }
    v
}

/// The bulk IN side of the turn-on tests: transfers stay queued between
/// exchanges, so no record waits on a fresh submit.
struct Reader {
    q: Queue<RequestBuffer>,
    session: Session,
    ready: VecDeque<Record>,
}

impl Reader {
    fn new(i: &Interface) -> Self {
        let mut q = i.bulk_in_queue(EP_IN);
        for _ in 0..2 {
            q.submit(RequestBuffer::new(4096));
        }
        Self {
            q,
            session: Session::new(),
            ready: VecDeque::new(),
        }
    }

    /// The next record, or `None` once `until` passes without one.
    fn next(&mut self, until: Instant) -> Option<Record> {
        loop {
            if let Some(r) = self.ready.pop_front() {
                return Some(r);
            }
            let left = until.checked_duration_since(Instant::now())?;
            let q = &mut self.q;
            let done =
                future::block_on(future::or(async { Some(q.next_complete().await) }, async {
                    Delay::new(left).await;
                    None
                }))?;
            self.session.on_bytes(&done.into_result().expect("bulk IN"));
            self.q.submit(RequestBuffer::new(4096));
            while let Some(r) = self.session.next_record().expect("records parse") {
                self.ready.push_back(r);
            }
        }
    }

    /// Reads and drops records until the adapter goes quiet.
    fn drain(&mut self) {
        while self.next(Instant::now() + QUIET).is_some() {}
    }
}

fn adapter_info(i: &Interface, session: &mut Session) -> Info {
    let mut out = Vec::new();
    let seq = encode(session, &mut out, &Request::GetInfo);
    send(i, out);
    match &records(i)[..] {
        [
            Record::Done {
                seq: s,
                kind: GET_INFO,
                result,
            },
        ] if *s == seq => Info::parse(result).expect("INFO parses"),
        got => panic!("GET_INFO drew {got:?}"),
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Verdict {
    Ok,
    Timeout,
    Other,
}

/// Where the masked work stood when the reply's break fell, for a variant
/// with an EDGE_DRAIN in its transfer.
#[derive(Clone, Copy, Debug)]
enum Reach {
    /// The last drain of the transfer ran this many ticks after the reply's
    /// break fall, negative when it ran before (`capture_reach`).
    Ticks(i32),
    /// No reach: a capture lapped, a drain went unanswered, or no reply
    /// decoded from the capture.
    Unknown,
}

/// What one exchange gave: the verdict, the time to the PING's DONE,
/// whether its result carries garble, and the reach when the transfer held
/// a drain, with the count of edges its last drain returned.
struct Seen {
    verdict: Verdict,
    rtt: Option<Duration>,
    garbled: bool,
    reach: Option<Reach>,
    last_edges: Option<u32>,
}

/// Sends one request in its own transfer and returns its DONE's result.
fn immediate_done(
    i: &Interface,
    session: &mut Session,
    reader: &mut Reader,
    encode: impl FnOnce(&mut Session, &mut Vec<u8>) -> u16,
) -> Option<Vec<u8>> {
    let mut out = Vec::new();
    let seq = encode(session, &mut out);
    send(i, out);
    let until = Instant::now() + TURN_ON_WAIT;
    while let Some(r) = reader.next(until) {
        if let Record::Done { seq: s, result, .. } = r
            && s == seq
        {
            return Some(result);
        }
    }
    None
}

fn drain_request(session: &mut Session, out: &mut Vec<u8>) -> u16 {
    let max = DRAIN_MAX as u8;
    encode(session, out, &Request::EdgeDrain { max })
}

/// The adapter's tick rate, and its ticks per bit at the bus rate.
#[derive(Clone, Copy)]
struct Clock {
    ticks_per_us: u32,
    bit_ticks: u32,
}

/// One transfer of `ahead`, a PING to `BENCH_ID` and `behind`, read until
/// the PING's DONE and every immediate's DONE are in. A PING that ends
/// otherwise than COMPLETE or TIMEOUT, an answer missing within
/// [`TURN_ON_WAIT`] and a record no request of the transfer owns count as
/// other. A transfer that holds a drain starts on a reset capture and is
/// followed by drains until the capture runs dry, for its reach.
fn exchange_beside(
    i: &Interface,
    session: &mut Session,
    reader: &mut Reader,
    v: &Variant,
    clock: Clock,
) -> Seen {
    let drains = v.drains();
    let began = Instant::now();
    let reset = !drains
        || immediate_done(i, session, reader, |s, out| {
            encode(s, out, &Request::CaptureReset)
        })
        .is_some();
    let mut out = Vec::new();
    let mut owed: Vec<(u16, Immediate)> = v
        .ahead
        .iter()
        .map(|&m| (m.encode(session, &mut out), m))
        .collect();
    let ping = encode(session, &mut out, &ping(bench_id()));
    owed.extend(v.behind.iter().map(|&m| (m.encode(session, &mut out), m)));
    let drain_seqs: Vec<u16> = owed
        .iter()
        .filter(|(_, m)| matches!(m, Immediate::Drain))
        .map(|&(seq, _)| seq)
        .collect();
    let mut masked: Vec<(u16, Vec<u8>)> = Vec::new();
    let start = Instant::now();
    send(i, out);
    let until = start + TURN_ON_WAIT;
    let mut done = None;
    let mut stray = false;
    while done.is_none() || !owed.is_empty() {
        let Some(r) = reader.next(until) else {
            break;
        };
        match r {
            Record::Done {
                seq,
                kind: OSC_EXCHANGE,
                result,
            } if seq == ping => done = Some((Exchange::parse(&result).ok(), start.elapsed())),
            Record::Error { seq, .. } if seq == ping => done = Some((None, start.elapsed())),
            Record::Frame { seq, .. } if seq == ping => {}
            Record::Done { seq, result, .. } if owed.iter().any(|&(s, _)| s == seq) => {
                owed.retain(|&(s, _)| s != seq);
                if drain_seqs.contains(&seq) {
                    masked.push((seq, result));
                }
            }
            _ => stray = true,
        }
    }
    let Some((result, rtt)) = done else {
        reader.drain();
        return Seen {
            verdict: Verdict::Other,
            rtt: None,
            garbled: false,
            reach: drains.then_some(Reach::Unknown),
            last_edges: None,
        };
    };
    if !owed.is_empty() {
        reader.drain();
    }
    let mut last_edges = None;
    let reach = drains.then(|| {
        let mut after = Vec::new();
        while after.len() < 16 {
            let Some(r) = immediate_done(i, session, reader, drain_request) else {
                return Reach::Unknown;
            };
            let dry = r.get(5..7) == Some(&[0, 0]);
            after.push(r);
            if dry {
                break;
            }
        }
        masked.sort_by_key(|&(seq, _)| drain_seqs.iter().position(|&s| s == seq));
        let masked: Vec<Vec<u8>> = masked.into_iter().map(|(_, r)| r).collect();
        // A drain result opens with `flags(1) now(4) fall_n(1) rise_n(1)`.
        last_edges = masked
            .last()
            .and_then(|r| Some(u32::from(*r.get(5)?) + u32::from(*r.get(6)?)));
        if !reset || masked.len() != drain_seqs.len() {
            return Reach::Unknown;
        }
        let span = began.elapsed().as_micros() as u64 * u64::from(clock.ticks_per_us);
        let span = u32::try_from(span).unwrap_or(u32::MAX);
        let sent = build_ping(bench_id().as_byte());
        match capture_reach(&masked, &after, &sent, clock.bit_ticks, span) {
            Ok(t) => Reach::Ticks(t),
            Err(ReachError::Impossible { reach, span }) => panic!(
                "{}: a reach of {reach} ticks in an exchange of {span} ticks cannot happen, \
                 so the reach column is computed wrong",
                v.label
            ),
            Err(_) => Reach::Unknown,
        }
    });
    let garbled = result.is_some_and(|r| r.garble > 0);
    let verdict = match result.map(|r| r.outcome) {
        _ if stray || !owed.is_empty() => Verdict::Other,
        Some(Outcome::Complete) => Verdict::Ok,
        Some(Outcome::Timeout { .. }) => Verdict::Timeout,
        _ => Verdict::Other,
    };
    Seen {
        verdict,
        rtt: Some(rtt),
        garbled,
        reach,
        last_edges,
    }
}

impl Tally {
    fn add(&mut self, seen: &Seen) {
        self.exchanges += 1;
        match seen.verdict {
            Verdict::Ok => self.ok += 1,
            Verdict::Timeout => self.timeouts += 1,
            Verdict::Other => self.other += 1,
        }
        self.garbled += u32::from(seen.garbled);
        if let Some(rtt) = seen.rtt {
            self.rtt_sum += rtt;
            self.rtt_n += 1;
            self.rtt_worst = self.rtt_worst.max(rtt);
        }
        let lost = u32::from(seen.verdict != Verdict::Ok);
        match seen.reach {
            None => {}
            Some(Reach::Unknown) => self.unknown += 1,
            Some(Reach::Ticks(t)) => {
                if t >= 0 {
                    self.reached += 1;
                    self.lost_reached += lost;
                } else {
                    self.short += 1;
                    self.lost_short += lost;
                }
                widen(&mut self.reach, t);
                widen(
                    if lost > 0 {
                        &mut self.lost_reach
                    } else {
                        &mut self.kept_reach
                    },
                    t,
                );
            }
        }
    }
}

fn widen(range: &mut Option<(i32, i32)>, t: i32) {
    *range = Some(range.map_or((t, t), |(lo, hi)| (lo.min(t), hi.max(t))));
}

fn turn_on_table(bps: u32, ticks_per_us: u32, variants: &[Variant]) -> String {
    let mut t = format!(
        "receiver turn-on at {bps} bit/s, servo {}\n\
         {:<32} {:>9} {:>6} {:>8} {:>6} {:>8} {:>9} {:>10}   \
         {:>7} {:>12} {:>5} {:>10} {:>7} {:>20} {:>20} {:>20}\n",
        bench_id().as_byte(),
        "variant",
        "exchanges",
        "ok",
        "timeouts",
        "other",
        "garbled",
        "rtt mean",
        "rtt worst",
        "reached",
        "lost/reached",
        "short",
        "lost/short",
        "unknown",
        "reach us min..max",
        "lost reach us",
        "kept reach us"
    );
    let us = |ticks: i32| f64::from(ticks) / f64::from(ticks_per_us.max(1));
    for v in variants {
        let s = &v.tally;
        let mean = s.rtt_sum.as_micros() / u128::from(s.rtt_n.max(1));
        let _ = write!(
            t,
            "{:<32} {:>9} {:>6} {:>8} {:>6} {:>8} {:>6} us {:>7} us",
            v.label,
            s.exchanges,
            s.ok,
            s.timeouts,
            s.other,
            s.garbled,
            mean,
            s.rtt_worst.as_micros()
        );
        if v.drains() {
            let range = |r: Option<(i32, i32)>| {
                r.map_or("-".into(), |(lo, hi)| {
                    format!("{:.1}..{:.1}", us(lo), us(hi))
                })
            };
            let _ = write!(
                t,
                "   {:>7} {:>12} {:>5} {:>10} {:>7} {:>20} {:>20} {:>20}",
                s.reached,
                s.lost_reached,
                s.short,
                s.lost_short,
                s.unknown,
                range(s.reach),
                range(s.lost_reach),
                range(s.kept_reach)
            );
        }
        t.push('\n');
    }
    t
}

/// Runs every variant [`TURN_ON_ROUNDS`] times and returns the table. Panics
/// unless the control lost nothing, and with `gate` unless every variant,
/// the EDGE_DRAIN ones among them, ran and lost nothing.
fn masked_work_behind_a_ping(gate: bool) -> String {
    assert_eq!(
        speed(),
        Some(Speed::High),
        "the adapter must run at high speed: one packet then holds each transfer, \
         and the adapter serves it in one masked section"
    );
    let i = claim();
    open_session(&i).expect("OPEN_SESSION");
    let mut session = Session::new();
    let bps = set_bus(&i, &mut session);
    let info = adapter_info(&i, &mut session);
    assert_eq!(info.bps, bps, "INFO reports the rate SET_BUS set");
    let clock = Clock {
        ticks_per_us: info.ticks_per_us,
        bit_ticks: (u64::from(info.ticks_per_us) * 1_000_000 / u64::from(bps)) as u32,
    };
    let instrument = info.features.has(Features::INSTRUMENT);
    if !instrument {
        println!(
            "EDGE_DRAIN variants skipped: the image has no `instrument` feature (INFO features \
             {:#06x})",
            info.features.0
        );
    }
    assert!(
        instrument || !gate,
        "the gate runs the EDGE_DRAIN variants: flash the image built with its `instrument` feature"
    );
    let mut variants = turn_on_variants(instrument);
    for v in &variants {
        assert!(
            v.fits_one_section(),
            "{}: the transfer outgrows one packet or the IN queue's slots",
            v.label
        );
    }
    let mut reader = Reader::new(&i);
    let first = exchange_beside(&i, &mut session, &mut reader, &variants[0], clock);
    assert_eq!(
        first.verdict,
        Verdict::Ok,
        "no servo answers a PING at BENCH_ID {} at {bps} bit/s",
        bench_id().as_byte()
    );
    // With BENCH_REACH_EACH set, each exchange with a reach prints a line.
    // A drain copies its edges into the answer after it reads `now`, so the
    // last drain's edge count sizes the masked work left behind that `now`.
    let each = env::var_os("BENCH_REACH_EACH").is_some();
    for _ in 0..TURN_ON_ROUNDS {
        for v in &mut variants {
            let seen = exchange_beside(&i, &mut session, &mut reader, v, clock);
            if let (true, Some(Reach::Ticks(t))) = (each, seen.reach) {
                println!(
                    "reach {:<32} {:>8.2} us {:?} garbled {} last drain edges {}",
                    v.label,
                    f64::from(t) / f64::from(clock.ticks_per_us.max(1)),
                    seen.verdict,
                    seen.garbled,
                    seen.last_edges.unwrap_or(0)
                );
            }
            v.tally.add(&seen);
            if seen.verdict != Verdict::Ok {
                sleep(PACING_CLEAR);
            }
        }
    }
    let table = turn_on_table(bps, info.ticks_per_us, &variants);
    println!("{table}");
    assert_eq!(
        variants[0].tally.lost(),
        0,
        "the control lost exchanges, so the variants' counts say nothing:\n{table}"
    );
    if gate {
        let lost: Vec<&str> = variants
            .iter()
            .filter(|v| v.tally.lost() > 0)
            .map(|v| v.label.as_str())
            .collect();
        assert!(
            lost.is_empty(),
            "variants that lost exchanges: {lost:?}\n{table}"
        );
    }
    table
}

/// Counts what each variant loses. The test judges the control alone: the
/// bench reads the variants off the table.
#[serial]
#[test]
#[ignore = "needs a servo at BENCH_ID and the adapter at high speed"]
fn masked_work_behind_a_ping_is_counted_per_variant() {
    masked_work_behind_a_ping(false);
}

/// The same run, passing only when no variant loses an exchange.
#[serial]
#[test]
#[ignore = "needs a servo at BENCH_ID, the adapter at high speed and its `instrument` feature"]
fn masked_work_behind_a_ping_loses_no_reply() {
    masked_work_behind_a_ping(true);
}

/// The WCH-LinkE image's flash: the APP slot behind WCH's 8 KiB IAP loader,
/// 120 KiB from 0x2000 (the board's `memory.x`).
const APP_FLASH: Range<u32> = 0x0000_2000..0x0002_0000;
/// How long the adapter may take to reset, enumerate again and open a
/// session.
const COME_BACK: Duration = Duration::from_secs(3);
/// The WCH-LinkE image's product string.
const PRODUCT: &str = "osc-adapter-wchlinke";
/// The servos' boot after the rails come on, as the hardware suite waits.
const RAILS_BOOT: Duration = Duration::from_millis(300);

fn adapter_device() -> DeviceInfo {
    nusb::list_devices()
        .expect("list USB devices")
        .find(is_adapter)
        .expect("an osc-adapter on USB")
}

fn bench_rate() -> BaudRate {
    let bps = env::var("BENCH_BAUD")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1_000_000);
    BaudRate::from_hz(bps).unwrap_or_else(|| panic!("BENCH_BAUD {bps} is not an osc rate"))
}

/// Waits until an osc-adapter with a device id other than `old` is on USB,
/// then until a client opens a session on it. Returns both times from
/// `from`, and the client.
fn come_back(
    old: DeviceId,
    from: Instant,
) -> (
    Duration,
    Duration,
    osc_client::blocking::Client<osc_client::nusb::NusbPipe>,
) {
    let back = loop {
        let listed = nusb::list_devices()
            .expect("list USB devices")
            .any(|d| is_adapter(&d) && d.id() != old);
        if listed {
            break from.elapsed();
        }
        assert!(
            from.elapsed() < COME_BACK,
            "the adapter was not on USB again within {COME_BACK:?}"
        );
        sleep(Duration::from_millis(10));
    };
    loop {
        let client = osc_client::nusb::NusbPipe::open()
            .map_err(osc_client::Error::from)
            .and_then(osc_client::blocking::Client::connect);
        match client {
            Ok(c) => return (back, from.elapsed(), c),
            Err(e) => assert!(
                from.elapsed() < COME_BACK,
                "no session within {COME_BACK:?} of the panic request: {e}"
            ),
        }
        sleep(Duration::from_millis(10));
    }
}

/// The instrument request panics the adapter through core's division-by-zero
/// function, and the panic handler records it and resets. Pass: the adapter
/// is on USB again and opens a session within 3 s of the request (both
/// times print). Its INFO then holds `crash_seq` one past the one before,
/// `cause` `CAUSE_PANIC`, `addr` nonzero inside the image's flash, a reset
/// cause with the software bit set and the independent watchdog bit clear,
/// and `resets` one past the one before. RAILS off and RAILS on are
/// answered, and a PING to `BENCH_ID` at `BENCH_BAUD` completes after the
/// rails are on. Needs the image with its `instrument` feature (the default) and
/// a servo at `BENCH_ID` powered from the adapter's rails.
#[serial]
#[test]
#[ignore = "needs a servo at BENCH_ID on the adapter's rails and the adapter's `instrument` feature"]
fn a_panic_leaves_its_cause_in_the_crash_record() {
    let old = adapter_device().id();
    let pipe = osc_client::nusb::NusbPipe::open().expect("open with OPEN_SESSION");
    let mut c = osc_client::blocking::Client::connect(pipe).expect("GET_INFO answered");
    let before = c.info();
    assert!(
        before.features.has(Features::INSTRUMENT),
        "the adapter image lacks its `instrument` feature"
    );
    let sent = Instant::now();
    c.panic_adapter().expect("ADAPTER_PANIC sent");
    drop(c);
    let (listed, open, mut c) = come_back(old, sent);
    println!("on USB again after {listed:?}, session open after {open:?}");
    let (b, a) = (before.diag, c.info().diag);
    println!("diag before: {b:?}");
    println!("diag after:  {a:?}");
    assert_eq!(a.crash_seq, b.crash_seq.wrapping_add(1), "crash_seq");
    assert_eq!(a.cause, CAUSE_PANIC, "cause {:#010x}", a.cause);
    assert!(
        a.addr != 0 && APP_FLASH.contains(&a.addr),
        "addr {:#010x} outside the image's flash {APP_FLASH:#x?}",
        a.addr
    );
    assert_ne!(
        a.reset & RESET_SOFTWARE,
        0,
        "reset {:#04x}: no software reset",
        a.reset
    );
    assert_eq!(
        a.reset & RESET_WATCHDOG,
        0,
        "reset {:#04x}: a watchdog reset",
        a.reset
    );
    assert_eq!(a.resets, b.resets.wrapping_add(1), "resets");
    c.set_rails(false, false).expect("RAILS off answered");
    c.set_rails(true, true).expect("RAILS on answered");
    sleep(RAILS_BOOT);
    c.bus_baud(bench_rate()).expect("SET_BUS");
    c.ping(bench_id()).expect("a PING after the rails are on");
}

/// Claims interface 0 of `device`, retrying while the host brings the
/// interface back after a configuration change.
fn claim_on(device: &Device) -> Interface {
    let start = Instant::now();
    loop {
        match device.claim_interface(INTERFACE) {
            Ok(i) => return i,
            Err(e) => assert!(
                start.elapsed() < Duration::from_secs(1),
                "claim after SET_CONFIGURATION(1): {e}"
            ),
        }
        sleep(Duration::from_millis(10));
    }
}

/// Sends SET_CONFIGURATION(0), retrying while nusb still counts the
/// interface as claimed: that was seen to outlast the drop of its handle.
fn unconfigure(device: &Device) {
    let start = Instant::now();
    while let Err(e) = device.set_configuration(0) {
        assert!(
            start.elapsed() < Duration::from_secs(1),
            "SET_CONFIGURATION(0): {e}"
        );
        sleep(Duration::from_millis(10));
    }
}

/// SET_CONFIGURATION(0) closes the bulk pair and ends the session, and
/// SET_CONFIGURATION(1) opens the pair on DATA0. Pass: both requests
/// complete, then OPEN_SESSION is accepted and one GET_INFO is answered
/// alone. nusb sends SET_CONFIGURATION only while no interface of the
/// device is claimed: on macOS it refuses the call itself, and Linux usbfs
/// answers it with EBUSY. So the test releases the interface of its open
/// session first. The release sends the adapter nothing, so its session is
/// still open when SET_CONFIGURATION(0) arrives. nusb cannot set a
/// configuration on Windows.
#[cfg(not(windows))]
#[serial]
#[test]
#[ignore = "needs the adapter"]
fn set_configuration_0_then_1_reopens_the_pipe() {
    let device = adapter_device().open().expect("open the osc-adapter");
    {
        let i = claim_on(&device);
        open_session(&i).expect("OPEN_SESSION");
        adapter_info(&i, &mut Session::new());
    }
    unconfigure(&device);
    device.set_configuration(1).expect("SET_CONFIGURATION(1)");
    let i = claim_on(&device);
    open_session(&i).expect("OPEN_SESSION after SET_CONFIGURATION(1)");
    get_info(&i);
    let got = records(&i);
    assert!(only_info(&got), "expected INFO alone, got {got:?}");
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().fold(String::new(), |mut s, b| {
        let _ = write!(s, "{b:02x}");
        s
    })
}

/// Prints the link speed and the device, configuration and string
/// descriptors the host holds for the adapter, for the bench to compare
/// between two images line by line. Pass: the product string is the
/// image's, the serial is 24 hex digits and the configuration asks for
/// 500 mA.
#[serial]
#[test]
#[ignore = "needs the adapter"]
fn the_device_enumerates_with_the_pinned_descriptors() {
    let info = adapter_device();
    println!("speed: {:?}", info.speed());
    println!(
        "ids: {:04x}:{:04x} bcdDevice {:04x} class {:02x} {:02x} {:02x}",
        info.vendor_id(),
        info.product_id(),
        info.device_version(),
        info.class(),
        info.subclass(),
        info.protocol()
    );
    println!("manufacturer: {:?}", info.manufacturer_string());
    println!("product: {:?}", info.product_string());
    println!("serial: {:?}", info.serial_number());
    let device = info.open().expect("open the osc-adapter");
    let timeout = Duration::from_secs(1);
    match device.get_descriptor(1, 0, 0, timeout) {
        Ok(d) => {
            println!("device descriptor: {}", hex(&d));
            for (name, at) in [("product", 15), ("serial", 16)] {
                let s = d
                    .get(at)
                    .map(|&idx| device.get_string_descriptor(idx, US_ENGLISH, timeout));
                println!("string {name}: {s:?}");
            }
        }
        Err(e) => println!("device descriptor: not read ({e})"),
    }
    for config in device.configurations() {
        let descs: Vec<String> = config.descriptors().map(|d| hex(&d)).collect();
        println!(
            "configuration {}: {}",
            config.configuration_value(),
            descs.join(" ")
        );
    }
    assert_eq!(info.product_string(), Some(PRODUCT), "product string");
    let serial = info.serial_number().expect("a serial number string");
    assert!(
        serial.len() == 24 && serial.bytes().all(|b| b.is_ascii_hexdigit()),
        "serial {serial:?} is not 24 hex digits"
    );
    let config = device
        .active_configuration()
        .expect("the adapter is configured");
    assert_eq!(u32::from(config.max_power()) * 2, 500, "bMaxPower in mA");
}
