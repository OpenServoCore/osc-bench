//! MGMT SAVE and FACTORY stall: the time from the end of the request on the
//! wire to the start of its ack on the wire (protocol sec 8.4, sec 8.5). The
//! servo fetches no code while a flash page is erased or programmed, so it
//! stays silent for the whole store, and the stall is the exchange's
//! TURNAROUND ([`crate::osc`]) read off the edge capture.
//!
//! The capture timer is 16 bits wide and the client extends each tick to the
//! engine's 32-bit domain on one forward chain (`osc_client::wire`): an edge
//! places at the first 32-bit tick at or after its predecessor, and only an
//! empty drain lifts the chain to 4096 ticks under that drain's `now`. A quiet
//! stretch of any length therefore places exactly while no two consecutive
//! drains sit [`PLACEMENT_SPAN_TICKS`] or more apart, the wire release
//! counting as the first; past that the reply can land whole wraps early. A
//! sample whose drains break the bound is refused rather than read.

use osc_protocol::wire::ResultCode;

use crate::edges::BStamp;
use crate::osc::{ExchangeError, parse_exchange};

/// The widest drain spacing that keeps every edge on its true tick: one wrap
/// of the 16-bit capture less the client's 4096-tick anchor guard. It also
/// covers the echo's seed while the request's own wire time stays under the
/// guard (a 6-byte MGMT frame at 500 kbaud takes about 150 us, 2700 ticks).
pub const PLACEMENT_SPAN_TICKS: u32 = 0x1_0000 - 4096;

/// One instruction's capture plus what places its edges in time.
#[derive(Clone, Debug, Default)]
pub struct TimedCapture {
    pub stamps: Vec<BStamp>,
    /// The tick the adapter released the wire after the request.
    pub release: u32,
    /// The `now` of every drain in the window, in drain order.
    pub drain_nows: Vec<u32>,
}

impl TimedCapture {
    /// The widest spacing between consecutive drains, starting at the release.
    pub fn widest_drain_spacing(&self) -> u32 {
        let mut prev = self.release;
        let mut widest = 0;
        for &now in &self.drain_nows {
            widest = widest.max(now.wrapping_sub(prev));
            prev = now;
        }
        widest
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StallError {
    /// The capture holds no clean exchange.
    Exchange(ExchangeError),
    /// The servo answered, but not OK (torque on answers `access`).
    Refused(Option<ResultCode>),
    /// Two drains sat too far apart for the reply's tick to be trusted.
    Unplaced { widest_ticks: u32 },
}

impl std::fmt::Display for StallError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Exchange(e) => write!(f, "{e}"),
            Self::Refused(r) => write!(f, "the servo answered {r:?}, not Ok"),
            Self::Unplaced { widest_ticks } => write!(
                f,
                "two drains sat {widest_ticks} ticks apart, at or over the \
                 {PLACEMENT_SPAN_TICKS}-tick placement span"
            ),
        }
    }
}

impl std::error::Error for StallError {}

/// The stall of `sent` in capture ticks: request wire end to ack break fall.
pub fn stall_ticks(cap: &TimedCapture, sent: &[u8], bit_ticks: u32) -> Result<u32, StallError> {
    let ex = parse_exchange(&cap.stamps, sent, bit_ticks).map_err(StallError::Exchange)?;
    if ex.status.result != Some(ResultCode::Ok) {
        return Err(StallError::Refused(ex.status.result));
    }
    let widest_ticks = cap.widest_drain_spacing();
    if widest_ticks >= PLACEMENT_SPAN_TICKS {
        return Err(StallError::Unplaced { widest_ticks });
    }
    Ok(ex.turnaround_ticks)
}

/// Minimum, median and maximum of a sample set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spread {
    pub n: usize,
    pub min: f64,
    pub median: f64,
    pub max: f64,
}

impl Spread {
    /// `None` for an empty set. An even count takes the mean of the middle two.
    pub fn of(xs: &[f64]) -> Option<Self> {
        let mut s = xs.to_vec();
        s.sort_by(f64::total_cmp);
        let n = s.len();
        let median = match n {
            0 => return None,
            _ if n % 2 == 1 => s[n / 2],
            _ => (s[n / 2 - 1] + s[n / 2]) / 2.0,
        };
        Some(Self {
            n,
            min: s[0],
            median,
            max: s[n - 1],
        })
    }
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;

    use osc_adapter_core::server::{DRAIN_MAX, MAX_REQUEST, MAX_RESPONSE};
    use osc_adapter_protocol::code::Features;
    use osc_adapter_protocol::envelope;
    use osc_adapter_protocol::request::Request;
    use osc_adapter_protocol::response;
    use osc_adapter_protocol::result::{EdgeLists, Info};
    use osc_client::blocking::Client;
    use osc_client::pipe::{Pipe, PipeError};
    use osc_client::wire::{Level, WireEdge};
    use osc_protocol::buf::FrameBuf;
    use osc_protocol::wire::{Id, Inst};

    use super::*;
    use crate::edges::stamps_from_capture;
    use crate::edges::tests::frame_edges;
    use crate::osc::build_save;

    /// 18 MHz engine ticks, the adapter's domain.
    const TICKS_PER_US: u32 = 18;
    const TICKS_PER_MS: u32 = 1000 * TICKS_PER_US;
    /// 1 Mbaud.
    const BIT: u32 = 18;
    /// The u16 capture wrap.
    const WRAP: u32 = 0x1_0000;

    /// The adapter's end for edge drains: true 32-bit edge ticks in, the
    /// u16 low halves and the drain's `now` out, exactly as `EDGE_DRAIN`
    /// ships them (adapter-protocol sec 9.2).
    struct Adapter {
        now: u32,
        edges: Vec<WireEdge>,
        falls_at: usize,
        rises_at: usize,
        out: VecDeque<Vec<u8>>,
    }

    impl Adapter {
        fn new(edges: Vec<WireEdge>) -> Self {
            Self {
                now: 0,
                edges,
                falls_at: 0,
                rises_at: 0,
                out: VecDeque::new(),
            }
        }

        fn captured(&self, level: Level) -> Vec<u16> {
            self.edges
                .iter()
                .filter(|e| e.level == level && self.now.wrapping_sub(e.tick) < u32::MAX / 2)
                .map(|e| e.tick as u16)
                .collect()
        }

        fn answer(&mut self, seq: u16, req: Request<'_>) {
            let mut buf = [0u8; MAX_RESPONSE];
            let kind = req.kind();
            let n = match req {
                Request::GetInfo => {
                    let mut info = Info::default();
                    info.features = Features(Features::INSTRUMENT);
                    info.ticks_per_us = TICKS_PER_US;
                    info.max_request = MAX_REQUEST as u16;
                    info.max_response = MAX_RESPONSE as u16;
                    response::done(&mut buf, seq, kind, &info)
                }
                Request::EdgeDrain { max } => {
                    let max = usize::from(max).min(DRAIN_MAX);
                    let falls = self.captured(Level::Low);
                    let rises = self.captured(Level::High);
                    let f = &falls[self.falls_at..(self.falls_at + max).min(falls.len())];
                    let r = &rises[self.rises_at..(self.rises_at + max).min(rises.len())];
                    self.falls_at += f.len();
                    self.rises_at += r.len();
                    let mut edges = EdgeLists::default();
                    edges.now = self.now;
                    edges.falls = f;
                    edges.rises = r;
                    response::done(&mut buf, seq, kind, &edges)
                }
                Request::CaptureReset => {
                    self.falls_at = self.captured(Level::Low).len();
                    self.rises_at = self.captured(Level::High).len();
                    response::done(&mut buf, seq, kind, &())
                }
                _ => panic!("the test adapter serves no kind {kind:#04x}"),
            };
            let n = n.expect("a record fits MAX_RESPONSE");
            self.out.push_back(buf[..n].to_vec());
        }
    }

    impl Pipe for Adapter {
        async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
            let (rec, _) = envelope::split(bytes, MAX_REQUEST)
                .expect("a request within MAX_REQUEST")
                .expect("a whole request");
            let req = Request::parse(rec.kind, rec.body).expect("a request that parses");
            self.answer(rec.seq, req);
            Ok(())
        }

        async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
            self.out.pop_front().ok_or(PipeError::Stalled)
        }
    }

    /// An empty OK status from `id`: the MGMT ack.
    fn ack(id: u8) -> Vec<u8> {
        let mut b = FrameBuf::<16>::new();
        b.start(Id::new(id), Inst::status(ResultCode::Ok, false));
        b.finish(0).unwrap().seal();
        b.frame()[1..].to_vec()
    }

    /// One SAVE exchange on the wire: the request from `start`, its ack
    /// `stall` ticks after the request's last stop bit. Returns the edges,
    /// the release tick and the ack's wire end.
    fn exchange(start: u32, stall: u32) -> (Vec<WireEdge>, u32, u32) {
        let (b, s) = (BIT as i64, start as i64);
        let sent = build_save(1);
        let reply = ack(1);
        let mut edges = Vec::new();
        frame_edges(s, b, 2 * b, 10 * b, &sent, true, &mut edges);
        let echo_end = start.wrapping_add((12 + 10 * sent.len() as u32) * BIT);
        let ack_fall = echo_end.wrapping_add(stall);
        frame_edges(ack_fall as i64, b, 5 * b, 10 * b, &reply, true, &mut edges);
        // frame_edges sorts by raw u32; restore wire order across the wrap.
        edges.sort_by_key(|e| e.tick.wrapping_sub(start));
        let ack_end = ack_fall.wrapping_add((15 + 10 * reply.len() as u32) * BIT);
        (edges, echo_end.wrapping_add(2 * BIT), ack_end)
    }

    /// Run the bench's capture loop over the test adapter: reset, then a
    /// drain-until-empty at each of `polls` (ticks after the release), as
    /// `Wire::send_timed` does at its poll cadence.
    fn capture(edges: Vec<WireEdge>, release: u32, polls: &[u32]) -> TimedCapture {
        let mut c = Client::connect(Adapter::new(edges)).expect("connect");
        c.pipe_mut().now = release.wrapping_sub(BIT * 200);
        c.reset_capture().expect("reset");
        let mut all = Vec::new();
        let mut nows = Vec::new();
        for &p in polls {
            c.pipe_mut().now = release.wrapping_add(p);
            loop {
                let d = c.drain_edges().expect("drain");
                nows.push(d.now);
                if d.edges.is_empty() {
                    break;
                }
                all.extend(d.edges);
            }
        }
        TimedCapture {
            stamps: stamps_from_capture(all, BIT),
            release,
            drain_nows: nows,
        }
    }

    /// Poll offsets every `every` ticks from the first poll through `until`.
    fn polls(first: u32, every: u32, until: u32) -> Vec<u32> {
        (0..)
            .map(|k| first + k * every)
            .take_while(|&p| p <= until + every)
            .collect()
    }

    #[test]
    fn a_long_quiet_gap_keeps_its_true_length_under_live_drains() {
        // 20, 25 and 40 ms span 5 to 11 wraps of the 16-bit capture; one
        // start sits just under the u32 engine wrap.
        for start in [1_000_000u32, u32::MAX - 30 * TICKS_PER_MS] {
            for ms in [20u32, 25, 40] {
                let stall = ms * TICKS_PER_MS;
                let (edges, release, ack_end) = exchange(start, stall);
                let span = ack_end.wrapping_sub(release);
                let cap = capture(edges, release, &polls(TICKS_PER_MS / 4, TICKS_PER_MS, span));
                assert!(cap.widest_drain_spacing() < PLACEMENT_SPAN_TICKS);
                assert_eq!(
                    stall_ticks(&cap, &build_save(1), BIT),
                    Ok(stall),
                    "{ms} ms from {start:#x}"
                );
            }
        }
    }

    #[test]
    fn a_drain_gap_over_the_span_loses_a_wrap_and_is_refused() {
        // Live drains, then 5 ms with none across the ack's break: the
        // chain places the ack one wrap early.
        let stall = 25 * TICKS_PER_MS;
        let (edges, release, ack_end) = exchange(1_000_000, stall);
        let span = ack_end.wrapping_sub(release);
        let polls: Vec<u32> = polls(TICKS_PER_MS / 4, TICKS_PER_MS, span + 3 * TICKS_PER_MS)
            .into_iter()
            .filter(|&p| !(22 * TICKS_PER_MS..27 * TICKS_PER_MS).contains(&p))
            .collect();
        let cap = capture(edges, release, &polls);
        let ex = parse_exchange(&cap.stamps, &build_save(1), BIT).expect("parses");
        assert_eq!(
            ex.turnaround_ticks,
            stall - WRAP,
            "the hazard the check guards"
        );
        assert!(matches!(
            stall_ticks(&cap, &build_save(1), BIT),
            Err(StallError::Unplaced { widest_ticks }) if widest_ticks >= PLACEMENT_SPAN_TICKS
        ));
    }

    #[test]
    fn a_late_first_drain_misplaces_the_echo_and_is_refused() {
        // The first drain 5 ms after the release seeds the echo one wrap
        // late; the stall reads one wrap short.
        let stall = 25 * TICKS_PER_MS;
        let (edges, release, ack_end) = exchange(1_000_000, stall);
        let span = ack_end.wrapping_sub(release);
        let cap = capture(edges, release, &polls(5 * TICKS_PER_MS, TICKS_PER_MS, span));
        let ex = parse_exchange(&cap.stamps, &build_save(1), BIT).expect("parses");
        assert_eq!(ex.turnaround_ticks, stall - WRAP);
        assert!(matches!(
            stall_ticks(&cap, &build_save(1), BIT),
            Err(StallError::Unplaced { .. })
        ));
    }

    #[test]
    fn drains_just_under_the_span_still_place_exactly() {
        let stall = 40 * TICKS_PER_MS;
        let (edges, release, ack_end) = exchange(1_000_000, stall);
        let span = ack_end.wrapping_sub(release);
        let every = PLACEMENT_SPAN_TICKS - 1;
        let cap = capture(edges, release, &polls(every, every, span));
        assert_eq!(stall_ticks(&cap, &build_save(1), BIT), Ok(stall));
    }

    #[test]
    fn a_refused_save_is_not_a_stall() {
        let sent = build_save(1);
        let mut f = FrameBuf::<16>::new();
        f.start(Id::new(1), Inst::status(ResultCode::Access, false));
        f.finish(0).unwrap().seal();
        let nack = f.frame()[1..].to_vec();
        let mut edges = Vec::new();
        let b = BIT as i64;
        frame_edges(1000, b, 2 * b, 10 * b, &sent, true, &mut edges);
        frame_edges(20_000, b, 5 * b, 10 * b, &nack, true, &mut edges);
        let release = 1000 + (12 + 10 * sent.len() as u32) * BIT;
        let cap = capture(edges, release, &[TICKS_PER_MS, 2 * TICKS_PER_MS]);
        assert_eq!(
            stall_ticks(&cap, &sent, BIT),
            Err(StallError::Refused(Some(ResultCode::Access)))
        );
    }

    #[test]
    fn no_ack_reports_the_exchange_error() {
        let sent = build_save(1);
        let mut edges = Vec::new();
        let b = BIT as i64;
        frame_edges(1000, b, 2 * b, 10 * b, &sent, true, &mut edges);
        let release = 1000 + (12 + 10 * sent.len() as u32) * BIT;
        let cap = capture(edges, release, &[TICKS_PER_MS]);
        assert_eq!(
            stall_ticks(&cap, &sent, BIT),
            Err(StallError::Exchange(ExchangeError::NoReply))
        );
    }

    #[test]
    fn spread_takes_min_median_max() {
        assert_eq!(Spread::of(&[]), None);
        let odd = Spread::of(&[3.0, 1.0, 2.0]).unwrap();
        assert_eq!((odd.n, odd.min, odd.median, odd.max), (3, 1.0, 2.0, 3.0));
        let even = Spread::of(&[4.0, 1.0, 3.0, 2.0]).unwrap();
        assert_eq!((even.n, even.median), (4, 2.5));
    }

    #[test]
    fn widest_spacing_counts_from_the_release_across_the_u32_wrap() {
        let cap = TimedCapture {
            stamps: Vec::new(),
            release: u32::MAX - 10,
            drain_nows: vec![u32::MAX - 5, 20, 100],
        };
        assert_eq!(cap.widest_drain_spacing(), 80);
    }
}
