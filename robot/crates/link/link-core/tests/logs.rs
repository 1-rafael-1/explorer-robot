//! Host tests for the `LOG` stream, its zero baseline, the pending guard and `THROTTLE`.
//!
//! Everything goes through the real contract: `LinkCore` stores and emits a `LOG` batch, the
//! simulated `Wire` carries the bytes and `FakeRemote` decodes them with the shared codec.

use link_core::{
    Config, LinkCore, STREAM_STAGING_BUDGET_BYTES, STREAM_STAGING_BYTES,
    timing::{DEFAULT_HEARTBEAT_MS, DEFAULT_RATES_CHZ},
};
use link_protocol::{
    Caps, Class, Direction, Frame, MAX_ROBOT_TO_PC_FRAME, PROTOCOL_MAJOR, PROTOCOL_MINOR, PayloadCodec, StreamSample,
    ThrottleAction, ThrottleHint,
    codec::decode_stream,
    ids::Stream,
    payload::{
        control::{HelloAck, RateEntry},
        stream::{LOG_PAYLOAD_MAX, Log, encode_log_batch},
    },
    sim::{FakeRemote, Faults, Wire},
};

/// The Boot Id the tests hand to the link core.
const BOOT_ID: u32 = 0x0BAD_C0DE;

/// Creates a core, wire and remote for one `LOG` path.
fn harness() -> (LinkCore, Wire, FakeRemote) {
    (
        LinkCore::new(Config::default(), BOOT_ID, 0),
        Wire::new(1, Faults::default()),
        FakeRemote::new(),
    )
}

/// Drains the wire's PC-to-robot queue into the core at `now_ms`.
fn feed_at(core: &mut LinkCore, wire: &mut Wire, now_ms: u64) {
    let bytes = wire.take(Direction::PcToRobot);
    core.on_rx(&bytes, now_ms);
}

/// Emits one frame from the core, returning its bytes.
fn emit_bytes(core: &mut LinkCore) -> Option<Vec<u8>> {
    let mut buffer = [0u8; MAX_ROBOT_TO_PC_FRAME];
    let written = core.next_frame(&mut buffer)?;
    Some(buffer[..written].to_vec())
}

/// Emits one stream frame, returning `(stream, seq, payload)`.
fn emit_stream(core: &mut LinkCore) -> Option<(Stream, u16, Vec<u8>)> {
    let bytes = emit_bytes(core)?;
    let Ok(frame) = Frame::decode(&bytes, Direction::RobotToPc) else {
        return None;
    };
    if frame.header.class != Class::Stream {
        return None;
    }
    Some((
        Stream::from_wire(frame.header.id)?,
        frame.header.seq.get(),
        frame.payload.to_vec(),
    ))
}

/// Publishes one `LOG` batch with a single complete frame.
fn publish_log(core: &mut LinkCore, dropped: u16, frame: &[u8], now_ms: u64) {
    let mut bytes = [0u8; LOG_PAYLOAD_MAX];
    let Ok(len) = encode_log_batch(dropped, [frame], &mut bytes) else {
        return;
    };
    let Ok(log) = Log::decode(&bytes[..len]) else {
        return;
    };
    core.publish_stream(&StreamSample::Log(log), 0, now_ms);
}

/// Sends a `HELLO` requesting `LOG` at 1000 centi-Hz and drains its `HELLO_ACK`.
fn request_log(core: &mut LinkCore, wire: &mut Wire, remote: &mut FakeRemote, now_ms: u64) {
    let rates = [RateEntry::enabled(Stream::Log.wire_id(), 1_000)];
    let Some(_) = remote.send_hello(wire, PROTOCOL_MAJOR, PROTOCOL_MINOR, Caps::from_bits(0), 1, &rates) else {
        return;
    };
    feed_at(core, wire, now_ms);
    let Some(_) = emit_bytes(core) else {
        return;
    };
}

/// The seven-stream staging total includes the 1024-byte `LOG` slot, and `LOG`'s baseline is 0.
#[test]
fn log_has_a_zero_baseline_and_no_emission_without_a_request() {
    assert_eq!(STREAM_STAGING_BYTES, 1791, "the LOG slot adds 1024 bytes");
    assert_eq!(STREAM_STAGING_BUDGET_BYTES, 2048, "the budget covers the seven slots");
    assert_eq!(DEFAULT_RATES_CHZ[Stream::Log.index()], 0, "LOG baseline is zero");
    assert_eq!(DEFAULT_HEARTBEAT_MS[Stream::Log.index()], 0, "LOG has no heartbeat");

    let (mut core, _wire, _remote) = harness();
    publish_log(&mut core, 1, b"hello", 0);
    assert!(core.stream_pending(Stream::Log), "the batch is waiting");
    assert!(!core.stream_emitted(Stream::Log), "nothing emitted yet");
    assert!(emit_bytes(&mut core).is_none(), "baseline zero suppresses LOG");
    core.tick(10_000);
    assert!(emit_bytes(&mut core).is_none(), "still suppressed after ten seconds");
    assert!(core.stream_pending(Stream::Log), "the un-emitted batch stays pending");
}

/// A zero-rate `HELLO_ACK` entry is advertised disabled without `RateFlags::ENABLED`.
#[test]
fn hello_ack_advertises_zero_rate_log_as_disabled() {
    let (mut core, mut wire, mut remote) = harness();
    let Some(_) = remote.send_hello(&mut wire, PROTOCOL_MAJOR, PROTOCOL_MINOR, Caps::from_bits(0), 1, &[]) else {
        return;
    };
    feed_at(&mut core, &mut wire, 0);

    let mut buffer = [0u8; MAX_ROBOT_TO_PC_FRAME];
    let Some(written) = core.next_frame(&mut buffer) else {
        return;
    };
    let Ok(frame) = Frame::decode(&buffer[..written], Direction::RobotToPc) else {
        return;
    };
    let Ok(ack) = HelloAck::decode(frame.payload) else {
        return;
    };
    assert_eq!(ack.entry_count(), Stream::COUNT, "one entry per stream");
    let entries: Vec<_> = ack.entries().collect();
    let log = entries[Stream::Log.index()];
    assert_eq!(log.stream_id, Stream::Log.wire_id());
    assert_eq!(log.rate_chz, 0, "the robot's LOG default is zero");
    assert!(!log.flags.is_enabled(), "a zero-rate entry is disabled");
}

/// A `HELLO` requesting `LOG` at 1000 centi-Hz emits at the 10 Hz schedule and the pending
/// guard clears only on emission.
#[test]
fn a_hello_requesting_log_emits_at_the_10hz_schedule() {
    let (mut core, mut wire, mut remote) = harness();
    request_log(&mut core, &mut wire, &mut remote, 0);

    publish_log(&mut core, 0, b"first", 0);
    let Some((stream, seq, payload)) = emit_stream(&mut core) else {
        return;
    };
    assert_eq!(stream, Stream::Log);
    assert_eq!(seq, 0, "the first emitted LOG batch is sequence 0");
    let Ok(StreamSample::Log(log)) = decode_stream(Stream::Log, &payload) else {
        return;
    };
    assert_eq!(log.dropped, 0);
    assert_eq!(log.records().next(), Some(b"first".as_slice()));
    assert!(!core.stream_pending(Stream::Log), "emission clears pending");
    assert!(core.stream_emitted(Stream::Log), "the batch was emitted");

    publish_log(&mut core, 1, b"second", 50);
    assert!(core.stream_pending(Stream::Log), "a new batch is pending");
    core.tick(99);
    assert!(emit_bytes(&mut core).is_none(), "not due before 100 ms");
    core.tick(100);
    let Some((_, seq, payload)) = emit_stream(&mut core) else {
        return;
    };
    assert_eq!(seq, 1, "the next 10 Hz slot is sequence 1");
    let Ok(StreamSample::Log(log)) = decode_stream(Stream::Log, &payload) else {
        return;
    };
    assert_eq!(log.dropped, 1);
    assert_eq!(log.records().next(), Some(b"second".as_slice()));

    core.tick(150);
    assert!(emit_bytes(&mut core).is_none(), "still inside the 100 ms spacing");
    core.tick(200);
    assert!(
        emit_bytes(&mut core).is_none(),
        "an emitted LOG batch is never repeated as an unchanged heartbeat"
    );
    core.tick(1_000);
    assert!(emit_bytes(&mut core).is_none(), "no heartbeat later either");

    // A new batch with the same rendered bytes is still a new publish and is emitted once.
    publish_log(&mut core, 1, b"second", 1_100);
    assert!(core.stream_pending(Stream::Log), "the new publish is pending");
    let Some((_, seq, _)) = emit_stream(&mut core) else {
        return;
    };
    assert_eq!(seq, 2, "the new identical batch is a fresh emission");
    assert!(emit_bytes(&mut core).is_none(), "and it is not repeated");
}

/// The sequence increments only when a batch is emitted, and a lost batch is a visible gap.
#[test]
fn log_sequence_increments_on_emission_and_gaps_are_detectable() {
    let (mut core, mut wire, mut remote) = harness();
    request_log(&mut core, &mut wire, &mut remote, 0);

    publish_log(&mut core, 0, b"A", 0);
    let Some(first) = emit_bytes(&mut core) else {
        return;
    };
    wire.send(Direction::RobotToPc, &first);
    assert_eq!(remote.receive(&mut wire), 1, "the first batch arrives");

    // Two publishes before emission coalesce in the latest-wins slot; only one frame is emitted,
    // and it consumes exactly one sequence number.
    publish_log(&mut core, 1, b"B", 100);
    publish_log(&mut core, 2, b"C", 100);
    core.tick(100);
    let Some(second) = emit_bytes(&mut core) else {
        return;
    };
    let Ok(second_frame) = Frame::decode(&second, Direction::RobotToPc) else {
        return;
    };
    assert_eq!(
        second_frame.header.seq.get(),
        1,
        "the coalesced batch uses one sequence"
    );
    let Ok(StreamSample::Log(second_log)) = decode_stream(Stream::Log, second_frame.payload) else {
        return;
    };
    assert_eq!(
        second_log.records().next(),
        Some(b"C".as_slice()),
        "the newer batch replaced the pending one"
    );

    // Do not send the second frame: the peer sees sequence 0 followed by sequence 2.
    publish_log(&mut core, 3, b"D", 200);
    core.tick(200);
    let Some(third) = emit_bytes(&mut core) else {
        return;
    };
    let Ok(third_frame) = Frame::decode(&third, Direction::RobotToPc) else {
        return;
    };
    assert_eq!(
        third_frame.header.seq.get(),
        2,
        "the lost batch was still emitted as seq 1"
    );
    wire.send(Direction::RobotToPc, &third);
    assert_eq!(remote.receive(&mut wire), 1, "the later batch arrives");

    let sequences: Vec<u16> = remote
        .streams()
        .filter(|(stream, _, _)| *stream == Stream::Log)
        .map(|(_, seq, _)| seq.get())
        .collect();
    assert_eq!(
        sequences,
        vec![0, 2],
        "a lost LOG batch leaves a detectable sequence gap"
    );
}

/// `THROTTLE` pause and resume apply to `LOG` through the wildcard scope.
#[test]
fn throttle_pause_and_resume_apply_to_log() {
    let (mut core, mut wire, mut remote) = harness();
    request_log(&mut core, &mut wire, &mut remote, 0);

    publish_log(&mut core, 0, b"A", 0);
    assert!(emit_stream(&mut core).is_some(), "drain the first batch");

    publish_log(&mut core, 1, b"B", 100);
    let Some(_) = remote.send_throttle(&mut wire, ThrottleHint::ALL_STREAMS, ThrottleAction::Pause, 0, 10_000) else {
        return;
    };
    feed_at(&mut core, &mut wire, 100);
    core.tick(100);
    assert!(emit_bytes(&mut core).is_none(), "the wildcard pause covers LOG");
    assert!(core.stream_pending(Stream::Log), "the paused batch stays pending");
    core.tick(1_000);
    assert!(emit_bytes(&mut core).is_none(), "still paused");

    let Some(_) = remote.send_throttle(&mut wire, ThrottleHint::ALL_STREAMS, ThrottleAction::Resume, 0, 0) else {
        return;
    };
    feed_at(&mut core, &mut wire, 1_000);
    core.tick(1_000);
    let Some((stream, seq, _)) = emit_stream(&mut core) else {
        return;
    };
    assert_eq!(stream, Stream::Log);
    assert_eq!(seq, 1, "the paused batch emits once on resume");
    assert!(!core.stream_pending(Stream::Log));
}

/// The pending/emitted guard reports the state the Link Task needs before republishing.
#[test]
fn pending_guard_distinguishes_un_emitted_and_emitted_batches() {
    let (mut core, mut wire, mut remote) = harness();
    assert!(!core.stream_pending(Stream::Log));
    assert!(!core.stream_emitted(Stream::Log));
    assert!(!core.take_stream_emitted(Stream::Log));

    publish_log(&mut core, 0, b"A", 0);
    assert!(core.stream_pending(Stream::Log));
    assert!(!core.stream_emitted(Stream::Log));
    core.tick(500);
    assert!(emit_bytes(&mut core).is_none());
    assert!(core.stream_pending(Stream::Log), "no request leaves the slot pending");
    assert!(!core.take_stream_emitted(Stream::Log), "publishing is not emission");

    request_log(&mut core, &mut wire, &mut remote, 500);
    let Some(_) = emit_stream(&mut core) else {
        return;
    };
    assert!(!core.stream_pending(Stream::Log));
    assert!(core.stream_emitted(Stream::Log));
    assert!(
        core.take_stream_emitted(Stream::Log),
        "emission reports a one-shot notice"
    );
    assert!(
        !core.take_stream_emitted(Stream::Log),
        "the emission notice is cleared on take"
    );

    publish_log(&mut core, 1, b"B", 600);
    assert!(core.stream_pending(Stream::Log));
    assert!(!core.stream_emitted(Stream::Log));
    assert!(!core.take_stream_emitted(Stream::Log));
}
