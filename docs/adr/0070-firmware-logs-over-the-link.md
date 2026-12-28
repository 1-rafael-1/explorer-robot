# Firmware logs over the Link: a buffered LOG stream decoded by the daemon

Untethered tests need the Firmware Logs that `telemetry_logs` already compiles, without the SWD
probe and laptop tether that `defmt-rtt` requires. The Link Protocol already reserved Stream id
`0x0014` `LOG` (ADR-0031), and the daemon already owns the Session and Bridge connection
(ADR-0039), so the missing piece is a logging sink that encodes on the robot, buffers without
delaying producers, and decodes on the host.

The robot must keep using `defmt` and `info!`: defmt formatting is deferred and host-decoded from
the firmware ELF, so the daemon must be given the matching ELF and use `defmt-decoder`. A second
on-device text macro was rejected because it creates a second logging idiom, forces call-site
conversion, and moves formatting onto the MCU. The robot's log path must never block or await like
`defmt-rtt` does: the Link Task drains a fixed ring asynchronously, and loss is bounded, counted
and visible rather than silent or corrupting.

**Status:** accepted. Two orthogonal build features: `telemetry_logs` stays the gate for the
high-rate log sites and the drive-core trace, while the new `remote_logging` feature replaces the
global defmt logger with a link-backed one. `remote_logging` alone streams the build's default
logs; combined with `telemetry_logs` it streams the telemetry set. There is no RTT tee: local
logging is built with `telemetry_logs` and without `remote_logging`.

**Considered Options**

- **A new on-device text logging macro (UTF-8 lines, no ELF).** Rejected. It would be a second
  logging idiom, the existing telemetry `info!` sites use defmt format syntax that does not carry
  over cleanly, and formatting would move onto the robot. Rerouting defmt keeps every existing
  `info!` call and the drive-core trace unchanged.
- **A reliable, acknowledged log channel.** Rejected for now. It would be a new reliable class
  with retransmission and priority interactions, far larger protocol debt than the observed log
  volume justifies. The 10 Hz × 1 KiB `LOG` Stream has ~1.7–2× headroom over the estimated 4–6 KB/s
  current peak, and bounded buffering with visible loss is measured first.
- **Latest-wins `LOG` with no robot-side buffering.** Rejected. Telemetry `info!` lines are not
  state snapshots that can be superseded; publishing straight into the single latest-wins slot
  would overwrite records during every burst or throttle pause. The robot ring absorbs bursts and
  the Link Task only fills the slot when the previous batch has emitted.
- **A Bridge-side log FIFO.** Rejected for v1. The Bridge is deliberately envelope-only and
  coalesces every stream latest-wins; special-casing a stream id breaks that invariant. Its
  wildcard `THROTTLE` (`ALL_STREAMS`) already pauses `LOG`, its router already forwards unknown
  robot stream ids, and its 8 KiB ring is latest-wins by design. A saturation test measures loss
  before any Bridge change; the Bridge's static buffers (~60 KiB plus a 66 KiB heap on a 400 KiB
  C3) are not known to be the constraint, but RAM is not the reason to change it.
- **Tee the custom logger to RTT as well as the ring.** Rejected. The operator will not use both
  at once; builds that need probe logs simply omit `remote_logging`. This avoids owning an RTT
  writer and keeps the logger small.
- **Larger ring or compile-time size variants now.** Rejected. Start with 8 KiB, write the
  saturation test first, and size only from measured loss. An optional larger ring is a future
  decision, not a guess.
- **Separate `--elf` and `--logs` flags, or ELF auto-discovery.** Rejected. `--logs` is meaningless
  without an ELF, so one path-valued flag `--logs <ELF>` makes the pairing impossible to forget;
  auto-discovery would routinely decode against a stale build.

**Decision**

*Firmware logger and buffer.*

`remote_logging` replaces `defmt-rtt` as the global logger. Each `info!`/`warn!`/`error!` call is
encoded through `defmt::Encoder` into a **512-byte** staging buffer. A record whose encoded frame
does not fit is dropped whole and counted; defmt frames are never truncated. A complete frame is
copied into an **8 KiB** robot log ring under the same critical section discipline as
`defmt-rtt`. The ring drops **oldest** records when full and keeps a saturating dropped-record
count. Nothing in the producer path awaits, yields or blocks.

*Link drain and wire shape.*

The existing 10 Hz Link Task drains at most **1024 bytes** of complete records per tick into the
`LOG` Stream's payload slot, and only when the previous `LOG` batch has been emitted, so the
`LinkCore` latest-wins slot does not overwrite un-sent logs. A published batch is emitted once;
an unchanged `LOG` batch is not re-heartbeated, because a batch is a group of records rather
than a state snapshot and repeating it would duplicate decoded lines. The payload is a batch:

| offset | field | encoding |
|---|---|---|
| 0 | `dropped` | `u16` little-endian, saturating count of Firmware Logs dropped since the previous emitted batch |
| 2 | records | zero or more records: `len u16` little-endian followed by `len` bytes of one complete defmt frame |

The batch never exceeds the 1024-byte Stream payload cap; a record that would overflow the batch
waits for the next tick. The batch byte layout (header, record framing, validation, iteration and
packing) lives in the dependency-free `no_std` `log-batch` crate; the robot's `log-ring` keeps the
buffering policy on top of it and `link-protocol`'s `Log` codec implements its payload seam on the
same layout. The Link Task's `LOG` drain handshake owns the request/pending gate, ring drain,
publish and emission confirmation in `log-ring`, with `LinkCore` exposing a one-shot emission
notice so `flush_tx` never parses Link frames to detect a `LOG` batch.

`LOG` is the reserved `Stream` id `0x0014`, now implemented: the wire
change is an additive minor bump (`link-protocol` 2.4.0, `PROTOCOL_MINOR = 4`). `LOG`'s baseline
rate is **0**: it is requested at 10 Hz (1000 centi-Hz) in `HELLO` only by a Log Capture; without
such a request the robot emits no log traffic and the `HELLO_ACK` advertises the stream disabled.
The LinkCore staging assertion and stream tables grow by one 1 KiB slot; ADR-0030/ADR-0031's
catalogue and budget comments are amended accordingly.

*Loss is visible, not silent.*

Two loss sources are reported by the daemon as plain marker lines on stdout:

- robot ring overflow or an oversize record: `!! firmware-logs dropped: N` (from the batch's
  `dropped` count);
- lost batches on the Link or at the Bridge: `!! log batch gap: seq A -> B` (from the `LOG`
  Stream's sequence gap).

There is no reliable retry and no retention/replay.

*Bridge.*

No Bridge firmware change. The Bridge forwards the robot's unknown stream id as before and its
`THROTTLE` hint addresses `ALL_STREAMS`, so `LOG` pauses and resumes like the other streams. The
existing latest-wins coalescing and the robot ring are the backpressure path.

*Daemon Log Capture.*

The daemon gains a path-valued `--logs <ELF>` flag. It fails fast if the ELF is missing,
unreadable or has no defmt table; there is no auto-search and no `--elf`-less capture. With the
flag, the daemon wants a Session without any Remote App attached (the Bridge still permits only
one client, so a systemd unit already holding it must be stopped or the flag added to it),
requests `LOG` at 10 Hz, and decodes each record with `defmt-decoder` against the ELF's table,
following the table's defmt encoding (raw or rzCOBS). It writes one decoded Firmware Log per line
to **stdout**, line-flushed, using defmt's own decoded timestamp/level/text form; daemon
diagnostics, including the startup URL and build stamp, remain on **stderr**. The app server still
runs and the app may still attach; `LOG` frames are routed to the capture sink and never enter the
Relay's stream slots or App Snapshot, so the App Boundary is unchanged. The capture mode owns its
per-Session sequence and warning timer behind one small interface: the Host asks it whether a
headless Session is wanted, and the link/Session delegates batch, invalid-batch and warning-tick
handling to it. If no `LOG` frames arrive within 5 s following Session bring-up, the daemon warns
once on stderr and keeps the Session alive.

The Remote App **Log View** is deliberately deferred; its raw requirement is recorded separately
and is not part of this feature.

**Consequences**

- `remote_logging` builds have no RTT log output; a panic in such a build goes to the log ring and
  can be lost if the link is down. Probe-rs remains the flashing and memory-access path, which is
  unchanged and out of scope.
- The daemon depends on `defmt-decoder` and the operator must supply the matching firmware ELF;
  a wrong ELF produces decoder errors, which are reported on stderr and skipped per record.
- The `Stream` catalogue grows to seven; `link-protocol`, `link-core`, the robot's Link Task
  defaults, the daemon's wire handling, and the bench stubs/sim must be updated together. Old
  Bridges remain compatible: they forward `LOG` and wildcard-throttle it. Old daemons never
  request `LOG`, so an updated robot stays quiet; an updated daemon against an old robot sees no
  `LOG` entries and warns after the timeout.
- Robot RAM gains the 8 KiB ring, the 512 B staging buffer, and 1 KiB for the `LOG` stream slot.
  The current release has ~125 KiB unaccounted headroom; the saturation test and the telemetry
  build's map verify the real figures.
- `telemetry_logs` semantics and all existing `info!` call sites are unchanged. New logging points
  are ordinary `#[cfg(feature = "telemetry_logs")] info!` calls with no new message type.
- `--logs <ELF>` writes to stdout only; redirecting to a file or pipe is the operator's job. The
  daemon stays a server in its default mode and opens no Session without the flag or an app.
- Component versions bump with the implementation: robot patch, daemon patch, and the
  `link-protocol` minor for the wire addition; the Bridge package is unchanged.
