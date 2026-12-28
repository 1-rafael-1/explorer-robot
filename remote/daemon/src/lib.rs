//! The remote daemon (ADR-0039).
//!
//! The daemon hosts two adapters around one relay: a `link` adapter that owns the raw TCP, the
//! preamble and the wire codec, and an `app` adapter that owns the WebSocket, auth and the static
//! SPA. This library crate is the relay itself — the app-facing Session state that both adapters
//! share — plus the versioned JSON schema those adapters speak.
//!
//! The daemon's surroundings live here too: [`discovery`] listens for the UDP Beacon and caches the
//! endpoint, [`config`] is the per-user token store, and [`host`] is the process wiring (the app
//! server, the Session manager, the 5 s post-app grace and graceful shutdown). [`cli`] is the
//! command line; the binary only parses it and runs [`host::run`].
//!
//! The relay is the deep module and the seam: the `link` adapter never awaits an app, the `app`
//! adapter never awaits the robot, and every per-stream and per-event path crosses the relay as a
//! bounded, non-blocking update. The relay itself is [`relay::Relay`]. Like `link-core`, it is
//! driven with plain millisecond timestamps rather than a clock so it is host-testable through a
//! fake link and an in-memory app transport (ADR-0039's test plan).

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod app;
pub mod build_identity;
pub mod cli;
pub mod clock;
pub mod config;
pub mod discovery;
pub mod handshake;
pub mod host;
pub mod link;
pub mod log_capture;
pub mod relay;
pub mod schema;

/// The installed binary's name: the one project-prefixed identifier, because it lands on the
/// operator's `PATH`. The package and library keep the role-based `remote-daemon` name
/// (ADR-0039 amendment).
pub const PROGRAM_NAME: &str = "explorer-robot-remote-daemon";
