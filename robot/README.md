# explorer-robot (robot package)

The robot firmware package: the RP2350B `thumbv8m.main-none-eabihf` binary, its
`build.rs` and `memory.x`, and the workspace crates under `crates/`. It is a
member of the root virtual workspace, which is the robot's Cargo workspace;
`bridge/` and `remote/` are separate workspaces for the RISC-V and host
build targets ([ADR-0040](../docs/adr/0040-repo-and-build-layout.md)).

- [Front door](../README.md)
- [Robot operator page](../docs/components/robot.md) — build, test, flash and recovery
- [Architecture — repo map and data flow](../docs/architecture.md)
- [Domain glossary](../CONTEXT.md)
- [ADR-0040 — the three workspaces and the layout](../docs/adr/0040-repo-and-build-layout.md)

The crate buckets are `link/` (`link-protocol`, `log-batch`, `link-core`), `drivers/`
(`coin-d6`, `rangefinder`, `vl53l1x`, `st7789-async`, `touch-async`), `models/`
(`claim-slot`, `dmp-cal`, `drive-core`, `drive-geometry`, `indicator-led`, `lidar-cloud`,
`link-state`, `log-ring`, `motor-cal`, `motor-inrush-guard`, `motor-output-stage`, `touch-ui`)
and `hardware-tests/`.

## Logging features

`telemetry_logs` gates the high-rate telemetry sites and the drive-core trace; it does not choose
a logger. `remote_logging` is orthogonal and replaces `defmt-rtt` with the Link-backed logger:

| Features | Logger | Log content |
| --- | --- | --- |
| default | `defmt-rtt` | default log sites over RTT |
| `telemetry_logs` | `defmt-rtt` | Firmware Log sites over RTT |
| `remote_logging` | Link-backed | default log sites over the `LOG` Stream |
| `telemetry_logs,remote_logging` | Link-backed | Firmware Log sites over the `LOG` Stream |

There is no RTT tee: a `remote_logging` build links no RTT log sink and has no local RTT log
output (a panic goes to the log ring and can be lost if the Link is down). New log points are
ordinary `#[cfg(feature = "telemetry_logs")] info!` calls with no new message type. The Link
Task drains at most one 1 KiB `LOG` batch per 10 Hz tick and emits a published batch once;
unchanged batches are not re-heartbeated. The daemon captures them with `--logs <ELF>` (the
matching firmware ELF), writing decoded lines and the loss markers `!! firmware-logs dropped: N`
and `!! log batch gap: seq A -> B` to stdout. See
[ADR-0070](../docs/adr/0070-firmware-logs-over-the-link.md) and the [operator page](../docs/components/robot.md).

Run the robot commands from the repository root; see the operator page.
