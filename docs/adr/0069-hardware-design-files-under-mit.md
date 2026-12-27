# Hardware design files stay under MIT; releases attach no prebuilt software binaries

The repository is MIT and holds the hardware sources (KiCad schematic and PCB, SolidCraft parts and assemblies, print files) beside the firmware, Bridge and Remote workspaces. The first repository release (`0.1.0`) exists to give the assembled design a stable snapshot and downloadable fabrication artifacts; there is no single software version to tag. The decision is that the **hardware design files stay under the repository's MIT licence** and that a **release attaches the hardware fabrication files** — gerbers and drill, BOM, print files, STEP and the board render — with **no prebuilt software binaries**: no firmware or Bridge binary, OTA image or installer. Both are built from source and flashed over SWD/UART with device-side provisioning, and the Build Stamp ties a binary to its source and version. GitHub's automatic source archives cover the source at the tag. Third-party notices remain in `THIRD_PARTY_LICENSES.md` (RP2350B Minimal MIT, the KiCad official-library exception, the EasyEDA/JLCEDA attribution, and the `vl53l1x-simple` driver-port notice).

**Status:** accepted.

**Considered Options**

- **CERN-OHL-S or CC-BY-SA-4.0 for the hardware files.** Rejected: a second licence to manage and reconcile, while the repository already states MIT and the derived-library notices already exist. Revisit if a commercial reuse needs different terms.
- **Attach firmware and Bridge binaries to the release.** Rejected: there is no OTA or installer; the robot needs `probe-rs` over SWD and the Bridge needs `espflash` plus the `bridge_data` provisioning step, and a binary without its matching source, tools and exact version is misleading. Source is the supported path.
- **No tag at all.** Rejected: the fabrication artifacts are useful on their own, and a tag separates the assembled design from a moving `main`.

**Consequences**

- `0.1.0` is a repository snapshot, not a software version: the release notes name the component versions at that tag (robot 0.2.10, Bridge 0.2.4, daemon 0.2.2, link-protocol 2.3.0).
- Any newly published release artifact derived from third-party material must keep its notice in `THIRD_PARTY_LICENSES.md`.
