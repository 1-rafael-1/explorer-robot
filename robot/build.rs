//! This build script copies the `memory.x` file from the crate root into
//! a directory where the linker can always find it at build time.
//! For many projects this is optional, as the linker always searches the
//! project root directory -- wherever `Cargo.toml` is. However, if you
//! are using a workspace or have a more complicated build setup, this
//! build script becomes required. Additionally, by requesting that
//! Cargo re-run the build script whenever `memory.x` is changed,
//! updating `memory.x` ensures a rebuild of the application with the
//! new memory settings.

use std::{
    env,
    fs::File,
    io::Write,
    path::{Path, PathBuf},
};

#[allow(clippy::unwrap_used)]
fn main() {
    // Put `memory.x` in our output directory and ensure it's
    // on the linker search path.
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory.x"))
        .unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    // By default, Cargo will re-run a build script whenever
    // any file in the project changes. By specifying `memory.x`
    // here, we ensure the build script is only re-run when
    // `memory.x` is changed.
    println!("cargo:rerun-if-changed=memory.x");

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");

    // Compile the build identity into the binary and keep it fresh. The dirty
    // path set is the robot tree (sources and manifests, including the path
    // crates under `robot/crates`), the root workspace manifest and lockfile,
    // and the shared `build-support` helper whose probe produces the stamp. A
    // change anywhere in this set flips the dirty flag and reruns the stamp; a
    // dirty docs, app or other workspace file does not. The helper also watches
    // its own source, `.git/HEAD` and the ref HEAD points to, so a branch switch
    // with identical sources reruns the stamp.
    build_support::emit(
        Path::new(env!("CARGO_MANIFEST_DIR")),
        &["robot", "build-support", "Cargo.toml", "Cargo.lock"],
    );
}
