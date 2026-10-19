//! A drop-in libHavok.so for Space Engineers 1: the Havok.dll C ABI that HavokWrapper
//! calls, implemented on top of a pluggable physics backend (Rapier here). Research
//! prototype for SE1-0056; see README.md for what works and what is stubbed.

// The exports carry Havok.dll's names, and the crate is named Havok for libHavok.so.
#![allow(non_snake_case)]

/// Inside the engine step (a contact callback into managed code) the backend can't be
/// changed: queues the call for right after the step and returns.
macro_rules! defer_in_step {
    ($call:expr) => {
        if crate::world::in_step() {
            crate::world::defer(move || {
                $call;
            });
            return;
        }
    };
}

mod abi;
mod backend;
mod character;
mod constraints;
mod contacts;
mod generated;
mod grid;
mod params;
mod queries;
mod ragdoll;
mod shapes;
mod tagfile;
mod voxels;
mod world;

/// Shim version, a NUL-terminated ASCII string. CI sets HAVOK_SHIM_VERSION to the
/// release version (Rapier's version plus a build counter); local builds report the
/// crate version with a "-dev" suffix.
#[no_mangle]
pub extern "C" fn HavokShimVersion() -> *const std::ffi::c_char {
    static VERSION: std::sync::OnceLock<std::ffi::CString> = std::sync::OnceLock::new();
    VERSION
        .get_or_init(|| {
            let v = option_env!("HAVOK_SHIM_VERSION")
                .map(str::to_owned)
                .unwrap_or_else(|| format!("{}-dev", env!("CARGO_PKG_VERSION")));
            std::ffi::CString::new(v).unwrap()
        })
        .as_ptr()
}
