//! Engine parameters (step 10). Each has a default, a valid range and an environment
//! variable, HAVOK_SHIM_<NAME>, that overrides the default. The plugins set them from
//! their settings with HavokShimSetParam before a world loads. The engine reads them live
//! where it uses them; each new world logs the values in effect.

use std::ffi::{c_char, CStr, CString};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};

pub struct Param {
    pub name: &'static str,
    pub default: f64,
    pub min: f64,
    pub max: f64,
}

const fn param(name: &'static str, default: f64, min: f64, max: f64) -> Param {
    Param {
        name,
        default,
        min,
        max,
    }
}

pub const AXLE_FRICTION: usize = 0;
pub const BREAK_CAP: usize = 1;
pub const BREAK_POINTS: usize = 2;
pub const GRID_FRICTION: usize = 3;
pub const MOTOR_GAIN: usize = 4;
pub const SLEEP_SECONDS: usize = 5;
pub const SLEEP_SPEED: usize = 6;
pub const VOXEL_SPEED_FRICTION: usize = 7;
pub const WHEEL_DAMPING: usize = 8;
pub const WHEEL_FRICTION: usize = 9;
pub const WHEEL_SOFTNESS: usize = 10;
pub const WHEEL_STIFFNESS: usize = 11;

/// What each one does: native/havok-shim/README.md, "Engine parameters"
pub static PARAMS: [Param; 12] = [
    param("AXLE_FRICTION", 1.0, 0.0, 100.0),
    param("BREAK_CAP", 2.0, 0.0, 2.0),
    param("BREAK_POINTS", 1.0, 1.0, 64.0),
    param("GRID_FRICTION", 1.1, 0.0, 10.0),
    param("MOTOR_GAIN", 1e6, 1.0, 1e9),
    param("SLEEP_SECONDS", 1.0, 0.05, 60.0),
    param("SLEEP_SPEED", 0.1, -1.0, 10.0),
    param("VOXEL_SPEED_FRICTION", 0.35, 0.0, 10.0),
    param("WHEEL_DAMPING", 600.0, 0.0, 1e6),
    param("WHEEL_FRICTION", 0.45, 0.0, 10.0),
    param("WHEEL_SOFTNESS", 60.0, 1.0, 1000.0),
    param("WHEEL_STIFFNESS", 310000.0, 0.0, 1e8),
];

fn values() -> &'static [AtomicU64; 12] {
    static V: OnceLock<[AtomicU64; 12]> = OnceLock::new();
    V.get_or_init(|| {
        std::array::from_fn(|i| {
            let p = &PARAMS[i];
            let var = format!("HAVOK_SHIM_{}", p.name);
            let value = match std::env::var(&var).ok().map(|v| v.parse::<f64>()) {
                None => p.default,
                Some(Ok(v)) if (p.min..=p.max).contains(&v) => v,
                Some(_) => {
                    eprintln!(
                        "[havok-shim] {var} is not a number from {} to {}, using {}",
                        p.min, p.max, p.default
                    );
                    p.default
                }
            };
            AtomicU64::new(value.to_bits())
        })
    })
}

pub fn get(i: usize) -> f64 {
    f64::from_bits(values()[i].load(Ordering::Relaxed))
}

/// "NAME=value" for every parameter, for the logs
pub fn summary() -> String {
    PARAMS
        .iter()
        .enumerate()
        .map(|(i, p)| format!("{}={}", p.name, get(i)))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Sets a parameter by name (with or without the HAVOK_SHIM_ prefix): 1 when set, 0 for
/// an unknown name, -1 for a value out of its range
#[no_mangle]
pub extern "C" fn HavokShimSetParam(name: *const c_char, value: f64) -> i32 {
    let Some(name) = (!name.is_null())
        .then(|| unsafe { CStr::from_ptr(name) }.to_str().ok())
        .flatten()
    else {
        return 0;
    };
    let name = name.strip_prefix("HAVOK_SHIM_").unwrap_or(name);
    let Some(i) = PARAMS
        .iter()
        .position(|p| p.name.eq_ignore_ascii_case(name))
    else {
        return 0;
    };
    if !(PARAMS[i].min..=PARAMS[i].max).contains(&value) {
        return -1;
    }
    values()[i].store(value.to_bits(), Ordering::Relaxed);
    1
}

/// The parameters in effect ("NAME=value ..."), valid until the next call
#[no_mangle]
pub extern "C" fn HavokShimParams() -> *const c_char {
    static S: Mutex<Option<CString>> = Mutex::new(None);
    let mut s = S.lock().unwrap();
    *s = CString::new(summary()).ok();
    s.as_ref().map_or(std::ptr::null(), |c| c.as_ptr())
}
