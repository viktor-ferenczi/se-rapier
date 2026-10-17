//! Value types of the Havok.dll C ABI as HavokWrapper marshals them, and the helpers
//! every export uses.

use std::collections::HashSet;
use std::ffi::c_void;
use std::sync::Mutex;

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Vector3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Vector4 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Quaternion {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Default for Quaternion {
    fn default() -> Self {
        Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }
}

/// VRageMath.Matrix: row major, row vectors, translation in M41..M43.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Matrix {
    pub m: [f32; 16],
}

impl Default for Matrix {
    fn default() -> Self {
        let mut m = [0.0; 16];
        m[0] = 1.0;
        m[5] = 1.0;
        m[10] = 1.0;
        m[15] = 1.0;
        Matrix { m }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Vector3I {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct Vector3S {
    pub x: i16,
    pub y: i16,
    pub z: i16,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct HkMassProperties {
    pub volume: f32,
    pub mass: f32,
    pub center_of_mass: Vector3,
    pub inertia_tensor: Matrix,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct HkUniformGridShapeArgsPOD {
    pub cells_x: i32,
    pub cells_y: i32,
    pub cells_z: i32,
    pub cell_size: f32,
    pub cell_offset: f32,
    pub cell_expand: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
#[allow(non_camel_case_types)]
pub struct HkStaticCompoundShape_DecomposeShapeKeyResult {
    pub instance_id: i32,
    pub child_key: u32,
}

/// Logs the first call of every export that has no real implementation yet.
pub fn stub(name: &'static str) {
    static SEEN: Mutex<Option<HashSet<&'static str>>> = Mutex::new(None);
    let mut seen = SEEN.lock().unwrap();
    if seen.get_or_insert_with(HashSet::new).insert(name) {
        eprintln!("[havok-shim] stub {name}");
    }
}

/// A zeroed block handed out by stubbed Create* functions, so callers get a usable handle.
pub fn placeholder(_name: &'static str) -> *mut c_void {
    Box::into_raw(Box::new([0u64; 128])) as *mut c_void
}

/// Writes `value` through an out pointer if the caller passed one.
pub fn out<T>(ptr: *mut c_void, value: T) {
    if !ptr.is_null() {
        unsafe { (ptr as *mut T).write_unaligned(value) }
    }
}

pub fn flag(b: u8) -> bool {
    b != 0
}

/// HAVOK_SHIM_DEBUG set to any value logs body and motion changes to stderr.
pub fn debug() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("HAVOK_SHIM_DEBUG").is_some())
}

/// HAVOK_SHIM_TRACE=<n> logs the first n calls of every traced export with its arguments.
pub fn trace(name: &'static str, args: std::fmt::Arguments) {
    static LIMIT: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    let limit = *LIMIT.get_or_init(|| {
        std::env::var("HAVOK_SHIM_TRACE")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(0)
    });
    if limit == 0 {
        return;
    }
    static COUNTS: Mutex<Option<std::collections::HashMap<&'static str, usize>>> = Mutex::new(None);
    let mut c = COUNTS.lock().unwrap();
    let n = c
        .get_or_insert_with(Default::default)
        .entry(name)
        .or_insert(0);
    *n += 1;
    if *n <= limit {
        eprintln!("[havok-shim] {name} {args}");
    }
}
