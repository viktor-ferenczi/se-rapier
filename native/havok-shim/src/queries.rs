//! World queries: ray casts. The game's tools, the character's use of blocks, cameras,
//! turrets and block placement find what they aim at with them.

use crate::abi::*;
use crate::backend::RayHit;
use crate::shapes::{to_v3, v3};
use crate::world::{lock, world_of, Body, World};
use std::ffi::c_void;

/// HkWorld.HitInfo, a Pack = 1 struct of 72 bytes
#[repr(C, packed)]
#[derive(Clone, Copy)]
struct HitInfo {
    body: *mut c_void,
    keys: [u32; 8],
    key_count: i32,
    position: Vector3,
    normal: Vector3,
    fraction: f32,
}

const _: () = assert!(std::mem::size_of::<HitInfo>() == 72);

impl From<&RayHit> for HitInfo {
    fn from(h: &RayHit) -> Self {
        let mut keys = [u32::MAX; 8];
        let known = h.key != crate::shapes::NO_KEY;
        if known {
            keys[0] = h.key;
        }
        HitInfo {
            body: h.user as *mut c_void,
            keys,
            key_count: known as i32,
            position: to_v3(h.pos),
            normal: to_v3(h.normal),
            fraction: h.fraction as f32,
        }
    }
}

/// Havok's group filter: two filter infos collide if their layers do and, in the same
/// non-zero system group, neither sub system is the one the other doesn't collide with
pub fn collides(w: &World, a: u32, b: u32) -> bool {
    let (ga, gb) = (a >> 16, b >> 16);
    if ga != 0 && ga == gb {
        let (ida, dca) = ((a >> 5) & 0x1f, (a >> 10) & 0x1f);
        let (idb, dcb) = ((b >> 5) & 0x1f, (b >> 10) & 0x1f);
        return ida != dcb && idb != dca;
    }
    w.layers_collide(a & 0x1f, b & 0x1f)
}

/// Casts a ray as a body with `filter_info` would collide (None: hits everything)
fn cast(w: &World, from: Vector3, to: Vector3, filter_info: Option<u32>, all: bool) -> Vec<RayHit> {
    let keep = |user: u64| {
        let b = unsafe { &*(user as *const Body) };
        filter_info.is_none_or(|f| collides(w, f, b.filter_info))
    };
    w.backend.cast_ray(v3(from), v3(to), all, &keep)
}

#[no_mangle]
pub extern "C" fn HkWorld_CastRayFilterLayer(
    w: *mut c_void,
    from: Vector3,
    to: Vector3,
    layer: i32,
    use_filter: u8,
    hit: *mut c_void,
) -> i32 {
    let _g = lock();
    let w = unsafe { world_of(w) };
    let filter = flag(use_filter).then_some(layer as u32 & 0x1f);
    match cast(w, from, to, filter, false).first() {
        Some(h) => {
            out(hit, HitInfo::from(h));
            1
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_CastRayCollisionFilter(
    w: *mut c_void,
    from: Vector3,
    to: Vector3,
    filter_info: u32,
    _ignore_convex: u8,
    convex_radius: *mut c_void,
    hit: *mut c_void,
) -> i32 {
    let _g = lock();
    let w = unsafe { world_of(w) };
    match cast(w, from, to, Some(filter_info), false).first() {
        Some(h) => {
            out(convex_radius, 0.0f32);
            out(hit, HitInfo::from(h));
            1
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_CastRayAll(
    w: *mut c_void,
    from: Vector3,
    to: Vector3,
    layer: i32,
    buffer: *mut c_void,
) {
    let _g = lock();
    let w = unsafe { world_of(w) };
    let hits: Vec<HitInfo> = cast(w, from, to, Some(layer as u32 & 0x1f), true)
        .iter()
        .map(HitInfo::from)
        .collect();
    crate::grid::write_buffer(buffer, &hits);
}
