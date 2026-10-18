//! World queries: ray casts, shape casts and penetrations. The game's tools, the
//! character's use of blocks, cameras, turrets and block placement find what they aim at
//! with them; explosions, sensors and placement checks find what a shape overlaps.

use crate::abi::*;
use crate::backend::{prims_overlap, Prim, RayHit, Q, V3};
use crate::shapes::{decompose, flatten, q, to_v3, v3, Shape};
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
    system_collides(a, b).unwrap_or_else(|| w.layers_collide(a & 0x1f, b & 0x1f))
}

/// The group filter's verdict for two filter infos in the same non-zero system group;
/// None for others, which the layers decide
pub fn system_collides(a: u32, b: u32) -> Option<bool> {
    let (ga, gb) = (a >> 16, b >> 16);
    (ga != 0 && ga == gb).then(|| {
        let (ida, dca) = ((a >> 5) & 0x1f, (a >> 10) & 0x1f);
        let (idb, dcb) = ((b >> 5) & 0x1f, (b >> 10) & 0x1f);
        ida != dcb && idb != dca
    })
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

// ---- penetrations and shape casts ----

/// HkWorld.BodyCollision, Pack = 1
#[repr(C, packed)]
#[derive(Clone, Copy)]
struct BodyCollision {
    body: *mut c_void,
    key: u32,
}

const _: () = assert!(std::mem::size_of::<BodyCollision>() == 12);

/// HkShapeCollision: the shape key path in the second shape
#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeCollision {
    keys: [u32; 8],
    key_count: u32,
}

const _: () = assert!(std::mem::size_of::<ShapeCollision>() == 36);

fn prims_of(shape: *mut c_void) -> Vec<Prim> {
    let mut prims = vec![];
    flatten(shape as *mut Shape, V3::ZERO, Q::IDENTITY, &mut prims);
    prims
}

/// Whether a body with `filter` collides with the body of a hit (its `user` value)
fn keeps(w: &World, filter: u32) -> impl Fn(u64) -> bool + '_ {
    move |user| collides(w, filter, unsafe { (*(user as *const Body)).filter_info })
}

fn penetrations(w: *mut c_void, prims: &[Prim], pos: V3, rot: Q, filter: i32, buffer: *mut c_void) {
    let _g = lock();
    let w = unsafe { world_of(w) };
    let hits: Vec<BodyCollision> = w
        .backend
        .overlap(prims, pos, rot, &keeps(w, filter as u32))
        .into_iter()
        .map(|(user, key)| BodyCollision {
            body: user as *mut c_void,
            key,
        })
        .collect();
    crate::grid::write_buffer(buffer, &hits);
}

#[no_mangle]
pub extern "C" fn HkWorld_GetPenetrationsShape(
    w: *mut c_void,
    _collector: *mut c_void,
    shape: *mut c_void,
    translation: Vector3,
    rotation: Quaternion,
    filter: i32,
    buffer: *mut c_void,
) {
    let prims = prims_of(shape);
    penetrations(w, &prims, v3(translation), q(rotation), filter, buffer);
}

#[no_mangle]
pub extern "C" fn HkWorld_GetPenetrationsBox(
    w: *mut c_void,
    _collector: *mut c_void,
    half: Vector3,
    translation: Vector3,
    rotation: Quaternion,
    filter: i32,
    buffer: *mut c_void,
) {
    let shape = crate::shapes::HkBoxShape_Create(half);
    let prims = prims_of(shape);
    penetrations(w, &prims, v3(translation), q(rotation), filter, buffer);
    // ponytail: the box leaks, like every shape the shim makes
}

#[no_mangle]
pub extern "C" fn HkWorld_GetPenetrationsShapeShape(
    _w: *mut c_void,
    _collector: *mut c_void,
    shape1: *mut c_void,
    translation1: Vector3,
    rotation1: Quaternion,
    shape2: *mut c_void,
    translation2: Vector3,
    rotation2: Quaternion,
    buffer: *mut c_void,
) {
    let (a, b) = (prims_of(shape1), prims_of(shape2));
    let pa = (v3(translation1), q(rotation1));
    let pb = (v3(translation2), q(rotation2));
    let hits: Vec<ShapeCollision> = prims_overlap(&a, pa, &b, pb, 0.0, false)
        .into_iter()
        .map(|key| {
            let mut keys = [u32::MAX; 8];
            let known = key != crate::shapes::NO_KEY;
            if known {
                keys[0] = key;
            }
            ShapeCollision {
                keys,
                key_count: known as u32,
            }
        })
        .collect();
    crate::grid::write_buffer(buffer, &hits);
}

#[no_mangle]
pub extern "C" fn HkWorld_IsPenetratingShapeShape(
    w: *mut c_void,
    shape1: *mut c_void,
    translation1: Vector3,
    rotation1: Quaternion,
    shape2: *mut c_void,
    translation2: Vector3,
    rotation2: Quaternion,
) -> i32 {
    let (a, b) = (prims_of(shape1), prims_of(shape2));
    let pa = (v3(translation1), q(rotation1));
    let pb = (v3(translation2), q(rotation2));
    let tolerance = unsafe { world_of(w).tolerance };
    !prims_overlap(&a, pa, &b, pb, tolerance, true).is_empty() as i32
}

#[no_mangle]
pub extern "C" fn HkWorld_IsPenetratingShapeShapeTransform(
    w: *mut c_void,
    shape1: *mut c_void,
    transform1: Matrix,
    shape2: *mut c_void,
    transform2: Matrix,
) -> i32 {
    let (a, b) = (prims_of(shape1), prims_of(shape2));
    let (pa, pb) = (decompose(&transform1), decompose(&transform2));
    let tolerance = unsafe { world_of(w).tolerance };
    !prims_overlap(&a, pa, &b, pb, tolerance, true).is_empty() as i32
}

/// Sweeps `shape` from `transform` to `to` as a body with `filter` would collide
fn cast_shape(
    w: *mut c_void,
    to: Vector3,
    shape: *mut c_void,
    transform: &Matrix,
    filter: u32,
    all: bool,
) -> Vec<RayHit> {
    let prims = prims_of(shape);
    let (pos, rot) = decompose(transform);
    let _g = lock();
    let w = unsafe { world_of(w) };
    w.backend
        .cast_shape(&prims, pos, rot, v3(to), all, &keeps(w, filter))
}

#[no_mangle]
pub extern "C" fn HkWorld_CastShape(
    w: *mut c_void,
    to: Vector3,
    shape: *mut c_void,
    transform: Matrix,
    layer: i32,
    _extra_penetration: f32,
    fraction: *mut c_void,
) -> i32 {
    match cast_shape(w, to, shape, &transform, layer as u32 & 0x1f, false).first() {
        Some(h) => {
            out(fraction, h.fraction as f32);
            1
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_CastShapeReturnPoint(
    w: *mut c_void,
    to: Vector3,
    shape: *mut c_void,
    transform: Matrix,
    layer: i32,
    _extra_penetration: f32,
    position: *mut c_void,
) -> i32 {
    match cast_shape(w, to, shape, &transform, layer as u32 & 0x1f, false).first() {
        Some(h) => {
            out(position, to_v3(h.pos));
            1
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_CastShapeReturnContactData(
    w: *mut c_void,
    to: Vector3,
    shape: *mut c_void,
    transform: Matrix,
    filter_info: u32,
    _extra_penetration: f32,
    position: *mut c_void,
    normal: *mut c_void,
    distance: *mut c_void,
) -> i32 {
    match cast_shape(w, to, shape, &transform, filter_info, false).first() {
        Some(h) => {
            out(position, to_v3(h.pos));
            out(normal, to_v3(h.normal));
            out(distance, h.fraction as f32);
            1
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_CastShapeReturnContactBodyData(
    w: *mut c_void,
    to: Vector3,
    shape: *mut c_void,
    transform: Matrix,
    filter_info: u32,
    _extra_penetration: f32,
    hit: *mut c_void,
) -> i32 {
    match cast_shape(w, to, shape, &transform, filter_info, false).first() {
        Some(h) => {
            out(hit, HitInfo::from(h));
            1
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_CastShapeReturnContactBodyDatas(
    w: *mut c_void,
    to: Vector3,
    shape: *mut c_void,
    transform: Matrix,
    filter_info: u32,
    _extra_penetration: f32,
    buffer: *mut c_void,
) -> i32 {
    let hits: Vec<HitInfo> = cast_shape(w, to, shape, &transform, filter_info, true)
        .iter()
        .map(HitInfo::from)
        .collect();
    crate::grid::write_buffer(buffer, &hits);
    !hits.is_empty() as i32
}
