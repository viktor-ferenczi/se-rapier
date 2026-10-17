//! Worlds, rigid bodies and their construction info, gravity actions, the group filter,
//! the character body and the stepping exports. Engine work goes through `Backend`.

use crate::abi::*;
use crate::backend::{Backend, BodyDesc, Motion, RapierBackend, Q, V3};
use crate::shapes::{decompose, flatten, q, to_v3, v3, Shape};
use crate::voxels::{ugrid, Cell};
use std::collections::HashMap;
use std::ffi::{c_char, c_void, CString};
use std::sync::Mutex;

/// One lock for all engine state. Callbacks into managed code run after releasing it.
pub static BIG: Mutex<()> = Mutex::new(());

// ---- memory the managed side reads directly (HkEntity_GetFieldOffsets) ----

#[repr(C, align(16))]
pub struct EntityMem {
    user_data: usize,      // 0
    _pad: usize,           // 8
    transform: [f32; 16],  // 16: rotation columns 0..2, then position (hkTransform)
    rotation: [f32; 4],    // 80
    lin_vel: [f32; 4],     // 96
    ang_vel: [f32; 4],     // 112
    motion_type: u8,       // 128
    _pad2: [u8; 7],        // 129
    island: *const Island, // 136
    world: *mut World,     // 144
}

const OFF_USER_DATA: i32 = 0;
const OFF_TRANSFORM: i32 = 16;
const OFF_ROTATION: i32 = 80;
const OFF_LIN_VEL: i32 = 96;
const OFF_ANG_VEL: i32 = 112;
const OFF_MOTION_TYPE: i32 = 128;
const OFF_ISLAND: i32 = 136;
const OFF_WORLD: i32 = 144;

/// HkSimulationIslandRef reads `(*(int*)island >> 0) & 3 == 1` as active.
#[repr(C)]
pub struct Island {
    state: i32,
}

static ACTIVE: Island = Island { state: 1 };
static INACTIVE: Island = Island { state: 0 };

// HkMotionType
const MT_DYNAMIC: u8 = 1;
const MT_KEYFRAMED: u8 = 4;
const MT_FIXED: u8 = 5;
const MT_CHARACTER: u8 = 7;

// HkCollidableQualityType
const QUALITY_MOVING: i32 = 4;
const QUALITY_BULLET: i32 = 6;

#[repr(C)]
pub struct Body {
    mem: EntityMem,
    pub world: *mut World,
    pub backend_id: Option<u64>,
    shape: *mut Shape,
    motion_type: u8,
    pos: V3,
    rot: Q,
    lin_vel: V3,
    ang_vel: V3,
    mass: f64,
    com: V3,
    inertia: V3,
    linear_damping: f64,
    angular_damping: f64,
    max_linear_velocity: f32,
    max_angular_velocity: f32,
    friction: f64,
    restitution: f64,
    filter_info: u32,
    quality: i32,
    gravity: *mut GravityAction,
    /// Voxel bodies: the collider of each non-empty cell
    voxel_parts: HashMap<Cell, u64>,
}

impl Body {
    fn new() -> Body {
        Body {
            mem: EntityMem {
                user_data: 0,
                _pad: 0,
                transform: [
                    1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
                ],
                rotation: [0., 0., 0., 1.],
                lin_vel: [0.; 4],
                ang_vel: [0.; 4],
                motion_type: MT_DYNAMIC,
                _pad2: [0; 7],
                island: std::ptr::null(),
                world: std::ptr::null_mut(),
            },
            world: std::ptr::null_mut(),
            backend_id: None,
            shape: std::ptr::null_mut(),
            motion_type: MT_DYNAMIC,
            pos: V3::ZERO,
            rot: Q::IDENTITY,
            lin_vel: V3::ZERO,
            ang_vel: V3::ZERO,
            mass: 1.0,
            com: V3::ZERO,
            inertia: V3::ONE,
            linear_damping: 0.0,
            angular_damping: 0.05,
            max_linear_velocity: 200.0,
            max_angular_velocity: 200.0,
            friction: 0.5,
            restitution: 0.4,
            filter_info: 0,
            quality: QUALITY_MOVING,
            gravity: std::ptr::null_mut(),
            voxel_parts: HashMap::new(),
        }
    }

    fn motion(&self) -> Motion {
        match self.motion_type {
            MT_FIXED => Motion::Fixed,
            MT_KEYFRAMED | MT_CHARACTER => Motion::Keyframed,
            _ => Motion::Dynamic,
        }
    }

    /// Mirrors pose and velocities into the memory HavokWrapper reads.
    fn sync_mem(&mut self) {
        let r = rapier3d_f64::glamx::DMat3::from_quat(self.rot);
        let t = &mut self.mem.transform;
        for c in 0..3 {
            let col = r.col(c);
            t[c * 4] = col.x as f32;
            t[c * 4 + 1] = col.y as f32;
            t[c * 4 + 2] = col.z as f32;
            t[c * 4 + 3] = 0.0;
        }
        t[12] = self.pos.x as f32;
        t[13] = self.pos.y as f32;
        t[14] = self.pos.z as f32;
        t[15] = 1.0;
        self.mem.rotation = [
            self.rot.x as f32,
            self.rot.y as f32,
            self.rot.z as f32,
            self.rot.w as f32,
        ];
        self.mem.lin_vel = [
            self.lin_vel.x as f32,
            self.lin_vel.y as f32,
            self.lin_vel.z as f32,
            0.0,
        ];
        self.mem.ang_vel = [
            self.ang_vel.x as f32,
            self.ang_vel.y as f32,
            self.ang_vel.z as f32,
            0.0,
        ];
        self.mem.motion_type = self.motion_type;
    }
}

pub unsafe fn body<'a>(p: *mut c_void) -> &'a mut Body {
    &mut *(p as *mut Body)
}

pub struct GravityAction {
    gravity: V3,
    added: bool,
}

pub struct World {
    pub backend: Box<dyn Backend>,
    bodies: Vec<*mut Body>,
    /// collides_with[layer] = bit mask of the layers it collides with (HkGroupFilter)
    collides_with: [u32; 32],
    gravity: V3,
}

unsafe impl Send for World {}

unsafe fn world<'a>(p: *mut c_void) -> &'a mut World {
    &mut *(p as *mut World)
}

fn layer(info: u32) -> u32 {
    info & 0x1f
}

impl World {
    fn add(&mut self, b: &mut Body) {
        let mut prims = vec![];
        flatten(b.shape, V3::ZERO, Q::IDENTITY, &mut prims);
        let l = layer(b.filter_info);
        let desc = BodyDesc {
            motion: b.motion(),
            pos: b.pos,
            rot: b.rot,
            lin_vel: b.lin_vel,
            ang_vel: b.ang_vel,
            mass: b.mass,
            com: b.com,
            inertia: b.inertia,
            linear_damping: b.linear_damping,
            angular_damping: b.angular_damping,
            friction: b.friction,
            restitution: b.restitution,
            layer: l,
            layer_mask: self.collides_with[l as usize],
            ccd: (QUALITY_MOVING..=QUALITY_BULLET).contains(&b.quality),
            prims,
        };
        b.backend_id = Some(self.backend.add_body(&desc));
        if let Some(g) = unsafe { ugrid(b.shape as *mut c_void) } {
            let cells: Vec<Cell> = g.lock().unwrap().cells.keys().copied().collect();
            self.sync_cells(b, &cells);
        }
        if debug() {
            eprintln!(
                "[havok-shim] body {:p}: motion {} mass {:.0} prims {} layer {} at {:?}",
                b as *const Body,
                b.motion_type,
                b.mass,
                desc.prims.len(),
                l,
                b.pos
            );
        }
    }

    fn remove(&mut self, b: &mut Body) {
        if let Some(id) = b.backend_id.take() {
            for (_, part) in b.voxel_parts.drain() {
                self.backend.remove_part(part);
            }
            self.backend.remove_body(id);
        }
    }

    /// Brings the colliders of a voxel body's `cells` in line with its uniform grid.
    fn sync_cells(&mut self, b: &mut Body, cells: &[Cell]) {
        let (Some(id), Some(g)) = (b.backend_id, unsafe { ugrid(b.shape as *mut c_void) }) else {
            return;
        };
        let g = g.lock().unwrap();
        for c in cells {
            if let Some(part) = b.voxel_parts.remove(c) {
                self.backend.remove_part(part);
            }
            let child = g.cells.get(c).copied().unwrap_or(0) as *mut Shape;
            if child.is_null() {
                continue;
            }
            let mut prims = vec![];
            flatten(child, V3::ZERO, Q::IDENTITY, &mut prims);
            if let Some(part) = prims.first().and_then(|p| self.backend.add_part(id, p)) {
                b.voxel_parts.insert(*c, part);
            }
        }
    }

    /// Before the step: asks for the missing voxel cells that the swept AABB of a dynamic
    /// body overlaps (Havok asks from its collision detection), counts cell hits, and
    /// returns the requests to make once BIG is released.
    fn voxel_requests(&mut self, dt: f64) -> Vec<(*mut Shape, Vec<Cell>)> {
        let voxels: Vec<*mut Body> = self
            .bodies
            .iter()
            .copied()
            .filter(|b| unsafe {
                ugrid((**b).shape as *mut c_void).is_some() && (**b).backend_id.is_some()
            })
            .collect();
        if voxels.is_empty() {
            return vec![];
        }
        let mut boxes = vec![];
        for &p in &self.bodies {
            let b = unsafe { &*p };
            if b.motion() != Motion::Dynamic && b.motion_type != MT_CHARACTER {
                continue;
            }
            if let Some((lo, hi)) = b.backend_id.and_then(|id| self.backend.aabb(id)) {
                // the distance covered this step, plus Havok's collision tolerance
                let sweep = b.lin_vel * dt;
                let m = V3::splat(0.1);
                boxes.push((lo.min(lo + sweep) - m, hi.max(hi + sweep) + m));
            }
        }
        let mut out = vec![];
        for vb in voxels {
            let vb = unsafe { &*vb };
            let g = unsafe { ugrid(vb.shape as *mut c_void) }.unwrap();
            let mut g = g.lock().unwrap();
            let inv = vb.rot.inverse();
            let mut missing = vec![];
            let mut seen = std::collections::HashSet::new();
            for (lo, hi) in &boxes {
                let (mut a, mut z) = ([f64::MAX; 3], [f64::MIN; 3]);
                for i in 0..8 {
                    let corner = V3::new(
                        if i & 1 == 0 { lo.x } else { hi.x },
                        if i & 2 == 0 { lo.y } else { hi.y },
                        if i & 4 == 0 { lo.z } else { hi.z },
                    );
                    let l = inv * (corner - vb.pos);
                    for (k, v) in [l.x, l.y, l.z].into_iter().enumerate() {
                        a[k] = a[k].min(v);
                        z[k] = z[k].max(v);
                    }
                }
                let Some((min, max)) = g.overlapping(a, z) else {
                    continue;
                };
                for x in min[0]..=max[0] {
                    for y in min[1]..=max[1] {
                        for zc in min[2]..=max[2] {
                            let c = [x, y, zc];
                            match g.cells.get(&c) {
                                Some(0) => {}
                                Some(_) => g.hits += 1,
                                None => {
                                    if seen.insert(c) {
                                        missing.push(c)
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if !missing.is_empty() && g.request.is_some() {
                out.push((vb.shape, missing));
            }
        }
        out
    }

    /// Updates the colliders of every voxel body whose grid changed.
    fn sync_voxels(&mut self) {
        let bodies = self.bodies.clone();
        for p in bodies {
            let b = unsafe { &mut *p };
            let Some(g) = (unsafe { ugrid(b.shape as *mut c_void) }) else {
                continue;
            };
            let dirty: Vec<Cell> = g.lock().unwrap().dirty.drain().collect();
            if !dirty.is_empty() {
                self.sync_cells(b, &dirty);
            }
        }
    }

    /// Re-creates a body after a change the backend can't apply in place, with its joints.
    fn rebuild(&mut self, b: &mut Body) {
        if b.backend_id.is_some() {
            self.remove(b);
            self.add(b);
            crate::constraints::reattach(self, b as *mut Body as *mut c_void);
        }
    }
}

// ---- base system, threads, offsets ----

#[no_mangle]
pub extern "C" fn Init(_dll: *const c_char, _sidecar: *const c_char) {
    eprintln!(
        "[havok-shim] Rapier backend, rapier3d-f64 {}",
        rapier3d_f64::VERSION
    );
}

#[no_mangle]
pub extern "C" fn HkBaseSystem_Init(_mem: i32, _log: *mut c_void, _profiling: u8) {}

#[no_mangle]
pub extern "C" fn HkBaseSystem_InitThread() -> *mut c_void {
    placeholder("HkBaseSystem_InitThread")
}

#[no_mangle]
pub extern "C" fn HkEntity_GetFieldOffsets(
    user_data: *mut c_void,
    transform: *mut c_void,
    rotation: *mut c_void,
    lin_vel: *mut c_void,
    ang_vel: *mut c_void,
    motion_type: *mut c_void,
    island: *mut c_void,
    world: *mut c_void,
) {
    out(user_data, OFF_USER_DATA);
    out(transform, OFF_TRANSFORM);
    out(rotation, OFF_ROTATION);
    out(lin_vel, OFF_LIN_VEL);
    out(ang_vel, OFF_ANG_VEL);
    out(motion_type, OFF_MOTION_TYPE);
    out(island, OFF_ISLAND);
    out(world, OFF_WORLD);
}

#[no_mangle]
pub extern "C" fn HkSimulationIsland_GetOffsets(active: *mut c_void, bit: *mut c_void) {
    out(active, 0i32);
    out(bit, 0i32);
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetFieldOffsets(
    sep: *mut c_void,
    ty: *mut c_void,
    props: *mut c_void,
    cp: *mut c_void,
    firing: *mut c_void,
    first: *mut c_void,
    last: *mut c_void,
) {
    // No contact events are fired yet; distinct offsets inside a 64-byte event.
    for (p, v) in [
        (sep, 0i32),
        (ty, 8),
        (props, 16),
        (cp, 24),
        (firing, 32),
        (first, 33),
        (last, 34),
    ] {
        out(p, v);
    }
}

#[no_mangle]
pub extern "C" fn HkContactPointProperties_GetFieldOffsets(user_data: *mut c_void) {
    out(user_data, 0i32);
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetOffsets(bodies: *mut c_void) {
    out(bodies, 8i32);
}

#[no_mangle]
pub extern "C" fn HkJobThreadPool_Create(count: *mut c_void) -> *mut c_void {
    out(count, 1i32);
    placeholder("HkJobThreadPool_Create")
}

#[no_mangle]
pub extern "C" fn HkJobThreadPool_CreateWithNumThreads(_n: i32) -> *mut c_void {
    placeholder("HkJobThreadPool_CreateWithNumThreads")
}

#[no_mangle]
pub extern "C" fn HkGlobal_ReleaseString(p: *mut c_void) {
    if !p.is_null() {
        drop(unsafe { CString::from_raw(p as *mut c_char) });
    }
}

#[no_mangle]
pub extern "C" fn HkGlobal_ReleasePtr(_p: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkReferenceObject_AddReference(_p: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkReferenceObject_RemoveReference(_p: *mut c_void) {}

// ---- group filter ----

#[repr(C)]
pub struct Filter {
    world: *mut World,
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_Create(w: *mut c_void) -> *mut c_void {
    Box::into_raw(Box::new(Filter {
        world: w as *mut World,
    })) as *mut c_void
}

fn set_pair(f: *mut c_void, a: i32, b: i32, on: bool) {
    let _g = BIG.lock().unwrap();
    let w = unsafe { &mut *(*(f as *mut Filter)).world };
    let (a, b) = (a as usize & 31, b as usize & 31);
    for (x, y) in [(a, b), (b, a)] {
        if on {
            w.collides_with[x] |= 1 << y;
        } else {
            w.collides_with[x] &= !(1 << y);
        }
    }
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_DisableCollisionsBetween(f: *mut c_void, a: i32, b: i32) {
    set_pair(f, a, b, false)
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_EnableCollisionsBetween(f: *mut c_void, a: i32, b: i32) {
    set_pair(f, a, b, true)
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_IsCollisionEnabled(f: *mut c_void, a: u32, b: u32) -> i32 {
    let w = unsafe { &*(*(f as *mut Filter)).world };
    (w.collides_with[layer(a) as usize] >> layer(b) & 1) as i32
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_CalcFilterInfo(
    layer: i32,
    system_group: i32,
    sub_id: i32,
    dont_collide: i32,
) -> u32 {
    ((system_group as u32) << 16)
        | ((dont_collide as u32 & 0x1f) << 10)
        | ((sub_id as u32 & 0x1f) << 5)
        | (layer as u32 & 0x1f)
}

#[no_mangle]
pub extern "C" fn HkpGroupFilter_CalcFilterInfo(
    layer: i32,
    system_group: i32,
    sub_id: i32,
    dont_collide: i32,
) -> u32 {
    HkGroupFilter_CalcFilterInfo(layer, system_group, sub_id, dont_collide)
}

#[no_mangle]
pub extern "C" fn HkpGroupFilter_CalcFilterInfoFromCurrent(info: u32, layer: i32) -> u32 {
    (info & !0x1f) | (layer as u32 & 0x1f)
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_GetLayerFromFilterInfo(info: u32) -> i32 {
    layer(info) as i32
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_GetSystemGroupFromFilterInfo(info: u32) -> i32 {
    (info >> 16) as i32
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_GetSubSystemIdFromFilterInfo(info: u32) -> i32 {
    ((info >> 5) & 0x1f) as i32
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_getSubSystemDontCollideWithFromFilterInfo(info: u32) -> i32 {
    ((info >> 10) & 0x1f) as i32
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_SetLayer(info: u32, layer: i32) -> i32 {
    HkpGroupFilter_CalcFilterInfoFromCurrent(info, layer) as i32
}

#[no_mangle]
pub extern "C" fn HkGroupFilter_GetNewSystemGroup(_f: *mut c_void) -> i32 {
    static NEXT: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(1);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

// ---- world ----

/// HkWorld.CInfo is Pack=1; the solver settings sit at these offsets.
const CINFO_SOLVER_ITERATIONS: usize = 77;
const CINFO_SOLVER_MICROSTEPS: usize = 81;

#[no_mangle]
pub extern "C" fn HkWorld_CreateCInfo(cinfo: *mut c_void, _exit_cb: *mut c_void) -> *mut c_void {
    let (gravity, iterations) = unsafe {
        let g = (cinfo as *const Vector3).read_unaligned();
        let it = (cinfo.add(CINFO_SOLVER_ITERATIONS) as *const i32).read_unaligned();
        let micro = (cinfo.add(CINFO_SOLVER_MICROSTEPS) as *const i32).read_unaligned();
        (v3(g), (it.max(1) * micro.max(1)) as usize)
    };
    eprintln!("[havok-shim] world: gravity {gravity:?}, {iterations} solver iterations");
    Box::into_raw(Box::new(World {
        backend: Box::new(RapierBackend::new(iterations, gravity)),
        bodies: vec![],
        collides_with: [u32::MAX; 32],
        gravity,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkWorld_Release(
    _w: *mut c_void,
    _f: *mut c_void,
    _p: *mut c_void,
    _a: *mut c_void,
    _r: *mut c_void,
) {
}

#[no_mangle]
pub extern "C" fn HkWorld_GetGravity(w: *mut c_void) -> Vector3 {
    to_v3(unsafe { world(w).gravity })
}

#[no_mangle]
pub extern "C" fn HkWorld_AddEntity(w: *mut c_void, e: *mut c_void) {
    let _g = BIG.lock().unwrap();
    let (wd, b) = unsafe { (world(w), body(e)) };
    if !b.world.is_null() {
        return;
    }
    b.world = w as *mut World;
    b.mem.world = w as *mut World;
    b.mem.island = if b.motion() == Motion::Dynamic {
        &ACTIVE
    } else {
        &INACTIVE
    };
    wd.add(b);
    wd.bodies.push(e as *mut Body);
    b.sync_mem();
    crate::constraints::reattach(wd, e);
}

pub fn pose(e: *mut c_void) -> (V3, Q) {
    let b = unsafe { body(e) };
    (b.pos, b.rot)
}

#[no_mangle]
pub extern "C" fn HkWorld_RemoveEntity(w: *mut c_void, e: *mut c_void) {
    let _g = BIG.lock().unwrap();
    let (wd, b) = unsafe { (world(w), body(e)) };
    wd.remove(b);
    wd.bodies.retain(|x| *x != e as *mut Body);
    b.world = std::ptr::null_mut();
    b.mem.world = std::ptr::null_mut();
    b.mem.island = std::ptr::null();
}

#[no_mangle]
pub extern "C" fn HkRigidBody_RemoveFromWorld(e: *mut c_void) {
    let w = unsafe { body(e).world };
    if !w.is_null() {
        HkWorld_RemoveEntity(w as *mut c_void, e);
    }
}

/// The game steps through the job queue (InitMtStep, ProcessAllJobs, FinishMtStep);
/// the whole step happens here.
#[no_mangle]
pub extern "C" fn HkWorld_InitMtStep(w: *mut c_void, _queue: *mut c_void, dt: f32) -> i32 {
    let requests = {
        let _g = BIG.lock().unwrap();
        unsafe { world(w) }.voxel_requests(dt as f64)
    };
    // The game builds the cells from worker threads, which call back into the shim.
    for (shape, cells) in requests {
        crate::voxels::request(shape, cells);
    }
    let _g = BIG.lock().unwrap();
    let wd = unsafe { world(w) };
    wd.sync_voxels();
    for &p in &wd.bodies {
        let b = unsafe { &mut *p };
        if let (Some(id), false) = (b.backend_id, b.gravity.is_null()) {
            let ga = unsafe { &*b.gravity };
            if ga.added && b.motion() == Motion::Dynamic {
                wd.backend.add_force(id, ga.gravity * b.mass);
            }
        }
    }
    wd.backend.step(dt as f64);
    for &p in &wd.bodies {
        let b = unsafe { &mut *p };
        if let Some(id) = b.backend_id {
            let s = wd.backend.state(id);
            b.pos = s.pos;
            b.rot = s.rot;
            b.lin_vel = s.lin_vel;
            b.ang_vel = s.ang_vel;
            // Havok clamps to the body's maximum velocities; Rapier doesn't
            let (lmax, amax) = (b.max_linear_velocity as f64, b.max_angular_velocity as f64);
            if b.lin_vel.length() > lmax || b.ang_vel.length() > amax {
                b.lin_vel = b.lin_vel.clamp_length_max(lmax);
                b.ang_vel = b.ang_vel.clamp_length_max(amax);
                wd.backend.set_velocity(id, b.lin_vel, b.ang_vel);
            }
            b.sync_mem();
        }
    }
    1
}

#[no_mangle]
pub extern "C" fn HkWorld_FinishMtStep(
    _w: *mut c_void,
    _queue: *mut c_void,
    _pool: *mut c_void,
) -> i32 {
    1
}

#[no_mangle]
pub extern "C" fn HkWorld_CastRayFilterLayer(
    _w: *mut c_void,
    _from: Vector3,
    _to: Vector3,
    _layer: i32,
    _use: u8,
    _hit: *mut c_void,
) -> i32 {
    0
}

#[no_mangle]
pub extern "C" fn HkWorld_RefreshCollisionFilterOnEntity(w: *mut c_void, e: *mut c_void) {
    let _g = BIG.lock().unwrap();
    unsafe { world(w).rebuild(body(e)) }
}

// ---- rigid body construction info ----

#[repr(C)]
pub struct Cinfo {
    body: Body,
}

unsafe fn cinfo<'a>(p: *mut c_void) -> &'a mut Body {
    &mut (*(p as *mut Cinfo)).body
}

#[no_mangle]
pub extern "C" fn HkRigidBodyCinfo_Create() -> *mut c_void {
    Box::into_raw(Box::new(Cinfo { body: Body::new() })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkRigidBodyCinfo_Release(p: *mut c_void) {
    drop(unsafe { Box::from_raw(p as *mut Cinfo) })
}

macro_rules! cinfo_setter {
    ($name:ident, $ty:ty, |$b:ident, $v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(p: *mut c_void, $v: $ty) {
            let $b = unsafe { cinfo(p) };
            $body;
        }
    };
}

cinfo_setter!(HkRigidBodyCinfo_SetShape, *mut c_void, |b, v| b.shape =
    v as *mut Shape);
cinfo_setter!(HkRigidBodyCinfo_SetMotionType, i32, |b, v| b.motion_type =
    v as u8);
cinfo_setter!(HkRigidBodyCinfo_SetPosition, Vector3, |b, v| b.pos = v3(v));
cinfo_setter!(HkRigidBodyCinfo_SetRotation, Quaternion, |b, v| b.rot =
    q(v));
cinfo_setter!(HkRigidBodyCinfo_SetLinearVelocity, Vector3, |b, v| b
    .lin_vel =
    v3(v));
cinfo_setter!(HkRigidBodyCinfo_SetAngularVelocity, Vector3, |b, v| b
    .ang_vel =
    v3(v));
cinfo_setter!(HkRigidBodyCinfo_SetMass, f32, |b, v| b.mass = v as f64);
cinfo_setter!(HkRigidBodyCinfo_SetLinearDamping, f32, |b, v| b
    .linear_damping =
    v as f64);
cinfo_setter!(HkRigidBodyCinfo_SetAngularDamping, f32, |b, v| b
    .angular_damping =
    v as f64);
cinfo_setter!(HkRigidBodyCinfo_SetFriction, f32, |b, v| b.friction =
    v as f64);
cinfo_setter!(HkRigidBodyCinfo_SetRestitution, f32, |b, v| b.restitution =
    v as f64);
cinfo_setter!(HkRigidBodyCinfo_SetMaxLinearVelocity, f32, |b, v| b
    .max_linear_velocity =
    v);
cinfo_setter!(HkRigidBodyCinfo_SetMaxAngularVelocity, f32, |b, v| b
    .max_angular_velocity =
    v);
cinfo_setter!(
    HkRigidBodyCinfo_SetMassProperties,
    HkMassProperties,
    |b, v| set_mass_props(b, &v)
);
cinfo_setter!(HkRigidBodyCinfo_SetQualityType, i32, |b, v| b.quality = v);
cinfo_setter!(HkRigidBodyCinfo_SetCenterOfMass, Vector3, |b, v| b.com =
    v3(v));

#[no_mangle]
pub extern "C" fn HkRigidBodyCinfo_GetShape(p: *mut c_void) -> *mut c_void {
    unsafe { cinfo(p).shape as *mut c_void }
}

fn set_mass_props(b: &mut Body, m: &HkMassProperties) {
    b.mass = m.mass as f64;
    b.com = v3(m.center_of_mass);
    let t = &m.inertia_tensor.m;
    b.inertia = V3::new(t[0] as f64, t[5] as f64, t[10] as f64);
}

fn new_body(c: &Body) -> *mut c_void {
    let mut b = Body::new();
    b.shape = c.shape;
    b.motion_type = c.motion_type;
    b.pos = c.pos;
    b.rot = c.rot;
    b.lin_vel = c.lin_vel;
    b.ang_vel = c.ang_vel;
    b.mass = c.mass;
    b.com = c.com;
    b.inertia = c.inertia;
    b.linear_damping = c.linear_damping;
    b.angular_damping = c.angular_damping;
    b.max_linear_velocity = c.max_linear_velocity;
    b.max_angular_velocity = c.max_angular_velocity;
    b.friction = c.friction;
    b.restitution = c.restitution;
    b.filter_info = c.filter_info;
    b.quality = c.quality;
    b.sync_mem();
    Box::into_raw(Box::new(b)) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkRigidBody_Create(c: *mut c_void) -> *mut c_void {
    new_body(unsafe { cinfo(c) })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_CreateWithCustomVelocity(c: *mut c_void) -> *mut c_void {
    new_body(unsafe { cinfo(c) })
}

// ---- rigid body ----

/// Runs `f` on a body under the lock, then pushes pose and velocity to the backend.
fn with_body(e: *mut c_void, f: impl FnOnce(&mut Body)) {
    let _g = BIG.lock().unwrap();
    let b = unsafe { body(e) };
    f(b);
    b.sync_mem();
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        w.backend.set_pose(id, b.pos, b.rot);
        w.backend.set_velocity(id, b.lin_vel, b.ang_vel);
    }
}

fn rebuild(e: *mut c_void, f: impl FnOnce(&mut Body)) {
    let _g = BIG.lock().unwrap();
    let b = unsafe { body(e) };
    f(b);
    b.sync_mem();
    if !b.world.is_null() {
        unsafe { (*b.world).rebuild(b) };
    }
}

fn impulse(e: *mut c_void, imp: V3, point: Option<V3>, angular: bool) {
    let _g = BIG.lock().unwrap();
    let b = unsafe { body(e) };
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        if angular {
            w.backend.apply_angular_impulse(id, imp);
        } else {
            w.backend.apply_impulse(id, imp, point);
        }
    }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetWorldMatrix(e: *mut c_void, m: Matrix) {
    let (t, r) = decompose(&m);
    with_body(e, |b| {
        b.pos = t;
        b.rot = r;
    })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetTransform(e: *mut c_void, m: Matrix) {
    HkRigidBody_SetWorldMatrix(e, m)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetLinearVelocity(e: *mut c_void, v: Vector3) {
    trace("HkRigidBody_SetLinearVelocity", format_args!("{e:p} {v:?}"));
    with_body(e, |b| b.lin_vel = v3(v))
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetAngularVelocity(e: *mut c_void, v: Vector3) {
    with_body(e, |b| b.ang_vel = v3(v))
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetLinearVelocity(e: *mut c_void) -> Vector3 {
    to_v3(unsafe { body(e).lin_vel })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetAngularVelocity(e: *mut c_void) -> Vector3 {
    to_v3(unsafe { body(e).ang_vel })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetPosition(e: *mut c_void) -> Vector3 {
    to_v3(unsafe { body(e).pos })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetRotation(e: *mut c_void) -> Quaternion {
    let r = unsafe { body(e).rot };
    Quaternion {
        x: r.x as f32,
        y: r.y as f32,
        z: r.z as f32,
        w: r.w as f32,
    }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyForce(e: *mut c_void, time: f32, force: Vector3) {
    trace(
        "HkRigidBody_ApplyForce",
        format_args!("{e:p} {time} {force:?}"),
    );
    impulse(e, v3(force) * time as f64, None, false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyForceToPoint(
    e: *mut c_void,
    time: f32,
    force: Vector3,
    point: Vector3,
) {
    impulse(e, v3(force) * time as f64, Some(v3(point)), false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyLinearImpulse(e: *mut c_void, imp: Vector3) {
    trace(
        "HkRigidBody_ApplyLinearImpulse",
        format_args!("{e:p} {imp:?}"),
    );
    impulse(e, v3(imp), None, false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyPointImpulse(e: *mut c_void, imp: Vector3, point: Vector3) {
    impulse(e, v3(imp), Some(v3(point)), false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyAngularImpulse(e: *mut c_void, imp: Vector3) {
    impulse(e, v3(imp), None, true)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyTorque(e: *mut c_void, time: f32, torque: Vector3) {
    impulse(e, v3(torque) * time as f64, None, true)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetCenterOfMassWorld(e: *mut c_void) -> Vector3 {
    let b = unsafe { body(e) };
    to_v3(b.pos + b.rot * b.com)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetCenterOfMassLocal(e: *mut c_void) -> Vector3 {
    to_v3(unsafe { body(e).com })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetCenterOfMassLocal(e: *mut c_void, v: Vector3) {
    rebuild(e, |b| b.com = v3(v))
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetMass(e: *mut c_void) -> f32 {
    unsafe { body(e).mass as f32 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetMass(e: *mut c_void, m: f32) {
    trace("HkRigidBody_SetMass", format_args!("{e:p} {m}"));
    rebuild(e, |b| b.mass = m as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetMassProperties(e: *mut c_void, m: HkMassProperties) {
    trace(
        "HkRigidBody_SetMassProperties",
        format_args!("{e:p} {}", m.mass),
    );
    rebuild(e, |b| set_mass_props(b, &m))
}

fn diag(v: V3) -> Matrix {
    let mut m = Matrix::default();
    m.m[0] = v.x as f32;
    m.m[5] = v.y as f32;
    m.m[10] = v.z as f32;
    m
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetInertiaTensor(e: *mut c_void) -> Matrix {
    diag(unsafe { body(e).inertia })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetInverseInertiaTensor(e: *mut c_void) -> Matrix {
    let i = unsafe { body(e).inertia };
    diag(V3::new(
        1.0 / i.x.max(1e-9),
        1.0 / i.y.max(1e-9),
        1.0 / i.z.max(1e-9),
    ))
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetInertiaTensor(e: *mut c_void, m: Matrix) {
    rebuild(e, |b| {
        b.inertia = V3::new(m.m[0] as f64, m.m[5] as f64, m.m[10] as f64)
    })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetShape(e: *mut c_void) -> *mut c_void {
    unsafe { body(e).shape as *mut c_void }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetShape(e: *mut c_void, s: *mut c_void) -> i32 {
    rebuild(e, |b| b.shape = s as *mut Shape);
    1
}

#[no_mangle]
pub extern "C" fn HkRigidBody_UpdateShape(e: *mut c_void) -> i32 {
    // Voxel bodies keep their cell colliders up to date before every step; the game calls
    // this whenever a cell changes.
    if unsafe { ugrid(body(e).shape as *mut c_void).is_none() } {
        rebuild(e, |_| {});
    }
    1
}

#[no_mangle]
pub extern "C" fn HkRigidBody_UpdateMotionType(e: *mut c_void, t: i32) {
    if debug() {
        eprintln!("[havok-shim] body {e:p}: motion type -> {t}");
    }
    rebuild(e, |b| {
        b.motion_type = t as u8;
        if !b.world.is_null() {
            b.mem.island = if b.motion() == Motion::Dynamic {
                &ACTIVE
            } else {
                &INACTIVE
            };
        }
    })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetCollisionFilterInfo(e: *mut c_void) -> u32 {
    unsafe { body(e).filter_info }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetCollisionFilterInfo(e: *mut c_void, info: u32) {
    rebuild(e, |b| b.filter_info = info)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetLayer(e: *mut c_void, l: i32) {
    rebuild(e, |b| {
        b.filter_info = (b.filter_info & !0x1f) | (l as u32 & 0x1f)
    })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetLinearDamping(e: *mut c_void, v: f32) {
    rebuild(e, |b| b.linear_damping = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetLinearDamping(e: *mut c_void) -> f32 {
    unsafe { body(e).linear_damping as f32 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetAngularDamping(e: *mut c_void, v: f32) {
    rebuild(e, |b| b.angular_damping = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetAngularDamping(e: *mut c_void) -> f32 {
    unsafe { body(e).angular_damping as f32 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetFriction(e: *mut c_void, v: f32) {
    rebuild(e, |b| b.friction = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetRestitution(e: *mut c_void, v: f32) {
    rebuild(e, |b| b.restitution = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetMaxLinearVelocity(e: *mut c_void) -> f32 {
    unsafe { body(e).max_linear_velocity }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetMaxLinearVelocity(e: *mut c_void, v: f32) {
    unsafe { body(e).max_linear_velocity = v }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetMaxAngularVelocity(e: *mut c_void) -> f32 {
    unsafe { body(e).max_angular_velocity }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetMaxAngularVelocity(e: *mut c_void, v: f32) {
    unsafe { body(e).max_angular_velocity = v }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetMarkedForVelocityRecompute(_e: *mut c_void) -> i32 {
    0
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetNativeObjectName(_e: *mut c_void) -> *mut c_void {
    CString::new("hkpRigidBody").unwrap().into_raw() as *mut c_void
}

// ---- gravity actions (HkRigidBody.Gravity) ----

#[no_mangle]
pub extern "C" fn HkRigidBody_GetGravityAction(
    _e: *mut c_void,
    existing: *mut c_void,
    g: Vector3,
) -> *mut c_void {
    if !existing.is_null() {
        unsafe { (*(existing as *mut GravityAction)).gravity = v3(g) };
        return existing;
    }
    Box::into_raw(Box::new(GravityAction {
        gravity: v3(g),
        added: false,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkRigidBody_AddGravityAction(e: *mut c_void, action: *mut c_void) {
    trace(
        "HkRigidBody_AddGravityAction",
        format_args!("{e:p} {action:p}"),
    );
    let _g = BIG.lock().unwrap();
    let b = unsafe { body(e) };
    b.gravity = action as *mut GravityAction;
    unsafe { (*b.gravity).added = true };
}

#[no_mangle]
pub extern "C" fn HkRigidBody_HasGravity(e: *mut c_void) -> i32 {
    let b = unsafe { body(e) };
    (!b.gravity.is_null() && unsafe { (*b.gravity).added }) as i32
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetGravity(action: *mut c_void) -> Vector3 {
    to_v3(unsafe { (*(action as *mut GravityAction)).gravity })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetGravity(action: *mut c_void, g: Vector3) {
    trace("HkRigidBody_SetGravity", format_args!("{action:p} {g:?}"));
    let _g = BIG.lock().unwrap();
    unsafe { (*(action as *mut GravityAction)).gravity = v3(g) };
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ReleaseGravity(action: *mut c_void) {
    let _g = BIG.lock().unwrap();
    unsafe { (*(action as *mut GravityAction)).added = false };
}

// ---- character (kept where the game puts it) ----

#[repr(C)]
pub struct Character {
    body: *mut c_void,
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBodyCinfo_Create() -> *mut c_void {
    HkRigidBodyCinfo_Create()
}

cinfo_setter!(HkCharacterRigidBodyCinfo_SetShape, *mut c_void, |b, v| b
    .shape =
    v as *mut Shape);
cinfo_setter!(HkCharacterRigidBodyCinfo_SetMass, f32, |b, v| b.mass =
    v as f64);
cinfo_setter!(HkCharacterRigidBodyCinfo_SetFriction, f32, |b, v| b
    .friction =
    v as f64);
cinfo_setter!(
    HkCharacterRigidBodyCinfo_SetCollisionFilterInfo,
    i32,
    |b, v| b.filter_info = v as u32
);

#[no_mangle]
pub extern "C" fn HkCharacterRigidBodyCinfo_GetShape(p: *mut c_void) -> *mut c_void {
    HkRigidBodyCinfo_GetShape(p)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_Create(c: *mut c_void, _max_speed: f32) -> *mut c_void {
    let b = new_body(unsafe { cinfo(c) });
    unsafe { body(b).motion_type = MT_CHARACTER };
    Box::into_raw(Box::new(Character { body: b })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetCharacterRigidbody(c: *mut c_void) -> *mut c_void {
    unsafe { (*(c as *mut Character)).body }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetRigidBodyTransform(c: *mut c_void) -> Matrix {
    let b = unsafe { body((*(c as *mut Character)).body) };
    let mut m = Matrix { m: b.mem.transform };
    m.m[3] = 0.0;
    m.m[7] = 0.0;
    m.m[11] = 0.0;
    m.m[15] = 1.0;
    m
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetRigidBodyTransform(c: *mut c_void, m: Matrix) {
    HkRigidBody_SetWorldMatrix(unsafe { (*(c as *mut Character)).body }, m)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetPosition(c: *mut c_void) -> Vector3 {
    HkRigidBody_GetPosition(unsafe { (*(c as *mut Character)).body })
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetLinearVelocity(c: *mut c_void, v: Vector3) {
    HkRigidBody_SetLinearVelocity(unsafe { (*(c as *mut Character)).body }, v)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetLinearVelocity(c: *mut c_void) -> Vector3 {
    HkRigidBody_GetLinearVelocity(unsafe { (*(c as *mut Character)).body })
}
