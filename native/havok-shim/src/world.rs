//! Worlds, rigid bodies and their construction info, gravity actions, the group filter,
//! the character body and the stepping exports. Engine work goes through `Backend`.

use crate::abi::*;
use crate::backend::{Backend, BodyDesc, Motion, RapierBackend, Q, V3};
use crate::shapes::{decompose, flatten, q, to_v3, v3, Shape};
use crate::voxels::{ugrid, Cell};
use std::collections::{HashMap, HashSet};
use std::ffi::{c_char, c_void, CString};
use std::sync::Mutex;

/// One lock for all engine state. Callbacks into managed code run after releasing it,
/// except the contact callbacks for new contact points, which run inside the step (their
/// friction and restitution changes must reach the solver). The step's thread holds BIG
/// then, so `lock()` gives it nothing to take, and calls that would change the backend
/// are queued until the step ends (`defer_in_step!`).
pub static BIG: Mutex<()> = Mutex::new(());

thread_local! {
    static IN_STEP: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// A call queued inside the step; only the step's thread queues and runs them.
struct Deferred(Box<dyn FnOnce()>);
unsafe impl Send for Deferred {}

// A static, not a thread local: thread locals with destructors need glibc 2.34.
static DEFERRED: Mutex<Vec<Deferred>> = Mutex::new(Vec::new());

pub fn in_step() -> bool {
    IN_STEP.with(|s| s.get())
}

pub fn defer(f: impl FnOnce() + 'static) {
    DEFERRED.lock().unwrap().push(Deferred(Box::new(f)));
}

fn run_deferred() {
    loop {
        let calls = std::mem::take(&mut *DEFERRED.lock().unwrap());
        if calls.is_empty() {
            return;
        }
        calls.into_iter().for_each(|f| (f.0)());
    }
}

/// BIG, or nothing when this thread is inside the step and holds it already
pub fn lock() -> Option<std::sync::MutexGuard<'static, ()>> {
    (!in_step()).then(|| BIG.lock().unwrap())
}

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
pub const MT_CHARACTER: u8 = 7;

/// Steps between the checks for bodies lost inside voxel terrain
const LOST_CHECK_STEPS: u64 = 30;

// HkCollidableQualityType
const QUALITY_MOVING: i32 = 4;
const QUALITY_BULLET: i32 = 6;

/// Havok's continuous collision covers the moving, critical and bullet qualities
fn ccd(quality: i32) -> bool {
    (QUALITY_MOVING..=QUALITY_BULLET).contains(&quality)
}

#[repr(C)]
pub struct Body {
    mem: EntityMem,
    pub world: *mut World,
    pub backend_id: Option<u64>,
    pub shape: *mut Shape,
    pub motion_type: u8,
    pub pos: V3,
    pub rot: Q,
    pub lin_vel: V3,
    pub ang_vel: V3,
    pub mass: f64,
    com: V3,
    inertia: V3,
    linear_damping: f64,
    angular_damping: f64,
    pub(crate) max_linear_velocity: f32,
    max_angular_velocity: f32,
    pub friction: f64,
    pub restitution: f64,
    pub filter_info: u32,
    quality: i32,
    gravity: *mut GravityAction,
    /// Voxel bodies: the collider of each non-empty cell
    voxel_parts: HashMap<Cell, u64>,
    /// Contact and sound listeners (contacts.rs)
    pub listeners: Vec<*mut c_void>,
    /// Steps between end-of-step contact point events; u16::MAX for none
    pub cp_delay: u16,
    /// Break-off impulse limit, if the break-off util marked the body breakable
    pub breakable: Option<f32>,
    /// Name from a loaded physics system (ragdoll bodies)
    name: Option<std::ffi::CString>,
    /// HkRigidBody.EnableDeactivation: may it sleep
    can_sleep: bool,
    /// Logged as lost inside voxel terrain
    lost: bool,
    /// A wheel (HkWheelResponseModifierUtil_Create): see `Material::wheel`
    pub wheel: bool,
    /// HkMassChangerUtil: the layers whose bodies this one can't move in contacts
    pub immovable_layers: u32,
    /// HkEntity properties (key, value)
    properties: Vec<(i32, f32)>,
    /// Entity listeners (HkEntityListener): told when the body enters and leaves a world
    entity_listeners: Vec<*mut EntityListener>,
    /// Activation listeners (HkActivationListener)
    activation: Vec<*mut c_void>,
    /// Character construction info (HkCharacterRigidBodyCinfo)
    pub char_max_slope: f32,
    pub char_up: V3,
    /// HAVOK_SHIM_SLEEP_DEBUG: the sleep timer after the last step, and how often it went
    /// back to zero between steps (the game's calls) and inside them (the engine's check)
    timer: (f64, u32, u32),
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
            listeners: vec![],
            cp_delay: u16::MAX,
            breakable: None,
            name: None,
            can_sleep: true,
            lost: false,
            wheel: false,
            immovable_layers: 0,
            properties: vec![],
            entity_listeners: vec![],
            activation: vec![],
            char_max_slope: std::f32::consts::FRAC_PI_3,
            char_up: V3::Y,
            timer: (0.0, 0, 0),
        }
    }

    /// The layers this body can't move: a mass changer acts only on a body that has
    /// property 255, as MyFloatingObject and MyCharacter set before they create one
    pub fn immovable(&self) -> u32 {
        if self.properties.iter().any(|p| p.0 == MASS_CHANGER_PROPERTY) {
            self.immovable_layers
        } else {
            0
        }
    }

    pub fn is_dynamic_or_character(&self) -> bool {
        matches!(self.motion(), Motion::Dynamic | Motion::Character)
    }

    pub fn is_fixed(&self) -> bool {
        self.motion_type == MT_FIXED
    }

    pub fn center_of_mass_world(&self) -> V3 {
        self.pos + self.rot * self.com
    }

    fn motion(&self) -> Motion {
        match self.motion_type {
            MT_FIXED => Motion::Fixed,
            MT_KEYFRAMED => Motion::Keyframed,
            MT_CHARACTER => Motion::Character,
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

/// The transform HavokWrapper reads (hkTransform layout)
pub fn mem_transform(b: &Body) -> [f32; 16] {
    b.mem.transform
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
    pub contacts: crate::contacts::Contacts,
    bodies: Vec<*mut Body>,
    /// collides_with[layer] = bit mask of the layers it collides with (HkGroupFilter)
    collides_with: [u32; 32],
    gravity: V3,
    /// Overlaps after the last step: (phantom shape, its body, the other body, the shape
    /// key of the other body's child)
    phantoms: HashSet<(u64, u64, u64, u32)>,
    /// Havok's collision tolerance (HkWorld.CInfo): IsPenetratingShapeShape counts shapes
    /// closer than this
    pub tolerance: f64,
}

unsafe impl Send for World {}

/// A phantom's enter or leave: (phantom shape, the other body, enter)
type PhantomEvent = (u64, u64, bool);

impl World {
    /// Whether the group filter lets bodies on these layers collide
    pub fn layers_collide(&self, a: u32, b: u32) -> bool {
        self.collides_with[(a & 0x1f) as usize] >> (b & 0x1f) & 1 != 0
    }

    /// The phantoms' enters and leaves since the last step. Havok's bounding volume
    /// agent reports overlaps its group filter allows, system groups included, one for
    /// each child of a container (a grid's block, a voxel cell), and only processes a pair
    /// while one of its bodies is awake: a fixed phantom moved onto a sleeping body reports
    /// nothing until that body wakes.
    fn phantom_events(&mut self) -> Vec<PhantomEvent> {
        let mut found = vec![];
        self.backend.overlaps(&mut found);
        let now: HashSet<_> = found
            .into_iter()
            .filter(|&(_, a, b, _)| unsafe {
                let (a, b) = (&*(a as *const Body), &*(b as *const Body));
                crate::queries::collides(self, a.filter_info, b.filter_info)
            })
            .collect();
        let awake = |b: u64| {
            let b = unsafe { &*(b as *const Body) };
            b.motion() != Motion::Fixed && b.backend_id.is_some_and(|id| !self.backend.sleeping(id))
        };
        let mut events = vec![];
        let mut next = HashSet::new();
        for &t in self.phantoms.union(&now) {
            let (p, a, o, _) = t;
            let (was, is) = (self.phantoms.contains(&t), now.contains(&t));
            let changed = was != is && (awake(a) || awake(o));
            if was != is && debug() {
                eprintln!(
                    "[havok-shim] phantom {p:x}: {o:x} {is} awake {} {}",
                    awake(a),
                    awake(o)
                );
            }
            if changed {
                events.push((p, o, is));
            }
            // An unprocessed pair keeps its old state
            if if changed { is } else { was } {
                next.insert(t);
            }
        }
        self.phantoms = next;
        events
    }

    /// Leaves for the overlaps of a body leaving the world, as Havok's agent removal
    fn end_phantoms_of(&mut self, b: u64) -> Vec<PhantomEvent> {
        let (gone, kept) = self
            .phantoms
            .drain()
            .partition::<Vec<_>, _>(|&(_, a, o, _)| a == b || o == b);
        self.phantoms = kept.into_iter().collect();
        gone.into_iter().map(|(p, _, o, _)| (p, o, false)).collect()
    }
}

/// Calls the game's phantom handlers, outside the lock
fn fire_phantoms(events: Vec<PhantomEvent>) {
    for (p, other, enter) in events {
        if let Some(cb) = crate::shapes::phantom_handler(p as *mut Shape, enter) {
            cb(p as *mut c_void, other as *mut c_void);
        }
    }
}

pub unsafe fn world_of<'a>(p: *mut c_void) -> &'a mut World {
    world(p)
}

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
            ccd: ccd(b.quality),
            user: b as *mut Body as u64,
            can_sleep: b.can_sleep,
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
        trace(
            "sync_cells",
            format_args!("{:p} {}", b as *const Body, cells.len()),
        );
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
            if !matches!(b.motion(), Motion::Dynamic | Motion::Character) {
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

    /// A body whose center is inside voxel terrain and moves deeper has nothing left to
    /// push it out; the game's cleanup removes it. Logged once per body.
    fn log_lost(&mut self) {
        for &p in &self.bodies {
            let b = unsafe { &mut *p };
            let (Some(id), false) = (b.backend_id, b.lost) else {
                continue;
            };
            if !b.is_dynamic_or_character() {
                continue;
            }
            let g = if b.gravity.is_null() {
                V3::ZERO
            } else {
                unsafe { (*b.gravity).gravity }
            };
            let inward = if g.length() > 0.1 { g } else { b.lin_vel };
            if inward.length() < 0.1 || b.lin_vel.dot(inward) <= 0.0 {
                continue;
            }
            if let Some(v) = self.backend.inside_voxel(id, -inward.normalize()) {
                b.lost = true;
                eprintln!(
                    "[havok-shim] warning: body {p:p} (mass {:.0}) is inside voxel body {:#x} and falls inward; the game's cleanup will remove it",
                    b.mass, v
                );
            }
        }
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
        trace("rebuild", format_args!("{:p}", b as *const Body));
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
    defer_in_step!(set_pair(f, a, b, on));
    let _g = lock();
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

/// HkWorld.CInfo is Pack=1; the contact resting velocity, collision tolerance and solver
/// settings sit at these offsets.
const CINFO_CONTACT_RESTING_VELOCITY: usize = 16;
const CINFO_COLLISION_TOLERANCE: usize = 47;
const CINFO_SOLVER_ITERATIONS: usize = 77;
const CINFO_SOLVER_MICROSTEPS: usize = 81;

#[no_mangle]
pub extern "C" fn HkWorld_CreateCInfo(cinfo: *mut c_void, _exit_cb: *mut c_void) -> *mut c_void {
    let (gravity, iterations, tolerance, resting) = unsafe {
        let g = (cinfo as *const Vector3).read_unaligned();
        let resting = (cinfo.add(CINFO_CONTACT_RESTING_VELOCITY) as *const f32).read_unaligned();
        let it = (cinfo.add(CINFO_SOLVER_ITERATIONS) as *const i32).read_unaligned();
        let micro = (cinfo.add(CINFO_SOLVER_MICROSTEPS) as *const i32).read_unaligned();
        let tol = (cinfo.add(CINFO_COLLISION_TOLERANCE) as *const f32).read_unaligned();
        (
            v3(g),
            (it.max(1) * micro.max(1)) as usize,
            tol as f64,
            resting as f64,
        )
    };
    eprintln!(
        "[havok-shim] world: gravity {gravity:?}, {iterations} solver iterations, contact resting velocity {resting}; {}",
        crate::params::summary()
    );
    Box::into_raw(Box::new(World {
        backend: Box::new(RapierBackend::new(iterations, gravity, resting)),
        contacts: Default::default(),
        bodies: vec![],
        collides_with: [u32::MAX; 32],
        gravity,
        phantoms: HashSet::new(),
        tolerance,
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
    defer_in_step!(HkWorld_AddEntity(w, e));
    let _g = lock();
    let (wd, b) = unsafe { (world(w), body(e)) };
    if !b.world.is_null() {
        return;
    }
    b.world = w as *mut World;
    b.mem.world = w as *mut World;
    b.mem.island = if matches!(b.motion(), Motion::Dynamic | Motion::Character) {
        &ACTIVE
    } else {
        &INACTIVE
    };
    wd.add(b);
    wd.bodies.push(e as *mut Body);
    b.sync_mem();
    crate::constraints::reattach(wd, e);
    let listeners = b.entity_listeners.clone();
    drop(_g);
    notify_entity(e, &listeners, true);
}

pub fn pose(e: *mut c_void) -> (V3, Q) {
    let b = unsafe { body(e) };
    (b.pos, b.rot)
}

#[no_mangle]
pub extern "C" fn HkWorld_RemoveEntity(w: *mut c_void, e: *mut c_void) {
    defer_in_step!(HkWorld_RemoveEntity(w, e));
    let (pairs, phantoms) = {
        let _g = lock();
        let (wd, b) = unsafe { (world(w), body(e)) };
        wd.remove(b);
        wd.bodies.retain(|x| *x != e as *mut Body);
        b.world = std::ptr::null_mut();
        b.mem.world = std::ptr::null_mut();
        b.mem.island = std::ptr::null();
        (
            wd.contacts.end_pairs_of(e as *mut Body),
            wd.end_phantoms_of(e as u64),
        )
    };
    crate::contacts::end_collisions(pairs);
    fire_phantoms(phantoms);
    let listeners = unsafe { body(e).entity_listeners.clone() };
    notify_entity(e, &listeners, false);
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
        let _g = lock();
        unsafe { world(w) }.voxel_requests(dt as f64)
    };
    // The game builds the cells from worker threads, which call back into the shim.
    for (shape, cells) in requests {
        crate::voxels::request(shape, cells);
    }
    let mut activations = vec![];
    let (jobs, broken, phantoms) = {
        let _g = lock();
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
        wd.contacts.step += 1;
        if wd.contacts.step % LOST_CHECK_STEPS == 0 {
            wd.log_lost();
        }
        let debug_sleep = sleep_debug_steps().is_some();
        let mut timers = vec![];
        if debug_sleep {
            for &p in &wd.bodies {
                let b = unsafe { &mut *p };
                let t = b.backend_id.map_or(0.0, |id| wd.backend.sleep_timer(id));
                if t + 1e-9 < b.timer.0 {
                    b.timer.1 += 1;
                }
                timers.push(t);
            }
        }
        IN_STEP.with(|s| s.set(true));
        {
            let World {
                backend, contacts, ..
            } = &mut *wd;
            let hook = crate::contacts::Hook {
                contacts: std::cell::RefCell::new(contacts),
            };
            backend.step(dt as f64, &hook);
        }
        IN_STEP.with(|s| s.set(false));
        let mut touching = vec![];
        wd.backend.contacts(
            &|a, b| unsafe {
                crate::contacts::tracked(&*(a as *const Body))
                    || crate::contacts::tracked(&*(b as *const Body))
            },
            &mut touching,
        );
        let jobs = wd.contacts.collect(touching);
        // The limit's worth of impulse for the contacts dropped at the break-off limit
        if wd.contacts.step % 30 == 0 {
            trace("step", format_args!("{}", wd.contacts.step));
        }
        for (a, b, imp, at) in wd.contacts.take_caps() {
            trace("cap", format_args!("{a:p} {b:p} {imp:?}"));
            for (body, imp) in [(a, imp), (b, -imp)] {
                let body = unsafe { &*body };
                if let (Some(id), true) = (body.backend_id, body.is_dynamic_or_character()) {
                    wd.backend.apply_impulse(id, imp, Some(at));
                }
            }
        }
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
                // The break-off callbacks below still see the velocities of the impact
                let (lin, ang) = (b.mem.lin_vel, b.mem.ang_vel);
                b.sync_mem();
                (b.mem.lin_vel, b.mem.ang_vel) = (lin, ang);
                // Sleeping bodies are inactive islands, and their listeners hear about it
                if matches!(b.motion(), Motion::Dynamic) {
                    let asleep = wd.backend.sleeping(id);
                    let was = std::ptr::eq(b.mem.island, &INACTIVE);
                    if asleep != was {
                        b.mem.island = if asleep { &INACTIVE } else { &ACTIVE };
                        activations.push((p, !asleep));
                    }
                }
            }
        }
        if debug_sleep {
            for (&p, before) in wd.bodies.iter().zip(timers) {
                let b = unsafe { &mut *p };
                let t = b.backend_id.map_or(0.0, |id| wd.backend.sleep_timer(id));
                if t + 1e-9 < before {
                    b.timer.2 += 1;
                }
                b.timer.0 = t;
            }
        }
        if let Some(every) = sleep_debug_steps() {
            if wd.contacts.step % every == 0 {
                for &p in &wd.bodies {
                    let b = unsafe { &mut *p };
                    if let (Some(id), Motion::Dynamic) = (b.backend_id, b.motion()) {
                        if !wd.backend.sleeping(id) {
                            eprintln!(
                                "[havok-shim] awake {p:p} at {:.1?}: {} timer resets between steps {} in steps {}",
                                b.pos,
                                wd.backend.sleep_debug(id),
                                b.timer.1,
                                b.timer.2
                            );
                        }
                    }
                    (b.timer.1, b.timer.2) = (0, 0);
                }
            }
        }
        let broken = crate::constraints::after_step();
        (jobs, broken, wd.phantom_events())
    };
    jobs.break_off();
    {
        let _g = lock();
        for &p in &unsafe { world(w) }.bodies {
            unsafe { (*p).sync_mem() };
        }
    }
    // Changes the contact callbacks made inside the step
    run_deferred();
    fire_phantoms(phantoms);
    for (b, active) in activations {
        let listeners = unsafe { (*b).activation.clone() };
        for l in listeners {
            let l = unsafe { &*(l as *const ActivationListener) };
            if let Some(cb) = if active {
                l.on_activate
            } else {
                l.on_deactivate
            } {
                cb(l as *const ActivationListener as *mut c_void);
            }
        }
    }
    jobs.events(&mut unsafe { world(w) }.contacts);
    crate::constraints::remove_broken(broken);
    let _g = lock();
    unsafe { world(w) }.contacts.forget(&jobs.removed);
    1
}

// ---- activation (sleeping) ----

/// HAVOK_SHIM_SLEEP_DEBUG=<seconds> logs every awake dynamic body that often, with what
/// keeps it from sleeping (RapierBackend::sleep_debug)
fn sleep_debug_steps() -> Option<u64> {
    static N: std::sync::OnceLock<Option<u64>> = std::sync::OnceLock::new();
    *N.get_or_init(|| {
        std::env::var("HAVOK_SHIM_SLEEP_DEBUG")
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .map(|s| ((s * 60.0) as u64).max(1))
    })
}

pub struct ActivationListener {
    on_activate: Option<extern "C" fn(*mut c_void)>,
    on_deactivate: Option<extern "C" fn(*mut c_void)>,
}

#[no_mangle]
pub extern "C" fn HkActivationListener_Create(on: *mut c_void, off: *mut c_void) -> *mut c_void {
    let f = |p: *mut c_void| {
        (!p.is_null())
            .then(|| unsafe { std::mem::transmute::<*mut c_void, extern "C" fn(*mut c_void)>(p) })
    };
    Box::into_raw(Box::new(ActivationListener {
        on_activate: f(on),
        on_deactivate: f(off),
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkEntity_AddActivationListener(e: *mut c_void, l: *mut c_void) {
    let _g = lock();
    let b = unsafe { body(e) };
    if !b.activation.contains(&l) {
        b.activation.push(l);
    }
}

#[no_mangle]
pub extern "C" fn HkEntity_RemoveActivationListener(e: *mut c_void, l: *mut c_void) {
    let _g = lock();
    unsafe { body(e).activation.retain(|x| *x != l) };
}

fn set_sleeping(e: *mut c_void, sleep: bool) {
    defer_in_step!(set_sleeping(e, sleep));
    let _g = lock();
    let b = unsafe { body(e) };
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        unsafe { (*b.world).backend.set_sleeping(id, sleep) };
    }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_Activate(e: *mut c_void) {
    set_sleeping(e, false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ActivateAsCriticalOperation(e: *mut c_void) {
    set_sleeping(e, false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_Deactivate(e: *mut c_void) {
    set_sleeping(e, true)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_RequestDeactivation(e: *mut c_void) {
    set_sleeping(e, true)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetIsActive(e: *mut c_void) -> i32 {
    std::ptr::eq(unsafe { body(e).mem.island }, &ACTIVE) as i32
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetEnableDeactivation(e: *mut c_void) -> i32 {
    unsafe { body(e).can_sleep as i32 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetEnableDeactivation(e: *mut c_void, v: u8) {
    defer_in_step!(HkRigidBody_SetEnableDeactivation(e, v));
    let _g = lock();
    let b = unsafe { body(e) };
    b.can_sleep = flag(v);
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        unsafe { (*b.world).backend.set_can_sleep(id, b.can_sleep) };
    }
}

/// HkContactPointEvent.UpdateVelocities: takes the velocities the game wrote into the
/// body's memory during a contact callback.
pub fn take_mem_velocities(e: *mut c_void) {
    let b = unsafe { body(e) };
    let (l, a) = (b.mem.lin_vel, b.mem.ang_vel);
    with_body(e, |b| {
        b.lin_vel = V3::new(l[0] as f64, l[1] as f64, l[2] as f64);
        b.ang_vel = V3::new(a[0] as f64, a[1] as f64, a[2] as f64);
    })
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
pub extern "C" fn HkWorld_RefreshCollisionFilterOnEntity(w: *mut c_void, e: *mut c_void) {
    defer_in_step!(HkWorld_RefreshCollisionFilterOnEntity(w, e));
    let _g = lock();
    unsafe { world(w).rebuild(body(e)) }
}

// ---- rigid body construction info ----

#[repr(C)]
pub struct Cinfo {
    body: Body,
}

pub unsafe fn cinfo<'a>(p: *mut c_void) -> &'a mut Body {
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

#[macro_export]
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
cinfo_setter!(
    HkRigidBodyCinfo_SetContactPointCallbackDelay,
    u16,
    |b, v| b.cp_delay = v
);

#[no_mangle]
pub extern "C" fn HkRigidBodyCinfo_GetContactPointCallbackDelay(p: *mut c_void) -> u16 {
    unsafe { cinfo(p).cp_delay }
}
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

pub fn new_body(c: &Body) -> *mut c_void {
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
    b.cp_delay = c.cp_delay;
    b.can_sleep = c.can_sleep;
    b.sync_mem();
    Box::into_raw(Box::new(b)) as *mut c_void
}

/// A dynamic body of a loaded physics system (ragdoll)
pub fn system_body(sb: &crate::tagfile::SystemBody) -> *mut c_void {
    let mut c = Body::new();
    c.shape = sb.shape;
    c.pos = sb.pos;
    c.rot = sb.rot;
    c.com = sb.com;
    c.mass = sb.mass;
    c.inertia = sb.inertia;
    c.friction = sb.friction;
    c.restitution = sb.restitution;
    c.angular_damping = sb.angular_damping;
    let b = new_body(&c);
    unsafe { body(b).name = std::ffi::CString::new(sb.name.clone()).ok() };
    b
}

/// The caller releases the string (HkGlobal_ReleaseString).
#[no_mangle]
pub extern "C" fn HkRigidBody_GetNativeObjectName(e: *mut c_void) -> *mut c_void {
    let name = unsafe { body(e).name.clone() };
    name.unwrap_or_else(|| CString::new("hkpRigidBody").unwrap())
        .into_raw() as *mut c_void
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
    let _g = lock();
    let b = unsafe { body(e) };
    f(b);
    b.sync_mem();
    if in_step() {
        // The step's result would overwrite the change: apply it again afterwards
        let (pos, rot, lin, ang) = (b.pos, b.rot, b.lin_vel, b.ang_vel);
        defer(move || set_state(e, pos, rot, lin, ang));
        return;
    }
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        w.backend.set_pose(id, b.pos, b.rot);
        w.backend.set_velocity(id, b.lin_vel, b.ang_vel);
    }
}

fn set_state(e: *mut c_void, pos: V3, rot: Q, lin: V3, ang: V3) {
    with_body(e, |b| {
        (b.pos, b.rot, b.lin_vel, b.ang_vel) = (pos, rot, lin, ang)
    })
}

fn no_change(_: &mut Body) {}

fn rebuild(e: *mut c_void, f: impl FnOnce(&mut Body)) {
    let _g = lock();
    let b = unsafe { body(e) };
    f(b);
    b.sync_mem();
    if in_step() {
        defer(move || rebuild(e, no_change));
        return;
    }
    if !b.world.is_null() {
        unsafe { (*b.world).rebuild(b) };
    }
}

/// Damping changes in place: a rebuilt body would lose its contacts, and Rapier would
/// ignore impulses until its next step computed the new body's world inertia (wheels
/// braking and driving every frame)
fn set_damping(e: *mut c_void, f: impl FnOnce(&mut Body)) {
    let _g = lock();
    let b = unsafe { body(e) };
    f(b);
    if in_step() {
        defer(move || set_damping(e, no_change));
        return;
    }
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        w.backend
            .set_damping(id, b.linear_damping, b.angular_damping);
    }
}

/// The collision filter changes in place too: Havok doesn't wake a body for it, and the
/// game changes it often on some (a connector's detector several times a second), so a
/// rebuilt body, which starts awake, and its rejoined constraints would keep its grid
/// from ever sleeping. The contact hook reads the system groups from `filter_info`.
fn set_filter(e: *mut c_void, f: impl FnOnce(&mut Body)) {
    let _g = lock();
    let b = unsafe { body(e) };
    f(b);
    if in_step() {
        defer(move || set_filter(e, no_change));
        return;
    }
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        let l = layer(b.filter_info);
        w.backend.set_layer(id, l, w.collides_with[l as usize]);
    }
}

/// Friction and restitution change in place, like damping (MyMotorSuspension changes the
/// wheel's friction whenever it brakes)
fn set_material(e: *mut c_void, f: impl FnOnce(&mut Body)) {
    let _g = lock();
    let b = unsafe { body(e) };
    f(b);
    if in_step() {
        defer(move || set_material(e, no_change));
        return;
    }
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        w.backend.set_material(id, b.friction, b.restitution);
    }
}

fn impulse(e: *mut c_void, imp: V3, point: Option<V3>, angular: bool) {
    defer_in_step!(impulse(e, imp, point, angular));
    let _g = lock();
    let b = unsafe { body(e) };
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        let w = unsafe { &mut *b.world };
        if angular {
            w.backend.apply_angular_impulse(id, imp);
        } else {
            w.backend.apply_impulse(id, imp, point);
        }
        // The game reads the velocities back (and the jetpack adds gravity to them) before
        // the step, so they must show the impulse right away, as in Havok
        let s = w.backend.state(id);
        (b.lin_vel, b.ang_vel) = (s.lin_vel, s.ang_vel);
        b.sync_mem();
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
    trace(
        "HkRigidBody_ApplyPointImpulse",
        format_args!("{e:p} {imp:?} at {point:?}"),
    );
    impulse(e, v3(imp), Some(v3(point)), false)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ApplyAngularImpulse(e: *mut c_void, imp: Vector3) {
    trace(
        "HkRigidBody_ApplyAngularImpulse",
        format_args!("{e:p} {imp:?}"),
    );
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
            b.mem.island = if matches!(b.motion(), Motion::Dynamic | Motion::Character) {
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
    set_filter(e, |b| b.filter_info = info)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetLayer(e: *mut c_void, l: i32) {
    set_filter(e, |b| {
        b.filter_info = (b.filter_info & !0x1f) | (l as u32 & 0x1f)
    })
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetLinearDamping(e: *mut c_void, v: f32) {
    set_damping(e, |b| b.linear_damping = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetLinearDamping(e: *mut c_void) -> f32 {
    unsafe { body(e).linear_damping as f32 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetAngularDamping(e: *mut c_void, v: f32) {
    set_damping(e, |b| b.angular_damping = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_GetAngularDamping(e: *mut c_void) -> f32 {
    unsafe { body(e).angular_damping as f32 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetFriction(e: *mut c_void, v: f32) {
    set_material(e, |b| b.friction = v as f64)
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetRestitution(e: *mut c_void, v: f32) {
    set_material(e, |b| b.restitution = v as f64)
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
    defer_in_step!(HkRigidBody_AddGravityAction(e, action));
    trace(
        "HkRigidBody_AddGravityAction",
        format_args!("{e:p} {action:p}"),
    );
    let _g = lock();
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
    defer_in_step!(HkRigidBody_SetGravity(action, g));
    trace("HkRigidBody_SetGravity", format_args!("{action:p} {g:?}"));
    let _g = lock();
    unsafe { (*(action as *mut GravityAction)).gravity = v3(g) };
}

#[no_mangle]
pub extern "C" fn HkRigidBody_ReleaseGravity(action: *mut c_void) {
    defer_in_step!(HkRigidBody_ReleaseGravity(action));
    let _g = lock();
    unsafe { (*(action as *mut GravityAction)).added = false };
}

/// MyMotorSuspension attaches Havok's wheel response modifier to the wheel body; the
/// shim only marks the body as a wheel (`Body::wheel`). The handle holds the body: it
/// must be a pointer of its own, as HavokWrapper maps native pointers to its objects.
#[no_mangle]
pub extern "C" fn HkWheelResponseModifierUtil_Create(
    rb: *mut c_void,
    _softness: *mut c_void,
    _acceleration: *mut c_void,
) -> *mut c_void {
    let _g = lock();
    unsafe { body(rb).wheel = true };
    Box::into_raw(Box::new(rb)) as *mut c_void
}

/// MyGridPhysics' TOI optimizer switches a grid between Moving and Debris quality
#[no_mangle]
pub extern "C" fn HkEntity_SetQuality(e: *mut c_void, quality: i32) {
    defer_in_step!(HkEntity_SetQuality(e, quality));
    let _g = lock();
    let b = unsafe { body(e) };
    b.quality = quality;
    if let (Some(id), false) = (b.backend_id, b.world.is_null()) {
        unsafe { (*b.world).backend.set_ccd(id, ccd(quality)) };
    }
}

#[no_mangle]
pub extern "C" fn HkEntity_GetQuality(e: *mut c_void) -> i32 {
    let _g = lock();
    unsafe { body(e).quality }
}

/// HkEntityListener: the game's callbacks (listener, entity). HkRagdoll counts its bodies
/// into the world with them.
pub struct EntityListener {
    on_add: Option<extern "C" fn(*mut c_void, *mut c_void)>,
    on_remove: Option<extern "C" fn(*mut c_void, *mut c_void)>,
}

fn notify_entity(e: *mut c_void, listeners: &[*mut EntityListener], added: bool) {
    for &l in listeners {
        let ll = unsafe { &*l };
        if let Some(cb) = if added { ll.on_add } else { ll.on_remove } {
            cb(l as *mut c_void, e);
        }
    }
}

#[no_mangle]
pub extern "C" fn HkEntityListener_Create(
    on_add: Option<extern "C" fn(*mut c_void, *mut c_void)>,
    on_remove: Option<extern "C" fn(*mut c_void, *mut c_void)>,
    _on_delete: *mut c_void,
    _on_shape_change: *mut c_void,
    _on_motion_type_change: *mut c_void,
) -> *mut c_void {
    Box::into_raw(Box::new(EntityListener { on_add, on_remove })) as *mut c_void
}

/// HkEntity removes its listener before the listener is released
#[no_mangle]
pub extern "C" fn HkEntityListener_Release(l: *mut c_void) {
    if !l.is_null() {
        drop(unsafe { Box::from_raw(l as *mut EntityListener) });
    }
}

#[no_mangle]
pub extern "C" fn HKEntity_AddEntityListener(e: *mut c_void, l: *mut c_void) {
    let _g = lock();
    unsafe { body(e).entity_listeners.push(l as *mut EntityListener) };
}

#[no_mangle]
pub extern "C" fn HKEntity_RemoveEntityListener(e: *mut c_void, l: *mut c_void) {
    let _g = lock();
    unsafe {
        body(e)
            .entity_listeners
            .retain(|&x| x != l as *mut EntityListener)
    };
}

/// The game sets the deactivation class on the motion it gets here; the body stands in
#[no_mangle]
pub extern "C" fn HkRigidBody_GetMotion(e: *mut c_void) -> *mut c_void {
    e
}

/// The property Havok's mass changer util needs on its body (ABI bench masschanger)
const MASS_CHANGER_PROPERTY: i32 = 255;

#[no_mangle]
pub extern "C" fn HkEntity_SetProperty(e: *mut c_void, key: i32, v: f32) {
    let _g = lock();
    let b = unsafe { body(e) };
    b.properties.retain(|p| p.0 != key);
    b.properties.push((key, v));
}

#[no_mangle]
pub extern "C" fn HkEntity_HasProperty(e: *mut c_void, key: i32) -> i32 {
    let _g = lock();
    unsafe { body(e).properties.iter().any(|p| p.0 == key) as i32 }
}

#[no_mangle]
pub extern "C" fn HkEntity_RemoveProperty(e: *mut c_void, key: i32) {
    let _g = lock();
    unsafe { body(e).properties.retain(|p| p.0 != key) };
}

/// HkMassChangerUtil scales the inverse masses in a body's contacts with bodies on the
/// masked layers. The game only zeroes the other body's (MyCharacter, MyFloatingObject,
/// inventory bags, debris), so that the body can't push them: a character walking into
/// a ship doesn't move it. The shim makes the other body dominate those contacts
/// (`Material::dominance`); other scales are ignored. The handle holds the body.
#[no_mangle]
pub extern "C" fn HkMassChangerUtil_Create(
    rb: *mut c_void,
    other_layers: i32,
    _scale: f32,
    other_scale: f32,
) -> *mut c_void {
    let _g = lock();
    if other_scale == 0.0 {
        unsafe { body(rb).immovable_layers = other_layers as u32 };
    }
    Box::into_raw(Box::new(rb)) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkMassChangerUtil_IsValid(util: *mut c_void) -> i32 {
    !util.is_null() as i32
}

#[no_mangle]
pub extern "C" fn HkMassChangerUtil_Remove(util: *mut c_void) {
    if util.is_null() {
        return;
    }
    let _g = lock();
    let rb = unsafe { *Box::from_raw(util as *mut *mut c_void) };
    unsafe { body(rb).immovable_layers = 0 };
}

#[no_mangle]
pub extern "C" fn HkWheelResponseModifierUtil_Release(util: *mut c_void) {
    if util.is_null() {
        return;
    }
    let _g = lock();
    let rb = unsafe { *Box::from_raw(util as *mut *mut c_void) };
    unsafe { body(rb).wheel = false };
}
