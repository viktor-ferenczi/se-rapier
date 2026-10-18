//! Contact and collision events, contact point properties and the break-off util.
//!
//! The game learns about contacts only through callbacks. Per touching pair of bodies the
//! shim keeps one `Pair` with one set of contact point properties (Havok keeps them per
//! point; the game sets them to the same values for every point of a pair). Events:
//!
//! - New contact points, during the step from the backend's contact hook: `Manifold`
//!   events to the contact listeners and the sound listeners of both bodies. The game
//!   changes friction and restitution there (voxel materials, wheels) and disables
//!   contacts, and the solver uses that in the same step, as with Havok.
//! - After the step: collision added for pairs that started touching, the break-off
//!   util's logic and parts callbacks, `ManifoldAtEndOfStep` events for every point of
//!   bodies whose contact point callback delay allows it (0 means every step, grids and
//!   characters), and collision removed for pairs that stopped touching.
//!
//! Havok clips a contact's impulse at the break-off limit, so a grid that breaks keeps
//! moving into what it hit while the game deforms it. Rapier has no impulse limit: a
//! contact that would go over it is dropped for the step and the limit's impulse applied
//! after it (`cap_impulse`). The break-off parts callback runs with the velocities from
//! before the step visible to the game, so its damage code sees the impact speed.

use crate::abi::*;
use crate::backend::{ContactHook, ManifoldView, Material, PairContacts, V3};
use crate::world::{body, Body};
use std::collections::{HashMap, HashSet};
use std::ffi::c_void;

/// Points closer than this are touching (new contact events, the backend's lists)
const TOUCHING: f64 = 0.01;

/// Points a break-off parts callback gets at most, HAVOK_SHIM_BREAK_POINTS (step 10)
fn break_reported() -> usize {
    static N: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *N.get_or_init(|| {
        std::env::var("HAVOK_SHIM_BREAK_POINTS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(1)
    })
}

/// Steps a pair stays alive without touching before collision removed fires. Havok keeps
/// contacts up to its collision tolerance (0.1 m), so a small bounce doesn't end them.
const LINGER: u64 = 6;

// HkContactPointEvent.Type
const TYPE_MANIFOLD: i32 = 2;
const TYPE_MANIFOLD_AT_END_OF_STEP: i32 = 3;

// HkBreakOffLogicResult
const BREAK_OFF: i32 = 1;
const USE_LIMIT: i32 = 3;

/// No end-of-step events (MyPhysicsComponentBase.ContactPointDelay's default)
const NO_DELAYED_EVENTS: u16 = u16::MAX;

/// HkContactPoint: position, then normal (from B to A) with the distance in w
#[repr(C, align(16))]
#[derive(Clone, Copy, Default)]
pub struct Point {
    pos: [f32; 4],
    normal: [f32; 3],
    dist: f32,
}

impl Point {
    fn new(pos: V3, normal: V3, dist: f64) -> Point {
        Point {
            pos: [pos.x as f32, pos.y as f32, pos.z as f32, 0.0],
            normal: [normal.x as f32, normal.y as f32, normal.z as f32],
            dist: dist as f32,
        }
    }
}

/// HkContactPointProperties; HavokWrapper reads `user_data` at its offset directly.
#[repr(C)]
pub struct Props {
    impulse_applied: f32,
    friction: f32,
    user_data: u32, // 8
    restitution: f32,
    max_impulse: f32,
    max_impulse_per_step: f32,
    is_new: u8,
    disabled: u8,
    potential: u8,
    used: u8,
}

const OFF_PROPS_USER_DATA: i32 = 8;

/// HkContactPointEvent, with HkCollisionEvent at its start. The offsets are the real
/// Havok's (`native/abi-bench` scene `contact_api`), HavokWrapper reads them directly.
#[repr(C)]
struct Event {
    source: i32,              // 0
    _pad0: i32,               // 4
    bodies: [*mut c_void; 2], // 8
    pair: *mut Pair,          // 24
    ty: i32,                  // 32
    _pad1: i32,               // 36
    point: *mut Point,        // 40
    props: *mut Props,        // 48
    firing: u8,               // 56
    first: u8,                // 57
    last: u8,                 // 58
    _pad2: [u8; 5],           // 59
    sep_ptr: *mut f32,        // 64
    sep: f32,                 // 72
    id: u16,                  // 76
    keys: [u32; 2],           // 80
}

const OFF_EVENT_BODIES: i32 = 8;

pub struct Pair {
    a: *mut Body,
    b: *mut Body,
    props: Props,
    keys: [u32; 2],
    /// From B towards A
    normal: V3,
    /// The points of the last step: position, distance, id
    points: Vec<(V3, f64, u64)>,
    /// Ids of the points touching at the previous step and at this one
    prev_ids: HashSet<u64>,
    cur_ids: HashSet<u64>,
    /// Normal impulse per point at the last step
    impulse: f64,
    born: u64,
    seen: u64,
    /// Created after the step: the hook still has to set the materials
    fresh: bool,
    /// The break-off logic ran for this pair, and whether it said to break at once
    logic_done: bool,
    break_now: bool,
    /// The step whose contact was dropped because it would break, with the impulse at
    /// the limit to apply instead and where
    capped_step: u64,
    /// Capped at an earlier step: only an impact's first step is capped
    capped_before: bool,
    /// A body left the world and the pair's collision removed events fired then
    /// (`end_collisions`); it waits to be dropped with the lingering pairs
    ended: bool,
    cap: (f64, V3),
}

#[derive(Default)]
pub struct Contacts {
    pairs: HashMap<(usize, usize), Box<Pair>>,
    pub step: u64,
}

pub struct Listener {
    on_point: Option<extern "C" fn(*mut c_void, *mut c_void)>,
    added: Option<extern "C" fn(*mut c_void, *mut c_void)>,
    removed: Option<extern "C" fn(*mut c_void, *mut c_void)>,
    sound: bool,
    /// Contact point callbacks per step, 0 for no limit
    limit: i32,
    used: i32,
    step: u64,
}

pub struct BreakUtil {
    logic: Option<extern "C" fn(*mut c_void, *mut c_void, u32, *mut f32) -> i32>,
    parts: Option<extern "C" fn(*mut c_void, *mut c_void) -> u8>,
}

/// HkBreakOffPoints_Get's output (HkBreakOffPoints.HkBreakOffPointInternal)
#[repr(C)]
#[derive(Clone, Copy)]
struct BreakPoint {
    body: *mut c_void,
    point: *mut Point,
    props: *mut Props,
    impulse: f32,
    direction: f32,
    key: u32,
    is_contact: u8,
}

struct BreakPoints {
    items: Vec<BreakPoint>,
}

/// The break-off util of the world; the game makes one per world (HkWorld.BreakOffPartsUtil)
static UTIL: std::sync::atomic::AtomicPtr<BreakUtil> =
    std::sync::atomic::AtomicPtr::new(std::ptr::null_mut());

fn key(a: *mut Body, b: *mut Body) -> (usize, usize) {
    let (a, b) = (a as usize, b as usize);
    (a.min(b), a.max(b))
}

pub fn tracked(b: &Body) -> bool {
    !b.listeners.is_empty() || b.breakable.is_some() || b.motion_type == crate::world::MT_CHARACTER
}

/// The bodies touching `b` at the last step, with the contact normal pointing towards `b`
pub fn touching(c: &Contacts, b: *mut Body) -> Vec<(*mut Body, V3, Vec<(V3, f64)>)> {
    c.pairs
        .values()
        .filter(|p| (p.a == b || p.b == b) && p.seen == c.step && !p.points.is_empty())
        .map(|p| {
            let (other, n) = if p.a == b {
                (p.b, p.normal)
            } else {
                (p.a, -p.normal)
            };
            (other, n, p.points.iter().map(|q| (q.0, q.1)).collect())
        })
        .collect()
}

pub fn velocity_of(b: &Body, p: V3) -> V3 {
    velocity_at(b, p)
}

/// Havok's HkContactPointEvent.ContactPointId, stable while the point lasts
fn short_id(id: u64) -> u16 {
    (id ^ id >> 16 ^ id >> 32 ^ id >> 48) as u16
}

/// A pair keeps the order of its first contact, except that a fixed body is B, as Havok
/// reports a moving body against the world.
fn new_pair(a: *mut Body, b: *mut Body, step: u64, mat: &Material) -> Box<Pair> {
    let (a, b) = if unsafe { (*a).is_fixed() && !(*b).is_fixed() } {
        (b, a)
    } else {
        (a, b)
    };
    let limit = |p: *mut Body| unsafe { (*p).breakable.unwrap_or(f32::INFINITY) };
    Box::new(Pair {
        a,
        b,
        props: Props {
            impulse_applied: 0.0,
            friction: mat.friction as f32,
            user_data: 0,
            restitution: mat.restitution as f32,
            max_impulse: limit(a).min(limit(b)),
            max_impulse_per_step: f32::INFINITY,
            is_new: 1,
            disabled: 0,
            potential: 1,
            used: 0,
        },
        keys: [crate::shapes::NO_KEY; 2],
        normal: V3::ZERO,
        points: vec![],
        prev_ids: HashSet::new(),
        cur_ids: HashSet::new(),
        impulse: 0.0,
        born: step,
        seen: step,
        fresh: false,
        logic_done: false,
        break_now: false,
        capped_step: 0,
        capped_before: false,
        ended: false,
        cap: (0.0, V3::ZERO),
    })
}

/// Velocity of a body at a world point, from what the game sees
fn velocity_at(b: &Body, p: V3) -> V3 {
    b.lin_vel + b.ang_vel.cross(p - b.center_of_mass_world())
}

/// Calls the listeners of both bodies for one point. `ty` Manifold also reaches the
/// sound listeners.
fn fire_point(pair: &mut Pair, step: u64, i: usize, ty: i32, sep: f32, sides: [bool; 2]) {
    let (pos, dist, pid) = pair.points[i];
    let n = pair.points.len();
    for side in 0..2 {
        if !sides[side] {
            continue;
        }
        let owner = if side == 0 { pair.a } else { pair.b };
        let listeners = unsafe { (*owner).listeners.clone() };
        for l in listeners {
            let l = unsafe { &mut *(l as *mut Listener) };
            if l.sound && ty != TYPE_MANIFOLD {
                continue;
            }
            if !l.sound && l.limit > 0 {
                if l.step != step {
                    (l.step, l.used) = (step, 0);
                }
                if l.used >= l.limit {
                    continue;
                }
                l.used += 1;
            }
            let Some(cb) = l.on_point else {
                continue;
            };
            let mut point = Point::new(pos, pair.normal, dist);
            let mut sep_value = sep;
            let mut ev = Event {
                source: side as i32,
                _pad0: 0,
                bodies: [pair.a as *mut c_void, pair.b as *mut c_void],
                pair: pair as *mut Pair,
                ty,
                _pad1: 0,
                point: &mut point,
                props: &mut pair.props,
                firing: 1,
                first: (i == 0) as u8,
                last: (i + 1 == n) as u8,
                _pad2: [0; 5],
                sep_ptr: if ty == TYPE_MANIFOLD {
                    &mut sep_value
                } else {
                    std::ptr::null_mut()
                },
                sep,
                id: short_id(pid),
                keys: pair.keys,
            };
            cb(
                l as *mut Listener as *mut c_void,
                &mut ev as *mut Event as *mut c_void,
            );
        }
    }
}

fn fire_collision(pair: &mut Pair, added: bool) {
    for side in 0..2 {
        let owner = if side == 0 { pair.a } else { pair.b };
        let listeners = unsafe { (*owner).listeners.clone() };
        for l in listeners {
            let l = unsafe { &*(l as *mut Listener) };
            let Some(cb) = (if added { l.added } else { l.removed }) else {
                continue;
            };
            let mut ev = Event {
                source: side as i32,
                _pad0: 0,
                bodies: [pair.a as *mut c_void, pair.b as *mut c_void],
                pair: pair as *mut Pair,
                ty: TYPE_MANIFOLD,
                _pad1: 0,
                point: std::ptr::null_mut(),
                props: &mut pair.props,
                firing: 0,
                first: 0,
                last: 0,
                _pad2: [0; 5],
                sep_ptr: std::ptr::null_mut(),
                sep: 0.0,
                id: 0,
                keys: pair.keys,
            };
            cb(
                l as *const Listener as *mut c_void,
                &mut ev as *mut Event as *mut c_void,
            );
        }
    }
}

/// The backend's contact hook, run inside the step. The step's thread holds BIG.
pub struct Hook<'a> {
    pub contacts: std::cell::RefCell<&'a mut Contacts>,
}

impl ContactHook for Hook<'_> {
    fn collides(&self, a: u64, b: u64) -> bool {
        let (a, b) = unsafe { (&*(a as *const Body), &*(b as *const Body)) };
        crate::queries::system_collides(a.filter_info, b.filter_info).unwrap_or(true)
    }

    fn manifold(&self, m: &ManifoldView, mat: &mut Material) {
        let (a, b) = (m.a as *mut Body, m.b as *mut Body);
        let (ba, bb) = unsafe { (&*a, &*b) };
        let pushes = |x: &Body, y: &Body| x.immovable() >> (y.filter_info & 0x1f) & 1 == 0;
        mat.dominance = pushes(ba, bb) as i16 - pushes(bb, ba) as i16;
        if !tracked(ba) && !tracked(bb) {
            return;
        }
        let mut c = self.contacts.borrow_mut();
        let step = c.step;
        c.drop_ended(key(a, b));
        let pair = c
            .pairs
            .entry(key(a, b))
            .or_insert_with(|| new_pair(a, b, step, mat));
        if pair.fresh {
            pair.fresh = false;
            pair.props.friction = mat.friction as f32;
            pair.props.restitution = mat.restitution as f32;
        }
        let flip = pair.a != a;
        if pair.seen != step {
            pair.seen = step;
            pair.points.clear();
            pair.prev_ids = std::mem::take(&mut pair.cur_ids);
        }
        let normal = if flip { -m.normal } else { m.normal };
        pair.normal = normal;
        pair.keys = if flip {
            [m.key_b, m.key_a]
        } else {
            [m.key_a, m.key_b]
        };
        let sides = [!ba.listeners.is_empty(), !bb.listeners.is_empty()];
        if sides[0] || sides[1] {
            let start = pair.points.len();
            pair.points
                .extend(m.points.iter().map(|p| (p.pos, p.dist, p.id)));
            for (k, p) in m.points.iter().enumerate() {
                let new = pair.cur_ids.insert(p.id) && !pair.prev_ids.contains(&p.id);
                if new && p.dist <= TOUCHING && pair.props.disabled == 0 {
                    pair.props.is_new = 1;
                    fire_point(
                        pair,
                        step,
                        start + k,
                        TYPE_MANIFOLD,
                        p.sep_vel as f32,
                        sides,
                    );
                }
            }
        }
        if !pair.logic_done && (ba.breakable.is_some() || bb.breakable.is_some()) {
            pair.logic_done = true;
            break_logic(pair);
        }
        cap_impulse(pair, m, step);
        mat.friction = pair.props.friction as f64;
        mat.restitution = pair.props.restitution as f64;
        mat.enabled = pair.props.disabled == 0 && pair.capped_step != step;
        mat.wheel = ba.wheel || bb.wheel;
    }
}

/// Mass a body brings to a collision; fixed and keyframed bodies don't give way
fn collision_mass(b: &Body) -> f64 {
    if b.is_dynamic_or_character() {
        b.mass
    } else {
        f64::INFINITY
    }
}

/// Havok clips a contact's impulse at the break-off limit: the grid keeps moving into
/// what it hit while the game deforms it. Rapier can't clip, so when the impulse this
/// step's contact would need (stopping the approach, with restitution, spread over the
/// touching points as in `PairContacts::impulse`) goes over the limit, the pair's
/// contacts are dropped for the step and the limit's worth of impulse (never more than
/// the approach needs) is applied after it instead (`take_caps`). Only the first step of an impact is capped: capping every
/// step let the grid sink into what it hit, and the impulses that pushed it back out
/// broke it further. HAVOK_SHIM_BREAK_CAP=0 turns the cap off, 1 caps every step.
fn cap_impulse(pair: &mut Pair, m: &ManifoldView, step: u64) {
    if break_cap() == 0 || pair.capped_step == step || !pair.props.max_impulse.is_finite() {
        return;
    }
    if break_cap() == 2 && pair.capped_before {
        return;
    }
    // The bodies' approach: their fastest point's, but no faster than their centers close
    // in. A big, slowly turning grid's far corner moves much faster than the grid, and
    // capping on it threw an 800 t grid resting in the terrain at up to 70 m/s (its
    // damage kept making new pairs, each capped once).
    let (va, vb) = unsafe {
        (
            (*(m.a as *const Body)).lin_vel,
            (*(m.b as *const Body)).lin_vel,
        )
    };
    let closing = -(va - vb).dot(m.normal);
    let approach = m
        .points
        .iter()
        .map(|p| -p.sep_vel)
        .fold(0.0, f64::max)
        .min(closing);
    if approach <= 0.0 {
        return;
    }
    let (a, b) = unsafe { (&*pair.a, &*pair.b) };
    let m_eff = 1.0 / (1.0 / collision_mass(a) + 1.0 / collision_mass(b));
    if !m_eff.is_finite() || m_eff <= 0.0 {
        return;
    }
    // Spread over as many points as a pair's solver impulse usually is
    // (`PairContacts::impulse`): a grid hitting the ground touches with more than that
    let n = crate::backend::BREAK_POINTS;
    let per_point = (1.0 + pair.props.restitution as f64) * approach * m_eff / n as f64;
    if per_point <= pair.props.max_impulse as f64 && !pair.break_now {
        return;
    }
    let at = m.points.iter().map(|p| p.pos).sum::<V3>() / m.points.len().max(1) as f64;
    pair.capped_step = step;
    pair.capped_before = true;
    // Never more than stopping the approach takes: a contact the break-off logic breaks
    // (`break_now`) may need far less than the limit
    let limit = (pair.props.max_impulse as f64).min(per_point);
    pair.cap = (limit * n as f64, at);
    pair.impulse = per_point;
}

fn break_cap() -> u32 {
    static ON: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *ON.get_or_init(|| {
        std::env::var("HAVOK_SHIM_BREAK_CAP")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(2)
    })
}

/// The break-off util's logic callback for a new pair: the limit, or no breaking
fn break_logic(pair: &mut Pair) {
    let util = UTIL.load(std::sync::atomic::Ordering::Relaxed);
    let Some(logic) = (unsafe { util.as_ref() }).and_then(|u| u.logic) else {
        return;
    };
    for side in 0..2 {
        let (me, other) = if side == 0 {
            (pair.a, pair.b)
        } else {
            (pair.b, pair.a)
        };
        let Some(limit) = (unsafe { (*me).breakable }) else {
            continue;
        };
        let mut max = limit;
        match logic(
            me as *mut c_void,
            other as *mut c_void,
            pair.keys[side],
            &mut max,
        ) {
            USE_LIMIT => pair.props.max_impulse = pair.props.max_impulse.min(max),
            BREAK_OFF => pair.break_now = true,
            _ => pair.props.max_impulse = f32::INFINITY,
        }
    }
}

/// What to call after the step, outside BIG
pub struct Jobs {
    added: Vec<*mut Pair>,
    logic: Vec<*mut Pair>,
    parts: Vec<*mut Pair>,
    points: Vec<*mut Pair>,
    pub removed: Vec<(usize, usize)>,
    step: u64,
}

impl Contacts {
    /// Takes the touching pairs from the backend after the step. Caller holds BIG.
    pub fn collect(&mut self, list: Vec<PairContacts>) -> Jobs {
        let step = self.step;
        for pc in list {
            let (a, b) = (pc.a as *mut Body, pc.b as *mut Body);
            let mat = Material {
                friction: 0.5,
                restitution: 0.0,
                enabled: true,
                wheel: false,
                dominance: 0,
            };
            self.drop_ended(key(a, b));
            let pair = self.pairs.entry(key(a, b)).or_insert_with(|| {
                let mut p = new_pair(a, b, step, &mat);
                p.fresh = true;
                p
            });
            let flip = pair.a != a;
            if pair.seen != step {
                pair.prev_ids = std::mem::take(&mut pair.cur_ids);
            }
            pair.cur_ids.extend(pc.points.iter().map(|p| p.2));
            pair.seen = step;
            pair.normal = if flip { -pc.normal } else { pc.normal };
            pair.keys = if flip {
                [pc.key_b, pc.key_a]
            } else {
                [pc.key_a, pc.key_b]
            };
            pair.points = pc.points;
            if pair.capped_step != step {
                pair.impulse = pc.impulse;
            }
            pair.props.impulse_applied = pair.impulse as f32;
            pair.props.used = 1;
        }
        let mut jobs = Jobs {
            added: vec![],
            logic: vec![],
            parts: vec![],
            points: vec![],
            removed: vec![],
            step,
        };
        for (k, p) in self.pairs.iter_mut() {
            let ptr = &mut **p as *mut Pair;
            if p.seen + LINGER < step {
                jobs.removed.push(*k);
                continue;
            }
            if p.seen != step {
                p.points.clear();
                continue;
            }
            if p.born == step {
                jobs.added.push(ptr);
            }
            if !p.logic_done && unsafe { (*p.a).breakable.is_some() || (*p.b).breakable.is_some() }
            {
                p.logic_done = true;
                jobs.logic.push(ptr);
            }
            if p.props.max_impulse.is_finite() || p.born == step {
                jobs.parts.push(ptr);
            }
            jobs.points.push(ptr);
        }
        jobs
    }

    /// The impulses of the pairs whose contact was dropped at the break-off limit this
    /// step: (body A, body B, impulse on A along the normal, where). Caller holds BIG.
    pub fn take_caps(&self) -> Vec<(*mut Body, *mut Body, V3, V3)> {
        self.pairs
            .values()
            .filter(|p| p.capped_step == self.step)
            .map(|p| (p.a, p.b, p.normal * p.cap.0, p.cap.1))
            .collect()
    }

    /// Ends the pairs of a body that leaves the world, for `end_collisions`. The pairs stay
    /// in the map until they linger out: events of this step may still point at them.
    /// Caller holds BIG.
    pub fn end_pairs_of(&mut self, b: *mut Body) -> Vec<*mut Pair> {
        self.pairs
            .values_mut()
            .filter(|p| !p.ended && (p.a == b || p.b == b))
            .map(|p| {
                p.ended = true;
                &mut **p as *mut Pair
            })
            .collect()
    }

    /// A body that left the world and came back starts a new pair (its collision added
    /// event fires again). Only between steps' events: those may point at the pair.
    fn drop_ended(&mut self, k: (usize, usize)) {
        if self.pairs.get(&k).is_some_and(|p| p.ended) {
            self.pairs.remove(&k);
        }
    }

    /// Drops the pairs that stopped touching. Caller holds BIG.
    pub fn forget(&mut self, removed: &[(usize, usize)]) {
        for k in removed {
            self.pairs.remove(k);
        }
    }
}

impl Jobs {
    /// The break-off util: its logic for new pairs, then its parts callback for pairs whose
    /// contact impulse went over the limit. Runs while the game still sees the bodies'
    /// velocities from before the step.
    pub fn break_off(&self) {
        let util = UTIL.load(std::sync::atomic::Ordering::Relaxed);
        if util.is_null() {
            return;
        }
        let util = unsafe { &*util };
        for &p in &self.logic {
            break_logic(unsafe { &mut *p });
        }
        let Some(parts) = util.parts else {
            return;
        };
        for &p in &self.parts {
            let pair = unsafe { &mut *p };
            let over = pair.impulse > pair.props.max_impulse as f64;
            if !over && !pair.break_now {
                continue;
            }
            pair.break_now = false;
            for side in 0..2 {
                let (me, other) = if side == 0 {
                    (pair.a, pair.b)
                } else {
                    (pair.b, pair.a)
                };
                if unsafe { (*me).breakable.is_none() } {
                    continue;
                }
                // Havok reports the points over the limit, a few at the impact; the game
                // deforms the grid at each, so the deepest few stand in for them
                let mut deepest = pair.points.clone();
                deepest.sort_by(|a, b| a.1.total_cmp(&b.1));
                deepest.truncate(break_reported());
                let mut points: Vec<Point> = deepest
                    .iter()
                    .map(|&(pos, dist, _)| Point::new(pos, pair.normal, dist))
                    .collect();
                let impulse = pair.props.max_impulse.min(pair.impulse as f32);
                let mut bp = BreakPoints {
                    items: points
                        .iter_mut()
                        .map(|pt| BreakPoint {
                            body: other as *mut c_void,
                            point: pt,
                            props: &mut pair.props,
                            impulse,
                            direction: if side == 0 { 1.0 } else { -1.0 },
                            key: pair.keys[side],
                            is_contact: 1,
                        })
                        .collect(),
                };
                parts(
                    me as *mut c_void,
                    &mut bp as *mut BreakPoints as *mut c_void,
                );
            }
        }
    }

    /// Collision added, end-of-step contact points and collision removed events
    pub fn events(&self, contacts: &mut Contacts) {
        for &p in &self.added {
            fire_collision(unsafe { &mut *p }, true);
        }
        for &p in &self.points {
            let pair = unsafe { &mut *p };
            let due = |b: *mut Body| {
                let b = unsafe { &*b };
                let d = b.cp_delay;
                !b.listeners.is_empty()
                    && d != NO_DELAYED_EVENTS
                    && (d == 0 || self.step % (d as u64 + 1) == 0)
            };
            let sides = [due(pair.a), due(pair.b)];
            if !(sides[0] || sides[1]) || pair.props.disabled != 0 {
                continue;
            }
            for i in 0..pair.points.len() {
                let pos = pair.points[i].0;
                let (a, b) = unsafe { (&*pair.a, &*pair.b) };
                let sep = (velocity_at(a, pos) - velocity_at(b, pos)).dot(pair.normal) as f32;
                fire_point(pair, self.step, i, TYPE_MANIFOLD_AT_END_OF_STEP, sep, sides);
            }
            pair.props.is_new = 0;
            pair.props.potential = 0;
        }
        for k in &self.removed {
            if let Some(p) = contacts.pairs.get_mut(k).filter(|p| !p.ended) {
                fire_collision(p, false);
            }
        }
    }
}

// ---- listeners ----

fn callback<T: Copy>(p: *mut c_void) -> Option<T> {
    (!p.is_null()).then(|| unsafe { std::mem::transmute_copy::<*mut c_void, T>(&p) })
}

#[no_mangle]
pub extern "C" fn HkContactListener_Create(
    on_contact: *mut c_void,
    added: *mut c_void,
    removed: *mut c_void,
    limit: i32,
) -> *mut c_void {
    Box::into_raw(Box::new(Listener {
        on_point: callback(on_contact),
        added: callback(added),
        removed: callback(removed),
        sound: false,
        limit,
        used: 0,
        step: 0,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkContactSoundListener_Create(on_contact: *mut c_void) -> *mut c_void {
    Box::into_raw(Box::new(Listener {
        on_point: callback(on_contact),
        added: None,
        removed: None,
        sound: true,
        limit: 0,
        used: 0,
        step: 0,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkContactListener_SetCallbackLimit(l: *mut c_void, value: i32) {
    unsafe { (*(l as *mut Listener)).limit = value }
}

#[no_mangle]
pub extern "C" fn HkContactListener_ResetLimit(l: *mut c_void) {
    unsafe { (*(l as *mut Listener)).used = 0 }
}

#[no_mangle]
pub extern "C" fn HkEntity_SetContactListener(e: *mut c_void, l: *mut c_void, on: u8) {
    let _g = crate::world::lock();
    let b = unsafe { body(e) };
    b.listeners.retain(|x| *x != l);
    if flag(on) && !l.is_null() {
        b.listeners.push(l);
    }
}

#[no_mangle]
pub extern "C" fn HkEntity_GetContactPointCallbackDelay(e: *mut c_void) -> i32 {
    unsafe { body(e).cp_delay as i32 }
}

#[no_mangle]
pub extern "C" fn HkEntity_SetContactPointCallbackDelay(e: *mut c_void, v: i32) {
    unsafe { body(e).cp_delay = v.clamp(0, u16::MAX as i32) as u16 }
}

#[no_mangle]
pub extern "C" fn HkRigidBody_SetNumShapeKeysInContactPointProperties(_e: *mut c_void, _n: i32) {}

// ---- events ----

unsafe fn ev<'a>(p: *mut c_void) -> &'a mut Event {
    &mut *(p as *mut Event)
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetOffsets(bodies: *mut c_void) {
    out(bodies, OFF_EVENT_BODIES);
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
    let base = std::ptr::null::<Event>();
    let off = |f: *const u8| (f as usize - base as usize) as i32;
    unsafe {
        out(sep, off(std::ptr::addr_of!((*base).sep_ptr) as *const u8));
        out(ty, off(std::ptr::addr_of!((*base).ty) as *const u8));
        out(props, off(std::ptr::addr_of!((*base).props) as *const u8));
        out(cp, off(std::ptr::addr_of!((*base).point) as *const u8));
        out(firing, off(std::ptr::addr_of!((*base).firing) as *const u8));
        out(first, off(std::ptr::addr_of!((*base).first) as *const u8));
        out(last, off(std::ptr::addr_of!((*base).last) as *const u8));
    }
}

#[no_mangle]
pub extern "C" fn HkContactPointProperties_GetFieldOffsets(user_data: *mut c_void) {
    out(user_data, OFF_PROPS_USER_DATA);
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetSource(e: *mut c_void) -> i32 {
    unsafe { ev(e).source }
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetRigidBody(e: *mut c_void, i: i32) -> *mut c_void {
    unsafe { ev(e).bodies[(i & 1) as usize] }
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetBodyA(e: *mut c_void) -> *mut c_void {
    unsafe { ev(e).bodies[0] }
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetBodyB(e: *mut c_void) -> *mut c_void {
    unsafe { ev(e).bodies[1] }
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetContactPointCount(e: *mut c_void) -> i32 {
    unsafe { (*ev(e).pair).points.len() as i32 }
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_GetContactPointPropertiesAt(
    e: *mut c_void,
    _i: i32,
) -> *mut c_void {
    unsafe { &mut (*ev(e).pair).props as *mut Props as *mut c_void }
}

#[no_mangle]
pub extern "C" fn HkCollisionEvent_Disable(e: *mut c_void) {
    unsafe { (*ev(e).pair).props.disabled = 1 }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetBase(e: *mut c_void) -> *mut c_void {
    e
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_IsToi(_e: *mut c_void) -> i32 {
    0
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetSeparatingVelocity(e: *mut c_void) -> f32 {
    unsafe { ev(e).sep }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_SetSeparatingVelocity(e: *mut c_void, v: f32) {
    let e = unsafe { ev(e) };
    e.sep = v;
    if !e.sep_ptr.is_null() {
        unsafe { *e.sep_ptr = v };
    }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetEventType(e: *mut c_void) -> i32 {
    unsafe { ev(e).ty }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetContactPoint(e: *mut c_void) -> *mut c_void {
    unsafe { ev(e).point as *mut c_void }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetContactProperties(e: *mut c_void) -> *mut c_void {
    unsafe { ev(e).props as *mut c_void }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetContactPointId(e: *mut c_void) -> u16 {
    unsafe { ev(e).id }
}

#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetShapeKey(e: *mut c_void, body_index: i32) -> u32 {
    unsafe { ev(e).keys[(body_index & 1) as usize] }
}

/// Only the first level of keys: the child of the body's root container
#[no_mangle]
pub extern "C" fn HkContactPointEvent_GetShapeKeyWithShapeID(
    e: *mut c_void,
    body_index: i32,
    shape_index: i32,
) -> u32 {
    if shape_index == 0 {
        HkContactPointEvent_GetShapeKey(e, body_index)
    } else {
        crate::shapes::NO_KEY
    }
}

/// The velocities HavokWrapper reads in memory are current during callbacks.
#[no_mangle]
pub extern "C" fn HkContactPointEvent_AccessVelocities(_e: *mut c_void, _body_index: i32) {}

/// Takes the velocities the game wrote into the body's memory.
#[no_mangle]
pub extern "C" fn HkContactPointEvent_UpdateVelocities(e: *mut c_void, body_index: i32) {
    let b = unsafe { ev(e).bodies[(body_index & 1) as usize] };
    crate::world::take_mem_velocities(b);
}

// ---- contact points ----

unsafe fn point<'a>(p: *mut c_void) -> &'a mut Point {
    &mut *(p as *mut Point)
}

#[no_mangle]
pub extern "C" fn HkContactPoint_GetPosition(p: *mut c_void) -> Vector3 {
    let q = unsafe { point(p) };
    Vector3 {
        x: q.pos[0],
        y: q.pos[1],
        z: q.pos[2],
    }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_SetPosition(p: *mut c_void, v: Vector3) {
    unsafe { point(p).pos = [v.x, v.y, v.z, 0.0] }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_GetNormalAndDistance(p: *mut c_void) -> Vector4 {
    let q = unsafe { point(p) };
    Vector4 {
        x: q.normal[0],
        y: q.normal[1],
        z: q.normal[2],
        w: q.dist,
    }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_SetNormalAndDistance(p: *mut c_void, v: Vector4) {
    let q = unsafe { point(p) };
    q.normal = [v.x, v.y, v.z];
    q.dist = v.w;
}

#[no_mangle]
pub extern "C" fn HkContactPoint_GetNormal(p: *mut c_void) -> Vector3 {
    let q = unsafe { point(p) };
    Vector3 {
        x: q.normal[0],
        y: q.normal[1],
        z: q.normal[2],
    }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_SetNormal(p: *mut c_void, v: Vector3) {
    unsafe { point(p).normal = [v.x, v.y, v.z] }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_GetDistance(p: *mut c_void) -> f32 {
    unsafe { point(p).dist }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_SetDistance(p: *mut c_void, v: f32) {
    unsafe { point(p).dist = v }
}

#[no_mangle]
pub extern "C" fn HkContactPoint_Flip(p: *mut c_void) {
    let q = unsafe { point(p) };
    q.normal = q.normal.map(|x| -x);
}

// ---- contact point properties ----

unsafe fn props<'a>(p: *mut c_void) -> &'a mut Props {
    &mut *(p as *mut Props)
}

macro_rules! props_getter {
    ($name:ident, $ty:ty, |$p:ident| $e:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(p: *mut c_void) -> $ty {
            let $p = unsafe { props(p) };
            $e
        }
    };
}

macro_rules! props_setter {
    ($name:ident, $ty:ty, |$p:ident, $v:ident| $e:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(p: *mut c_void, $v: $ty) {
            let $p = unsafe { props(p) };
            $e;
        }
    };
}

props_getter!(HkContactPointProperties_GetImpulseApplied, f32, |p| p
    .impulse_applied);
props_getter!(HkContactPointProperties_GetInternalSolverData, f32, |p| p
    .impulse_applied);
props_getter!(HkContactPointProperties_WasUsed, i32, |p| p.used as i32);
props_getter!(HkContactPointProperties_GetFriction, f32, |p| p.friction);
props_setter!(HkContactPointProperties_SetFriction, f32, |p, v| p
    .friction =
    v);
props_getter!(HkContactPointProperties_GetRestitution, f32, |p| p
    .restitution);
props_setter!(HkContactPointProperties_SetRestitution, f32, |p, v| p
    .restitution =
    v);
props_getter!(HkContactPointProperties_IsPotential, i32, |p| p.potential
    as i32);
props_getter!(HkContactPointProperties_GetMaxImpulsePerStep, f32, |p| p
    .max_impulse_per_step);
props_setter!(
    HkContactPointProperties_SetMaxImpulsePerStep,
    f32,
    |p, v| p.max_impulse_per_step = v
);
props_getter!(HkContactPointProperties_GetMaxImpulse, f32, |p| p
    .max_impulse);
props_setter!(HkContactPointProperties_SetMaxImpulse, f32, |p, v| p
    .max_impulse =
    v);
props_getter!(HkContactPointProperties_GetIsDisabled, i32, |p| p.disabled
    as i32);
props_setter!(HkContactPointProperties_SetIsDisabled, u8, |p, v| p
    .disabled =
    flag(v) as u8);
props_getter!(HkContactPointProperties_GetIsNew, i32, |p| p.is_new as i32);
props_setter!(HkContactPointProperties_SetIsNew, u8, |p, v| p.is_new =
    flag(v) as u8);
props_getter!(HkContactPointProperties_GetUserData, u32, |p| p.user_data);
props_setter!(HkContactPointProperties_SetUserData, u32, |p, v| p
    .user_data =
    v);

// ---- break-off util ----

#[no_mangle]
pub extern "C" fn HkBreakOffPartsUtil_Create(
    logic: *mut c_void,
    parts: *mut c_void,
) -> *mut c_void {
    let util = Box::into_raw(Box::new(BreakUtil {
        logic: callback(logic),
        parts: callback(parts),
    }));
    UTIL.store(util, std::sync::atomic::Ordering::Relaxed);
    util as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkBreakOffPartsUtil_Release(_u: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkBreakOffPartsUtil_MarkEntityBreakable(
    _u: *mut c_void,
    e: *mut c_void,
    max: f32,
) {
    let _g = crate::world::lock();
    unsafe { body(e).breakable = Some(max) }
}

/// Keys aren't tracked: a piece makes the whole body breakable at the piece's limit.
#[no_mangle]
pub extern "C" fn HkBreakOffPartsUtil_MarkPieceBreakable(
    _u: *mut c_void,
    e: *mut c_void,
    _key: u32,
    max: f32,
) {
    let _g = crate::world::lock();
    let b = unsafe { body(e) };
    b.breakable = Some(b.breakable.map_or(max, |m| m.min(max)));
}

#[no_mangle]
pub extern "C" fn HkBreakOffPartsUtil_UnmarkEntityBreakable(_u: *mut c_void, e: *mut c_void) {
    let _g = crate::world::lock();
    unsafe { body(e).breakable = None }
}

#[no_mangle]
pub extern "C" fn HkBreakOffPartsUtil_UnmarkPieceBreakable(
    _u: *mut c_void,
    _e: *mut c_void,
    _key: u32,
) {
}

#[no_mangle]
pub extern "C" fn HkBreakOffPoints_Count(p: *mut c_void) -> i32 {
    unsafe { (&(*(p as *mut BreakPoints)).items).len() as i32 }
}

#[no_mangle]
pub extern "C" fn HkBreakOffPoints_Get(p: *mut c_void, i: i32, info: *mut c_void) {
    if let Some(item) = unsafe { (&(*(p as *mut BreakPoints)).items).get(i as usize) } {
        out(info, *item);
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_AddWorldExtension(_w: *mut c_void, _ext: *mut c_void) {}

/// Havok ends a body's collisions when it leaves the world: the collision removed events
/// of its pairs fire right away, not after the pairs linger (by then the game may have
/// disposed of the body, and MyWheel's handler failed on it). Call without BIG: the
/// listeners call back into the shim.
pub fn end_collisions(pairs: Vec<*mut Pair>) {
    for p in pairs {
        fire_collision(unsafe { &mut *p }, false);
    }
}
