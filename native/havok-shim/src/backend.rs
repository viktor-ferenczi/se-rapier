//! The engine boundary. The ABI layer (world.rs, shapes.rs, constraints.rs) keeps
//! Havok's object model and talks to a physics engine only through `Backend`, with
//! shapes already flattened into primitives. Rapier implements it here; another engine
//! (Jolt, Bullet) would be a second implementation of the same trait.

use rapier3d_f64::parry::query::ShapeCastOptions;
use rapier3d_f64::parry::utils::PoseOpt;
use rapier3d_f64::prelude::*;
use std::collections::HashMap;

pub type V3 = rapier3d_f64::glamx::DVec3;
pub type Q = rapier3d_f64::glamx::DQuat;

/// One convex piece of a flattened shape, in body space.
#[derive(Clone, Debug)]
pub enum Geom {
    Box {
        half: V3,
    },
    Sphere {
        radius: f64,
    },
    Capsule {
        a: V3,
        b: V3,
        radius: f64,
    },
    /// Axis from `a` to `b`
    Cylinder {
        a: V3,
        b: V3,
        radius: f64,
    },
    Convex {
        points: Vec<V3>,
    },
    Mesh {
        vertices: Vec<V3>,
        triangles: Vec<[u32; 3]>,
    },
}

#[derive(Clone, Debug)]
pub struct Prim {
    pub pos: V3,
    pub rot: Q,
    /// Havok's convex radius, grown onto the core geometry
    pub radius: f64,
    /// Shape key of the root container's child this comes from (contact events)
    pub key: u32,
    pub geom: Geom,
    /// Non-zero: a sensor reporting overlaps to this phantom (its shape address)
    pub sensor: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    Dynamic,
    /// Havok's character motion: dynamic, but never rotated by the solver
    Character,
    Keyframed,
    Fixed,
}

#[derive(Clone, Debug)]
pub struct BodyDesc {
    pub motion: Motion,
    pub pos: V3,
    pub rot: Q,
    pub lin_vel: V3,
    pub ang_vel: V3,
    pub mass: f64,
    pub com: V3,
    pub inertia: V3,
    pub linear_damping: f64,
    pub angular_damping: f64,
    pub friction: f64,
    pub restitution: f64,
    /// Collision layer (Havok group filter, 0..31) and the layers it collides with
    pub layer: u32,
    pub layer_mask: u32,
    /// Continuous collision detection (Havok's Moving, Critical and Bullet qualities)
    pub ccd: bool,
    /// Opaque value contacts report for this body (the ABI layer's body address)
    pub user: u64,
    /// Whether the body may fall asleep when it comes to rest
    pub can_sleep: bool,
    pub prims: Vec<Prim>,
}

/// A contact point while the engine builds the solver's contacts
#[derive(Clone, Copy, Debug)]
pub struct HookPoint {
    /// World position, on body B's surface
    pub pos: V3,
    pub dist: f64,
    /// Relative velocity of A against B along the normal; negative when approaching
    pub sep_vel: f64,
    /// Identifies the point across steps (the touching features)
    pub id: u64,
}

/// A contact manifold between bodies A and B (their `BodyDesc::user` values) before the
/// solver sees it. The normal points from B towards A, as in Havok.
pub struct ManifoldView<'a> {
    pub a: u64,
    pub b: u64,
    pub key_a: u32,
    pub key_b: u32,
    pub normal: V3,
    pub points: &'a [HookPoint],
}

/// What the solver uses for a manifold; the hook starts from the bodies' materials
/// combined as Havok does (geometric mean) and may change them.
pub struct Material {
    pub friction: f64,
    pub restitution: f64,
    pub enabled: bool,
    /// A wheel touches: its friction stays as the game set it (MyWheel), without the
    /// grid and sliding factors
    pub wheel: bool,
    /// Positive: B can't move A; negative: A can't move B (Havok's mass changer)
    pub dominance: i16,
}

/// Called during the step for every contact manifold, before the solver.
pub trait ContactHook {
    fn manifold(&self, m: &ManifoldView, mat: &mut Material);
    /// Whether two bodies (their `user` values) may touch at all. The collision layers
    /// are already checked; this is for what the layers can't say, Havok's system groups.
    fn collides(&self, a: u64, b: u64) -> bool;
}

/// A touching pair after the step, as the solver saw it
pub struct PairContacts {
    pub a: u64,
    pub b: u64,
    pub key_a: u32,
    pub key_b: u32,
    /// From B towards A
    pub normal: V3,
    /// World position (on B), distance and id of each point
    pub points: Vec<(V3, f64, u64)>,
    /// The solver's normal impulse per touching point (see `contacts`)
    pub impulse: f64,
}

/// A ray cast's hit: the body (its `user` value), the shape key of the primitive hit,
/// where, the surface normal there, and the fraction of the ray to it
#[derive(Clone, Copy, Debug)]
/// A ray or shape cast hit: the body (its `user` value), the shape key, the contact point,
/// the hit surface's normal and the fraction of the way
pub struct RayHit {
    pub user: u64,
    pub key: u32,
    pub pos: V3,
    pub normal: V3,
    pub fraction: f64,
}

#[derive(Clone, Copy, Debug)]
pub enum JointKind {
    Fixed,
    /// Havok's ragdoll joint: a ball socket whose frames have the twist axis as X and the
    /// planes axis as Y. Rapier limits each angular axis on its own, so the cone becomes
    /// +-cone about Y and Z, and the planes limit narrows Z: an approximation of Havok's
    /// cone. Friction is a velocity motor to 0 on the three axes.
    Ragdoll {
        twist: (f64, f64),
        cone: f64,
        planes: (f64, f64),
        friction: f64,
    },
    /// Hinge: free about the frames' X axis
    Hinge {
        /// Velocity motor (rad/s, max torque)
        motor: Option<(f64, f64)>,
        /// Braking torque (a velocity motor to 0)
        friction: Option<f64>,
        /// The angle stays within this either side of 0
        limit: Option<f64>,
    },
    /// Slides along the frames' X axis (HkPrismaticConstraintData), within the limits
    Prismatic {
        limits: Option<(f64, f64)>,
    },
    /// Wheel on a suspension (HkCustomWheelConstraintData). Frame 1 is on the wheel with
    /// X its axle, frame 2 on the chassis with X the steered axle and Y the suspension
    /// axis; the wheel moves along that Y and spins about X.
    Wheel {
        /// Travel along the suspension axis (min, max)
        travel: (f64, f64),
        /// Spring towards the pivot: stiffness and damping per unit of effective mass
        spring: (f64, f64),
        /// Axle friction torque while the friction is on
        friction: Option<f64>,
        /// The spin stays within this either side of 0 (the parking brake)
        lock: Option<f64>,
    },
}

impl JointKind {
    /// Havok's hinge and wheel angles are body A's rotation relative to body B, and their
    /// motors drive that angle: the Rapier joint's first body is B
    fn b_first(&self) -> bool {
        matches!(self, JointKind::Hinge { .. } | JointKind::Wheel { .. })
    }
}

/// Gain of the velocity motors (rotors, braking, axle friction), HAVOK_SHIM_MOTOR_GAIN:
/// Havok's motor holds its target velocity within its maximum force, where Rapier's factor
/// works like damping (1 left a rotor at 91 % of its speed against the body's angular
/// damping)
fn motor_gain() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_MOTOR_GAIN", 1e6))
}

/// Damping ratio of soft (malleable) joints
const JOINT_DAMPING_RATIO: f64 = 0.5;

/// A joint between two bodies, with its frame in each body's space
#[derive(Clone, Copy, Debug)]
pub struct JointDesc {
    pub kind: JointKind,
    pub f1: (V3, Q),
    pub f2: (V3, Q),
    /// Natural frequency (Hz) of the locked axes, None: rigid (a malleable constraint)
    pub softness: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BodyState {
    pub pos: V3,
    pub rot: Q,
    pub lin_vel: V3,
    pub ang_vel: V3,
}

pub trait Backend: Send {
    fn add_body(&mut self, desc: &BodyDesc) -> u64;
    fn remove_body(&mut self, id: u64);
    // Pose, velocity and impulse changes wake a sleeping body, as Havok's activate does,
    // but leave an awake body's sleep timer alone: the game pushes some grids every frame
    // (thrust that holds a hovering ship, the suspension), and Havok still deactivates them
    fn set_pose(&mut self, id: u64, pos: V3, rot: Q);
    fn set_velocity(&mut self, id: u64, lin: V3, ang: V3);
    /// Linear and angular damping
    fn set_damping(&mut self, id: u64, lin: f64, ang: f64);
    /// Friction and restitution of all of a body's colliders
    fn set_material(&mut self, id: u64, friction: f64, restitution: f64);
    /// A new collision layer and the layers it collides with, for all of a body's colliders
    fn set_layer(&mut self, id: u64, layer: u32, layer_mask: u32);
    fn apply_impulse(&mut self, id: u64, impulse: V3, point: Option<V3>);
    fn apply_angular_impulse(&mut self, id: u64, impulse: V3);
    /// A force kept for the next step only (gravity actions)
    fn add_force(&mut self, id: u64, force: V3);
    fn add_joint(&mut self, a: u64, b: u64, joint: &JointDesc) -> Option<u64>;
    fn update_joint(&mut self, id: u64, joint: &JointDesc);
    fn remove_joint(&mut self, id: u64);
    /// The linear impulse a joint applied in the last step (in world space) and where:
    /// Havok breaks a breakable constraint on it
    fn joint_impulse(&self, id: u64) -> Option<(V3, V3)>;
    fn step(&mut self, dt: f64, hook: &dyn ContactHook);
    /// The touching pairs whose bodies `want` accepts, after the step
    fn contacts(&self, want: &dyn Fn(u64, u64) -> bool, out: &mut Vec<PairContacts>);
    fn state(&self, id: u64) -> BodyState;
    fn sleeping(&self, id: u64) -> bool;
    /// Why an awake body doesn't sleep, for HAVOK_SHIM_SLEEP_DEBUG: its speeds, sleep
    /// timer and contacts
    fn sleep_debug(&self, _id: u64) -> String {
        String::new()
    }
    /// The body's sleep timer (seconds it has been still), for HAVOK_SHIM_SLEEP_DEBUG
    fn sleep_timer(&self, _id: u64) -> f64 {
        0.0
    }
    /// Puts a body to sleep or wakes it
    fn set_sleeping(&mut self, id: u64, sleep: bool);
    fn set_can_sleep(&mut self, id: u64, can: bool);
    /// Continuous collision detection on or off (Havok's quality type)
    fn set_ccd(&mut self, id: u64, on: bool);
    /// Sweeps a body's shape by `dir * dist` against the rest of the world: the body it
    /// hits first (its `user` value), the hit point and the normal there, and how far
    fn sweep(&self, id: u64, dir: V3, dist: f64) -> Option<(u64, V3, V3, f64)>;
    /// Whether the body's center is inside voxel terrain: the first voxel triangle a ray
    /// from it along `out` (away from the planet) hits is seen from behind. Returns the
    /// voxel body's `user` value.
    fn inside_voxel(&self, id: u64, out: V3) -> Option<u64>;
    /// The ray's hits, nearest first (only the nearest unless `all`), on colliders that
    /// aren't sensors and whose body passes `keep` (its `user` value)
    fn cast_ray(&self, from: V3, to: V3, all: bool, keep: &dyn Fn(u64) -> bool) -> Vec<RayHit>;
    /// World AABB of a body's colliders
    fn aabb(&self, id: u64) -> Option<(V3, V3)>;
    /// A collider added to a body after creation, with the body's material and layers
    /// (voxel cells)
    fn add_part(&mut self, id: u64, prim: &Prim) -> Option<u64>;
    fn remove_part(&mut self, part: u64);
    /// What overlaps each sensor: (phantom, the sensor body's `user`, the other body's
    /// `user`, the shape key of the other body's child), once each
    fn overlaps(&self, out: &mut Vec<(u64, u64, u64, u32)>);
    /// The non-sensor colliders a shape at `pos`/`rot` overlaps, whose body passes `keep`:
    /// (body `user`, shape key) per overlapping child, grouped by body
    fn overlap(
        &self,
        prims: &[Prim],
        pos: V3,
        rot: Q,
        keep: &dyn Fn(u64) -> bool,
    ) -> Vec<(u64, u32)>;
    /// Sweeps a shape from `pos`/`rot` to `to` (translation only): the hits, nearest first
    /// (only the nearest unless `all`), on non-sensor colliders whose body passes `keep`
    fn cast_shape(
        &self,
        prims: &[Prim],
        pos: V3,
        rot: Q,
        to: V3,
        all: bool,
        keep: &dyn Fn(u64) -> bool,
    ) -> Vec<RayHit>;
}

struct BodyEntry {
    handle: RigidBodyHandle,
    groups: InteractionGroups,
    friction: f64,
    restitution: f64,
    user: u64,
}

/// What a collider stands for: its body's `user` value and the shape key of each of its
/// subshapes (one entry for a simple collider)
struct ColliderInfo {
    user: u64,
    keys: Vec<u32>,
    /// The phantom a sensor reports to, 0 for solid colliders
    phantom: u64,
}

impl ColliderInfo {
    fn key(&self, sub: u32) -> u32 {
        let i = if self.keys.len() > 1 { sub as usize } else { 0 };
        self.keys.get(i).copied().unwrap_or(crate::shapes::NO_KEY)
    }
}

/// The child of a compound collider a world space ray hits at `toi` (0 for others)
fn ray_child(c: &Collider, ray: &Ray, toi: f64) -> u32 {
    let Some(compound) = c.shape().as_compound() else {
        return 0;
    };
    let local = ray.inverse_transform_by(c.position());
    compound
        .shapes()
        .iter()
        .enumerate()
        .filter_map(|(i, (pose, s))| {
            let t = s.cast_ray(pose, &local, toi + 1e-3, true)?;
            Some((i, (t - toi).abs()))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map_or(0, |(i, _)| i as u32)
}

/// A query shape made of primitives: the single one at its own pose, or a compound
fn query_shape(prims: &[Prim]) -> Option<(Pose, SharedShape)> {
    let mut parts: Vec<(Pose, SharedShape)> = prims
        .iter()
        .filter_map(RapierBackend::collider)
        .map(|c| (c.position, c.shape))
        .collect();
    match parts.len() {
        0 => None,
        1 => parts.pop(),
        _ => Some((Pose::IDENTITY, SharedShape::compound(parts))),
    }
}

/// Keys of the shape primitives in `b` (at `pb`) that the shape `a` (at `pa`) overlaps or
/// comes closer to than `tolerance`, all of them or only the first. Shape against shape
/// queries: no world involved.
pub fn prims_overlap(
    a: &[Prim],
    pa: (V3, Q),
    b: &[Prim],
    pb: (V3, Q),
    tolerance: f64,
    first: bool,
) -> Vec<u32> {
    let Some((local, shape)) = query_shape(a) else {
        return vec![];
    };
    let qa = Pose::from_parts(pa.0, pa.1) * local;
    let aabb = shape.compute_aabb(&qa);
    let pb = Pose::from_parts(pb.0, pb.1);
    let mut keys = vec![];
    for p in b {
        // Building a block's hull costs more than the test: cull by a bounding sphere first
        let (c, r) = prim_sphere(p);
        let c = pb * c;
        if aabb.distance_to_local_point(c, true) > r + tolerance {
            continue;
        }
        let Some(cb) = RapierBackend::collider(p) else {
            continue;
        };
        let at = pb * cb.position;
        let hit = if tolerance > 0.0 {
            rapier3d_f64::parry::query::distance(&qa, &*shape, &at, &*cb.shape)
                .is_ok_and(|d| d.distance < tolerance)
        } else {
            rapier3d_f64::parry::query::intersection_test(&qa, &*shape, &at, &*cb.shape)
                .is_ok_and(|h| h.intersecting)
        };
        if hit {
            keys.push(p.key);
            if first {
                break;
            }
        }
    }
    keys.dedup();
    keys
}

/// A sphere around a primitive, in the space of its body
fn prim_sphere(p: &Prim) -> (V3, f64) {
    let around = |pts: &[V3]| {
        let c = pts.iter().copied().sum::<V3>() / pts.len().max(1) as f64;
        let r = pts.iter().map(|x| (*x - c).length()).fold(0.0, f64::max);
        (c, r)
    };
    let (c, r) = match &p.geom {
        Geom::Box { half } => (V3::ZERO, half.length()),
        Geom::Sphere { radius } => (V3::ZERO, *radius),
        Geom::Capsule { a, b, radius } => ((*a + *b) / 2.0, (*b - *a).length() / 2.0 + radius),
        Geom::Cylinder { a, b, radius } => {
            let h = (*b - *a).length() / 2.0;
            ((*a + *b) / 2.0, (h * h + radius * radius).sqrt())
        }
        Geom::Convex { points } => around(points),
        Geom::Mesh { vertices, .. } => around(vertices),
    };
    (p.pos + p.rot * c, r + p.radius)
}

/// Identifies a contact point by the subshapes and features in contact
fn point_id(c1: ColliderHandle, c2: ColliderHandle, m: &ContactManifold, i: usize) -> u64 {
    let (f1, f2) = m.points.get(i).map_or((0, 0), |p| (p.fid1.0, p.fid2.0));
    let (c1, c2) = (c1.into_raw_parts().0 as u64, c2.into_raw_parts().0 as u64);
    (c1 << 32 ^ c2).wrapping_mul(0xD6E8_FEB8_6659_FD93)
        ^ (m.subshape1 as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (m.subshape2 as u64).rotate_left(21)
        ^ (f1 as u64).rotate_left(42)
        ^ f2 as u64
}

/// The most touching points a pair's impulse is spread over for the break-off limit
pub const BREAK_POINTS: usize = 8;

/// Contact points closer than this count as touching in the contact events
const TOUCHING: f64 = 0.01;

/// The box a subshape of a collider is, with its world rotation
fn box_rotation(c: &Collider, sub: u32, sub_pose: Option<&Pose>) -> Option<Q> {
    let shape = c.shape();
    let child = match shape.as_compound() {
        Some(comp) => &*comp.shapes().get(sub as usize)?.1,
        None => shape,
    };
    (child.as_round_cuboid().is_some() || child.as_cuboid().is_some())
        .then(|| sub_pose.prepend_to(c.position()).rotation)
}

/// Grid blocks are rounded boxes (Havok's convex radius) that sit flush, so between two
/// neighbors there is a groove whose rounded edges tilt the contact normal: a grid
/// sliding over another catches there and hops (Havok's grid shape slides flat). A
/// box-box manifold whose normal is within `SEAM_COS` of a box face normal the pair
/// touched along at the last step gets that face normal.
fn seam_normal(
    c1: &Collider,
    c2: &Collider,
    m: &ContactManifold,
    n: V3,
    last: Option<V3>,
) -> (Option<V3>, Option<V3>) {
    let (Some(r1), Some(r2)) = (
        box_rotation(c1, m.subshape1, m.subshape_pos1()),
        box_rotation(c2, m.subshape2, m.subshape_pos2()),
    ) else {
        return (None, None);
    };
    // This manifold touches a face itself: it is the pair's face normal now
    let on_face = [r1, r2]
        .iter()
        .flat_map(|r| [V3::X, V3::Y, V3::Z].map(|a| *r * a))
        .find(|a| n.dot(*a).abs() > FACE_COS)
        .map(|a| a * n.dot(a).signum());
    if on_face.is_some() {
        return (None, on_face);
    }
    (last.filter(|f| n.dot(*f) > SEAM_COS), None)
}

/// The outward normal of a voxel triangle, in world space (the cell meshes wind
/// outward, see `inflate`)
fn triangle_normal(c: &Collider, tri: u32) -> Option<V3> {
    let mesh = c.shape().as_trimesh()?;
    if tri as usize >= mesh.num_triangles() {
        return None;
    }
    Some(c.position().rotation * mesh.triangle(tri).normal()?)
}

/// Voxel triangles are two-sided for contacts (bodies on thin terrain features need
/// both), but they must push a body out of the terrain, never into it: a body pushed
/// below the surface, by a tree for example, would otherwise fall through. A contact
/// whose normal would push the body to the back of the triangle gets the triangle's
/// outward normal instead.
fn outward_normal(c1: &Collider, c2: &Collider, m: &ContactManifold, n: V3) -> Option<V3> {
    // The normal points from collider 1 to collider 2 and pushes 1 against it
    let out = if let Some(t) = triangle_normal(c2, m.subshape2) {
        -t
    } else {
        triangle_normal(c1, m.subshape1)?
    };
    (n.dot(out) < 0.0).then_some(out)
}

/// A normal this close to a box axis is a face contact
const FACE_COS: f64 = 0.999;
/// A tilted normal within 60 degrees of the pair's face normal is snapped to it
const SEAM_COS: f64 = 0.5;

/// Speed below which a body falls asleep after `sleep_seconds`, HAVOK_SHIM_SLEEP_SPEED
/// (m/s at the body's farthest point, a step 10 parameter)
pub fn sleep_speed() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_SLEEP_SPEED", 0.1))
}

/// The interaction groups of a collision layer (Havok's group filter, 0..31)
fn layer_groups(layer: u32, layer_mask: u32) -> InteractionGroups {
    InteractionGroups::new(
        Group::from_bits_truncate(1 << layer),
        Group::from_bits_truncate(layer_mask),
        InteractionTestMode::And,
    )
}

/// Both thresholds: a body built unable to sleep has -1 in each, and one left there keeps
/// it awake for good
fn set_sleep_thresholds(a: &mut RigidBodyActivation, can: bool) {
    a.normalized_linear_threshold = if can { sleep_speed() } else { -1.0 };
    a.angular_threshold = if can {
        RigidBodyActivation::default_angular_threshold()
    } else {
        -1.0
    };
}

/// HAVOK_SHIM_SLEEP_SECONDS: how long a body stays slow before it sleeps
pub fn sleep_seconds() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_SLEEP_SECONDS", 1.0))
}

/// Natural frequency (Hz) of the wheel joints' locked axes, HAVOK_SHIM_WHEEL_SOFTNESS
/// (step 10). Rapier's joints correct an error within a substep, and a wheel steered
/// by 0.3 rad at once then yaws the whole vehicle around; Havok's solver corrects
/// joint errors over a few steps. With 60 Hz a steered rover turns as Havok's does
/// (ABI bench wheels).
fn wheel_softness() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_WHEEL_SOFTNESS", 60.0))
}

/// Factor on a wheel contact's combined friction, HAVOK_SHIM_WHEEL_FRICTION (step 10).
/// With 0.45 a large grid rover accelerates, turns and brakes as Havok's does in game at
/// the wheel friction settings 0.1, 0.25 and 0.5 (tests/probe rover).
fn wheel_friction() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_WHEEL_FRICTION", 0.45))
}

/// Tangential speed at a contact above which it counts as sliding (kinetic friction)
const SLIP_SPEED: f64 = 0.05;

pub(crate) fn env_param(name: &str, default: f64) -> f64 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

/// Friction factor between non-voxel bodies, HAVOK_SHIM_GRID_FRICTION (a step 10 engine
/// parameter): Havok's grids hold on a static grid ramp of 28 degrees and slide at 30
/// (the in-game ramp scenes), where the coefficient alone (0.5) gives 26.6 degrees, and
/// a small grid pushed along a static grid at 10 m/s stops after 9.8 m where 1.1 gives
/// 9.3.
fn grid_friction() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_GRID_FRICTION", 1.1))
}

/// Extra friction per m/s of sliding speed on voxels, HAVOK_SHIM_VOXEL_SPEED_FRICTION
/// (step 10). Havok's grids sliding over terrain from 10 m/s stop after 5 to 9 m where
/// the friction coefficient says 11 to 15 (the in-game slide_small and slide_large on
/// six spots), while a slow slide down a slope keeps Coulomb friction: the bumps of the
/// terrain brake a fast grid. The factor is 1 + this times the speed, at most
/// `VOXEL_FRICTION_MAX`.
fn voxel_speed_friction() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| env_param("HAVOK_SHIM_VOXEL_SPEED_FRICTION", 0.35))
}

const VOXEL_FRICTION_MAX: f64 = 3.0;

fn kinetic_factor(voxel: bool, speed: f64) -> f64 {
    if voxel {
        (1.0 + voxel_speed_friction() * speed).min(VOXEL_FRICTION_MAX)
    } else {
        grid_friction()
    }
}

/// Runs the ABI layer's contact hook from Rapier's narrow phase.
struct Hooks<'a> {
    hook: &'a dyn ContactHook,
    /// Havok applies restitution only to contacts approaching faster than this. The game
    /// sets it to float max, so two moving bodies never bounce off each other (ABI bench
    /// restitution: 0.03 to 0.09 at any restitution and speed). A body still bounces off
    /// a fixed one through Havok's continuous collision response, which the shim leaves to
    /// Rapier's restitution.
    resting_velocity: f64,
    info: &'a HashMap<ColliderHandle, ColliderInfo>,
    /// The face normal each box-box collider pair touched along most recently
    faces: std::cell::RefCell<&'a mut HashMap<(ColliderHandle, ColliderHandle), V3>>,
}

// Rapier wants hooks to be Sync; the step runs on one thread.
unsafe impl Sync for Hooks<'_> {}

impl PhysicsHooks for Hooks<'_> {
    // Havok's constraints don't keep their bodies from colliding: the game's group filter
    // does, for the parts that share a grid's system group (wheels, piston and door
    // subparts). So joints keep their contacts and this filter applies the system groups.
    fn filter_contact_pair(&self, ctx: &PairFilterContext) -> Option<SolverFlags> {
        match (self.info.get(&ctx.collider1), self.info.get(&ctx.collider2)) {
            (Some(i1), Some(i2)) if !self.hook.collides(i1.user, i2.user) => None,
            _ => Some(SolverFlags::default()),
        }
    }

    fn modify_solver_contacts(&self, ctx: &mut ContactModificationContext) {
        let (Some(i1), Some(i2)) = (self.info.get(&ctx.collider1), self.info.get(&ctx.collider2))
        else {
            return;
        };
        let (c1, c2) = (&ctx.colliders[ctx.collider1], &ctx.colliders[ctx.collider2]);
        // Havok's combination of the bodies' friction
        let combined = (c1.friction() * c2.friction()).max(0.0).sqrt();
        let mut mat = Material {
            friction: combined,
            restitution: (c1.restitution() * c2.restitution()).max(0.0).sqrt(),
            enabled: true,
            wheel: false,
            dominance: 0,
        };
        let v = |rb: Option<RigidBodyHandle>, p: V3| {
            rb.and_then(|h| ctx.bodies.get(h))
                .map_or(V3::ZERO, |b| b.velocity_at_point(p))
        };
        let (rb1, rb2) = (ctx.rigid_body1, ctx.rigid_body2);
        let (collider1, collider2) = (ctx.collider1, ctx.collider2);
        let bodies = ctx.bodies;
        let moving = |rb: Option<RigidBodyHandle>| {
            rb.and_then(|h| bodies.get(h))
                .is_some_and(|b| b.is_dynamic())
        };
        let both_moving = moving(rb1) && moving(rb2);
        let Some(m) = ctx.rigid_mut() else {
            return;
        };
        let pair = (collider1, collider2);
        let last = self.faces.borrow().get(&pair).copied();
        let (snap, face) = seam_normal(c1, c2, m.manifold, *m.normal, last);
        if let Some(n) = snap {
            *m.normal = n;
        }
        if let Some(f) = face {
            self.faces.borrow_mut().insert(pair, f);
        }
        if let Some(n) = outward_normal(c1, c2, m.manifold, *m.normal) {
            *m.normal = n;
        }
        let normal = -*m.normal;
        let manifold = m.manifold;
        let points: Vec<HookPoint> = m
            .solver_contacts
            .iter()
            .map(|c| HookPoint {
                pos: c.anchor2,
                dist: c.dist,
                sep_vel: (v(rb1, c.anchor1) - v(rb2, c.anchor2)).dot(normal),
                id: point_id(
                    collider1,
                    collider2,
                    manifold,
                    (c.contact_id[0] & !NEW_CONTACT_BIT) as usize,
                ),
            })
            .collect();
        let view = ManifoldView {
            a: i1.user,
            b: i2.user,
            key_a: i1.key(m.manifold.subshape1),
            key_b: i2.key(m.manifold.subshape2),
            normal,
            points: &points,
        };
        self.hook.manifold(&view, &mut mat);
        // Static friction at rest, Havok's kinetic friction while sliding
        let slip = m
            .solver_contacts
            .iter()
            .map(|c| {
                let rel = v(rb1, c.anchor1) - v(rb2, c.anchor2);
                (rel - normal * rel.dot(normal)).length()
            })
            .fold(0.0, f64::max);
        let voxel = c1.shape().as_trimesh().is_some() || c2.shape().as_trimesh().is_some();
        *m.friction = if mat.wheel {
            // MyWheel sets its friction on a contact point only at an impact (MyGridPhysics
            // skips contacts with the terrain slower than 0.3 m/s); Havok's rolling wheel
            // keeps the bodies' combined friction, and the shim's pair-wide properties would
            // keep the impact's
            combined * wheel_friction()
        } else if slip > SLIP_SPEED {
            mat.friction * kinetic_factor(voxel, slip)
        } else if voxel {
            mat.friction
        } else {
            mat.friction * grid_friction()
        };
        let approach = points.iter().map(|p| -p.sep_vel).fold(0.0, f64::max);
        *m.restitution = if both_moving && approach < self.resting_velocity {
            0.0
        } else {
            mat.restitution
        };
        if mat.dominance != 0 {
            *m.relative_dominance = mat.dominance;
        }
        if !mat.enabled {
            m.solver_contacts.clear();
        }
    }
}

/// A trimesh has no convex radius, so its vertices move out by the radius along their
/// normals (right-handed winding is outward). Rapier's contact skin would do this too, but
/// bodies resting on a skin keep a residual downward velocity.
fn inflate(vertices: &[V3], triangles: &[[u32; 3]], r: f64) -> Vec<V3> {
    if r <= 0.0 {
        return vertices.to_vec();
    }
    // Normals per position, so vertices duplicated across triangles move together
    let key = |v: &V3| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
    let mut normals: HashMap<[u64; 3], V3> = HashMap::new();
    for t in triangles {
        let [a, b, c] = t.map(|i| vertices[i as usize]);
        let n = (b - a).cross(c - a); // area weighted
        for v in [a, b, c] {
            *normals.entry(key(&v)).or_insert(V3::ZERO) += n;
        }
    }
    vertices
        .iter()
        .map(|v| {
            *v + normals
                .get(&key(v))
                .copied()
                .unwrap_or(V3::ZERO)
                .normalize_or_zero()
                * r
        })
        .collect()
}

pub struct RapierBackend {
    w: PhysicsWorld,
    bodies: HashMap<u64, BodyEntry>,
    joints: HashMap<u64, ImpulseJointHandle>,
    parts: HashMap<u64, ColliderHandle>,
    colliders: HashMap<ColliderHandle, ColliderInfo>,
    faces: HashMap<(ColliderHandle, ColliderHandle), V3>,
    next: u64,
    resting_velocity: f64,
}

impl RapierBackend {
    /// `gravity` is the world's global gravity; SE leaves it at zero and gives every
    /// body its own gravity action instead.
    /// `resting_velocity`: Havok's contact resting velocity (HkWorld.CInfo), see
    /// `Hooks::resting_velocity`
    pub fn new(iterations: usize, gravity: V3, resting_velocity: f64) -> Self {
        let mut w = PhysicsWorld::default();
        w.gravity = gravity;
        w.integration_parameters.num_solver_iterations = iterations;
        RapierBackend {
            w,
            resting_velocity,
            bodies: HashMap::new(),
            joints: HashMap::new(),
            parts: HashMap::new(),
            colliders: HashMap::new(),
            faces: HashMap::new(),
            next: 1,
        }
    }

    fn joint(j: &JointDesc) -> GenericJoint {
        if let JointKind::Wheel {
            travel,
            spring,
            friction,
            lock,
        } = j.kind
        {
            // The chassis is the joint's first body (see add_joint): its frame holds the axes
            let mut b = GenericJointBuilder::new(
                JointAxesMask::LIN_X
                    | JointAxesMask::LIN_Z
                    | JointAxesMask::ANG_Y
                    | JointAxesMask::ANG_Z,
            )
            .local_frame1(Pose::from_parts(j.f2.0, j.f2.1))
            .local_frame2(Pose::from_parts(j.f1.0, j.f1.1))
            .softness(SpringCoefficients::new(wheel_softness(), 1.0))
            .limits(JointAxis::LinY, [travel.0, travel.1])
            .motor_position(JointAxis::LinY, 0.0, spring.0, spring.1);
            if let Some(torque) = friction {
                b = b
                    .motor_velocity(JointAxis::AngX, 0.0, motor_gain())
                    .motor_max_force(JointAxis::AngX, torque);
            }
            if let Some(h) = lock {
                b = b.limits(JointAxis::AngX, [-h, h]);
            }
            return b.build();
        }
        if let JointKind::Ragdoll {
            twist,
            cone,
            planes,
            friction,
        } = j.kind
        {
            let mut b = GenericJointBuilder::new(JointAxesMask::LOCKED_SPHERICAL_AXES)
                .local_frame1(Pose::from_parts(j.f1.0, j.f1.1))
                .local_frame2(Pose::from_parts(j.f2.0, j.f2.1));
            if twist.0 < twist.1 {
                b = b.limits(JointAxis::AngX, [twist.0, twist.1]);
            }
            if cone > 0.0 {
                let z = (planes.0.max(-cone), planes.1.min(cone));
                b = b.limits(JointAxis::AngY, [-cone, cone]).limits(
                    JointAxis::AngZ,
                    if z.0 < z.1 { [z.0, z.1] } else { [-cone, cone] },
                );
            }
            if friction > 0.0 {
                for axis in [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ] {
                    b = b
                        .motor_velocity(axis, 0.0, motor_gain())
                        .motor_max_force(axis, friction);
                }
            }
            return b.build();
        }
        if let JointKind::Prismatic { limits } = j.kind {
            let mut b = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
                .local_frame1(Pose::from_parts(j.f1.0, j.f1.1))
                .local_frame2(Pose::from_parts(j.f2.0, j.f2.1));
            if let Some((lo, hi)) = limits {
                b = b.limits(JointAxis::LinX, [lo, hi]);
            }
            if let Some(hz) = j.softness {
                b = b.softness(SpringCoefficients::new(hz, JOINT_DAMPING_RATIO));
            }
            return b.build();
        }
        let (axes, motor, limit) = match j.kind {
            JointKind::Fixed => (JointAxesMask::LOCKED_FIXED_AXES, None, None),
            JointKind::Hinge {
                motor,
                friction,
                limit,
            } => (
                JointAxesMask::LOCKED_REVOLUTE_AXES,
                motor.or(friction.map(|f| (0.0, f))),
                limit,
            ),
            JointKind::Wheel { .. } | JointKind::Prismatic { .. } | JointKind::Ragdoll { .. } => {
                unreachable!()
            }
        };
        let (f1, f2) = if j.kind.b_first() {
            (j.f2, j.f1)
        } else {
            (j.f1, j.f2)
        };
        let mut b = GenericJointBuilder::new(axes)
            .local_frame1(Pose::from_parts(f1.0, f1.1))
            .local_frame2(Pose::from_parts(f2.0, f2.1));
        if let Some((velocity, max_torque)) = motor {
            b = b
                .motor_velocity(JointAxis::AngX, velocity, motor_gain())
                .motor_max_force(JointAxis::AngX, max_torque);
        }
        if let Some(h) = limit {
            b = b.limits(JointAxis::AngX, [-h, h]);
        }
        if let Some(hz) = j.softness {
            b = b.softness(SpringCoefficients::new(hz, JOINT_DAMPING_RATIO));
        }
        b.build()
    }

    fn collider(p: &Prim) -> Option<ColliderBuilder> {
        let r = p.radius;
        let b = match &p.geom {
            Geom::Box { half } if r > 0.0 => {
                ColliderBuilder::round_cuboid(half.x, half.y, half.z, r)
            }
            Geom::Box { half } => ColliderBuilder::cuboid(half.x, half.y, half.z),
            Geom::Sphere { radius } => ColliderBuilder::ball(radius + r),
            Geom::Capsule { a, b, radius } => {
                ColliderBuilder::capsule_from_endpoints(*a, *b, radius + r)
            }
            Geom::Cylinder { a, b, radius } => {
                let axis = *b - *a;
                let half = axis.length() / 2.0;
                let rot = Q::from_rotation_arc(V3::Y, axis.normalize_or(V3::Y));
                return Some(ColliderBuilder::cylinder(half, radius + r).position(
                    Pose::from_parts(p.pos + p.rot * ((*a + *b) / 2.0), p.rot * rot),
                ));
            }
            Geom::Convex { points } if r > 0.0 => ColliderBuilder::round_convex_hull(points, r)?,
            Geom::Convex { points } => ColliderBuilder::convex_hull(points)?,
            // Voxel meshes are open surfaces, and without the internal edge fix bodies
            // catch on the triangle edges.
            Geom::Mesh {
                vertices,
                triangles,
            } => ColliderBuilder::trimesh_with_flags(
                inflate(vertices, triangles, r),
                triangles.clone(),
                TriMeshFlags::FIX_INTERNAL_EDGES_TWO_SIDED,
            )
            .ok()?,
        };
        Some(b.position(Pose::from_parts(p.pos, p.rot)))
    }
}

impl Backend for RapierBackend {
    fn add_body(&mut self, d: &BodyDesc) -> u64 {
        let builder = match d.motion {
            Motion::Dynamic => RigidBodyBuilder::dynamic(),
            Motion::Character => RigidBodyBuilder::dynamic()
                .lock_rotations()
                .can_sleep(false),
            Motion::Keyframed => RigidBodyBuilder::kinematic_position_based(),
            Motion::Fixed => RigidBodyBuilder::fixed(),
        };
        let mut builder = builder
            .pose(Pose::from_parts(d.pos, d.rot))
            .linvel(d.lin_vel)
            .angvel(d.ang_vel)
            .linear_damping(d.linear_damping)
            .angular_damping(d.angular_damping)
            .ccd_enabled(d.ccd && d.motion == Motion::Dynamic)
            .can_sleep(d.can_sleep && d.motion != Motion::Character);
        if matches!(d.motion, Motion::Dynamic | Motion::Character) && d.mass > 0.0 {
            let inertia = d.inertia.max(V3::splat(1e-6));
            builder =
                builder.additional_mass_properties(MassProperties::new(d.com, d.mass, inertia));
        }
        let handle = self.w.bodies.insert(builder);
        if let Some(b) = self.w.bodies.get_mut(handle) {
            let a = b.activation_mut();
            set_sleep_thresholds(a, d.can_sleep && d.motion != Motion::Character);
            a.time_until_sleep = sleep_seconds();
        }
        let groups = layer_groups(d.layer, d.layer_mask);
        // Convex pieces go into one compound collider (its own BVH, like Havok's grid
        // shape): a collider per block piece costs 3 to 30 times the step time.
        let mut parts = vec![];
        let mut part_keys = vec![];
        let mut singles = vec![];
        let mut sensors = vec![];
        for p in &d.prims {
            if let Some(c) = Self::collider(p) {
                match p.geom {
                    _ if p.sensor != 0 => sensors.push((c, p.key, p.sensor)),
                    Geom::Mesh { .. } => singles.push((c, vec![p.key])),
                    _ => {
                        parts.push((c.position, c.shape));
                        part_keys.push(p.key);
                    }
                }
            }
        }
        if parts.len() == 1 {
            let (pos, shape) = parts.pop().unwrap();
            singles.push((ColliderBuilder::new(shape).position(pos), part_keys));
        } else if !parts.is_empty() {
            singles.push((ColliderBuilder::compound(parts), part_keys));
        }
        for (c, keys) in singles {
            let c = c
                .density(0.0)
                .friction(d.friction)
                .restitution(d.restitution)
                .collision_groups(groups)
                .active_hooks(
                    ActiveHooks::MODIFY_SOLVER_CONTACTS | ActiveHooks::FILTER_CONTACT_PAIRS,
                );
            let h = self
                .w
                .colliders
                .insert_with_parent(c, handle, &mut self.w.bodies);
            self.colliders.insert(
                h,
                ColliderInfo {
                    user: d.user,
                    keys,
                    phantom: 0,
                },
            );
        }
        for (c, key, phantom) in sensors {
            let c = c.density(0.0).sensor(true).collision_groups(groups);
            let h = self
                .w
                .colliders
                .insert_with_parent(c, handle, &mut self.w.bodies);
            self.colliders.insert(
                h,
                ColliderInfo {
                    user: d.user,
                    keys: vec![key],
                    phantom,
                },
            );
        }
        let id = self.next;
        self.next += 1;
        self.bodies.insert(
            id,
            BodyEntry {
                handle,
                groups,
                friction: d.friction,
                restitution: d.restitution,
                user: d.user,
            },
        );
        id
    }

    fn remove_body(&mut self, id: u64) {
        if let Some(e) = self.bodies.remove(&id) {
            let w = &mut self.w;
            if let Some(b) = w.bodies.get(e.handle) {
                for c in b.colliders() {
                    self.colliders.remove(c);
                }
                let known = &self.colliders;
                self.faces
                    .retain(|(a, b), _| known.contains_key(a) && known.contains_key(b));
            }
            w.bodies.remove(
                e.handle,
                &mut w.islands,
                &mut w.colliders,
                &mut w.impulse_joints,
                &mut w.multibody_joints,
                &mut w.soft_bodies,
                true,
            );
        }
    }

    fn set_pose(&mut self, id: u64, pos: V3, rot: Q) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            if b.is_kinematic() {
                b.set_next_kinematic_position(Pose::from_parts(pos, rot));
            }
            let wake = b.is_sleeping();
            b.set_position(Pose::from_parts(pos, rot), wake);
        }
    }

    fn set_material(&mut self, id: u64, friction: f64, restitution: f64) {
        let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get(e.handle))
        else {
            return;
        };
        for h in b.colliders().to_vec() {
            if let Some(c) = self.w.colliders.get_mut(h) {
                c.set_friction(friction);
                c.set_restitution(restitution);
            }
        }
    }

    fn set_layer(&mut self, id: u64, layer: u32, layer_mask: u32) {
        let groups = layer_groups(layer, layer_mask);
        let Some(e) = self.bodies.get_mut(&id) else {
            return;
        };
        e.groups = groups;
        let Some(b) = self.w.bodies.get(e.handle) else {
            return;
        };
        for h in b.colliders().to_vec() {
            if let Some(c) = self.w.colliders.get_mut(h) {
                c.set_collision_groups(groups);
            }
        }
    }

    fn set_damping(&mut self, id: u64, lin: f64, ang: f64) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            b.set_linear_damping(lin);
            b.set_angular_damping(ang);
        }
    }

    fn set_velocity(&mut self, id: u64, lin: V3, ang: V3) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            let wake = b.is_sleeping();
            b.set_linvel(lin, wake);
            b.set_angvel(ang, wake);
        }
    }

    fn apply_impulse(&mut self, id: u64, impulse: V3, point: Option<V3>) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            let wake = b.is_sleeping();
            match point {
                Some(p) => b.apply_impulse_at_point(impulse, p, wake),
                None => b.apply_impulse(impulse, wake),
            }
        }
    }

    fn apply_angular_impulse(&mut self, id: u64, impulse: V3) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            let wake = b.is_sleeping();
            b.apply_torque_impulse(impulse, wake);
        }
    }

    fn add_force(&mut self, id: u64, force: V3) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            // Gravity mustn't keep a resting body awake
            b.add_force(force, false);
        }
    }

    fn add_joint(&mut self, a: u64, b: u64, j: &JointDesc) -> Option<u64> {
        let (mut a, mut b) = (self.bodies.get(&a)?.handle, self.bodies.get(&b)?.handle);
        if j.kind.b_first() {
            std::mem::swap(&mut a, &mut b);
        }
        let h = self.w.impulse_joints.insert(a, b, Self::joint(j), true);
        let id = self.next;
        self.next += 1;
        self.joints.insert(id, h);
        Some(id)
    }

    fn update_joint(&mut self, id: u64, j: &JointDesc) {
        if let Some(joint) = self
            .joints
            .get(&id)
            .and_then(|h| self.w.impulse_joints.get_mut(*h, false))
        {
            joint.data = Self::joint(j);
        }
    }

    fn joint_impulse(&self, id: u64) -> Option<(V3, V3)> {
        let j = self.w.impulse_joints.get(*self.joints.get(&id)?)?;
        let b1 = self.w.bodies.get(j.body1())?;
        let frame = b1.position() * j.data.local_frame1;
        // Over all the step's substeps (vendored Rapier: step_impulses)
        let local = V3::new(j.step_impulses[0], j.step_impulses[1], j.step_impulses[2]);
        Some((frame.rotation * local, frame.translation))
    }

    fn remove_joint(&mut self, id: u64) {
        if let Some(h) = self.joints.remove(&id) {
            self.w.impulse_joints.remove(h, true);
        }
    }

    fn step(&mut self, dt: f64, hook: &dyn ContactHook) {
        self.w.integration_parameters.dt = dt;
        let hooks = Hooks {
            hook,
            resting_velocity: self.resting_velocity,
            info: &self.colliders,
            faces: std::cell::RefCell::new(&mut self.faces),
        };
        self.w.step_with_events(&hooks, &());
        for (_, b) in self.w.bodies.iter_mut() {
            b.reset_forces(false);
        }
    }

    fn contacts(&self, want: &dyn Fn(u64, u64) -> bool, out: &mut Vec<PairContacts>) {
        // A body pair can touch through several collider pairs (voxel cells), so the pairs
        // are merged per body pair, keeping the first collider pair's order.
        struct Merged {
            pc: PairContacts,
            total: f64,
        }
        let mut merged: HashMap<(u64, u64), Merged> = HashMap::new();
        for pair in self.w.narrow_phase.contact_pairs() {
            let (Some(i1), Some(i2)) = (
                self.colliders.get(&pair.collider1),
                self.colliders.get(&pair.collider2),
            ) else {
                continue;
            };
            if !pair.has_any_active_contact() || !want(i1.user, i2.user) {
                continue;
            }
            let k = (i1.user.min(i2.user), i1.user.max(i2.user));
            let e = merged.entry(k).or_insert_with(|| Merged {
                pc: PairContacts {
                    a: i1.user,
                    b: i2.user,
                    key_a: crate::shapes::NO_KEY,
                    key_b: crate::shapes::NO_KEY,
                    normal: V3::ZERO,
                    points: vec![],
                    impulse: 0.0,
                },
                total: 0.0,
            });
            let flip = e.pc.a != i1.user;
            let co2 = &self.w.colliders[pair.collider2];
            for m in pair.manifolds() {
                let pos2 = m.subshape_pos2().prepend_to(co2.position());
                for (i, p) in m.points.iter().enumerate() {
                    if p.dist > TOUCHING {
                        continue;
                    }
                    if e.pc.points.is_empty() {
                        let (ka, kb) = (i1.key(m.subshape1), i2.key(m.subshape2));
                        (e.pc.key_a, e.pc.key_b) = if flip { (kb, ka) } else { (ka, kb) };
                        e.pc.normal = if flip { m.data.normal } else { -m.data.normal };
                    }
                    let id = point_id(pair.collider1, pair.collider2, m, i);
                    e.pc.points.push((pos2 * p.local_p2, p.dist, id));
                }
            }
            e.total += pair
                .solver_manifolds()
                .iter()
                .flat_map(|m| &m.points)
                .map(|p| p.data.impulse)
                .sum::<f64>();
        }
        for (_, mut e) in merged {
            // Rapier's solver works on a few merged points where Havok has a manifold for
            // every pair of child shapes, so per-point impulses don't compare. Spread the
            // solver's impulse over the touching points, but over 8 at most: with that,
            // Havok's break-off limit (2 m/s times the grid's mass per point) triggers in
            // the in-game drops where the real Havok's does (tests/probe crash_large, and
            // not drop_large, slide_large, crash_small, throw_small).
            e.pc.impulse = e.total / e.pc.points.len().clamp(1, BREAK_POINTS) as f64;
            // A pair whose contacts the game disabled has no solver contacts but stays
            // touching
            out.push(e.pc);
        }
    }

    fn state(&self, id: u64) -> BodyState {
        match self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get(e.handle))
        {
            Some(b) => BodyState {
                pos: b.translation(),
                rot: *b.rotation(),
                lin_vel: b.linvel(),
                ang_vel: b.angvel(),
            },
            None => BodyState::default(),
        }
    }

    fn sleeping(&self, id: u64) -> bool {
        self.bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get(e.handle))
            .is_some_and(|b| b.is_sleeping())
    }

    fn sleep_timer(&self, id: u64) -> f64 {
        self.bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get(e.handle))
            .map_or(0.0, |b| b.activation().time_since_can_sleep)
    }

    fn sleep_debug(&self, id: u64) -> String {
        let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get(e.handle))
        else {
            return String::new();
        };
        let a = b.activation();
        let (mut pairs, mut points, mut depth, mut impulse) = (0, 0, 0.0f64, 0.0f64);
        let mut others = vec![];
        for &c in b.colliders() {
            for pair in self.w.narrow_phase.contact_pairs_with(c) {
                if !pair.has_any_active_contact() {
                    continue;
                }
                pairs += 1;
                let other = if pair.collider1 == c {
                    pair.collider2
                } else {
                    pair.collider1
                };
                if let Some(o) = self.w.colliders.get(other).and_then(|o| o.parent()) {
                    if let Some(ob) = self.w.bodies.get(o) {
                        let kind = if ob.is_fixed() {
                            "fixed"
                        } else if ob.is_sleeping() {
                            "asleep"
                        } else {
                            "awake"
                        };
                        if others.len() < 4 && !others.contains(&kind) {
                            others.push(kind);
                        }
                    }
                }
                for m in pair.manifolds() {
                    for pt in &m.points {
                        points += 1;
                        depth = depth.max(-pt.dist);
                        impulse += pt.data.impulse;
                    }
                }
            }
        }
        format!(
            "v {:.4} w {:.4} vdir {:.2?} mass {:.0} timer {:.2}/{:.2} threshold {:.3} colliders {} pairs {pairs} points {points} depth {depth:.4} impulse {impulse:.1} with {others:?}",
            b.linvel().length(),
            b.angvel().length(),
            b.linvel().normalize_or_zero(),
            b.mass(),
            a.time_since_can_sleep,
            a.time_until_sleep,
            a.normalized_linear_threshold,
            b.colliders().len(),
        )
    }

    fn set_sleeping(&mut self, id: u64, sleep: bool) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            if sleep {
                b.sleep();
            } else if b.is_sleeping() {
                b.wake_up(true);
            }
        }
    }

    fn set_ccd(&mut self, id: u64, on: bool) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            b.enable_ccd(on && b.is_dynamic());
        }
    }

    fn set_can_sleep(&mut self, id: u64, can: bool) {
        if let Some(b) = self
            .bodies
            .get(&id)
            .and_then(|e| self.w.bodies.get_mut(e.handle))
        {
            set_sleep_thresholds(b.activation_mut(), can);
            if !can {
                b.wake_up(true);
            }
        }
    }

    fn sweep(&self, id: u64, dir: V3, dist: f64) -> Option<(u64, V3, V3, f64)> {
        let e = self.bodies.get(&id)?;
        let b = self.w.bodies.get(e.handle)?;
        let c = self.w.colliders.get(*b.colliders().first()?)?;
        let filter = QueryFilter::default()
            .exclude_rigid_body(e.handle)
            .exclude_sensors()
            .groups(e.groups);
        let options = ShapeCastOptions {
            max_time_of_impact: dist,
            stop_at_penetration: true,
            compute_impact_geometry_on_penetration: true,
            ..Default::default()
        };
        let (h, hit) = self
            .w
            .cast_shape(c.position(), dir, c.shape(), options, filter)?;
        let user = self.colliders.get(&h)?.user;
        Some((user, hit.witness1, hit.normal1, hit.time_of_impact))
    }

    fn inside_voxel(&self, id: u64, out: V3) -> Option<u64> {
        let e = self.bodies.get(&id)?;
        let b = self.w.bodies.get(e.handle)?;
        let only_voxels = |_: ColliderHandle, c: &Collider| c.shape().as_trimesh().is_some();
        let filter = QueryFilter::default()
            .exclude_rigid_body(e.handle)
            .predicate(&only_voxels);
        let ray = Ray::new(b.center_of_mass(), out);
        let (h, hit) = self
            .w
            .cast_ray_and_get_normal(&ray, 10_000.0, false, filter)?;
        let c = self.w.colliders.get(h)?;
        let tri = match hit.feature {
            FeatureId::Face(f) => f % c.shape().as_trimesh()?.num_triangles() as u32,
            _ => return None,
        };
        let n = triangle_normal(c, tri)?;
        (n.dot(out) > 0.0).then(|| self.colliders.get(&h).map(|i| i.user))?
    }

    fn cast_ray(&self, from: V3, to: V3, all: bool, keep: &dyn Fn(u64) -> bool) -> Vec<RayHit> {
        let ray = Ray::new(from, to - from);
        let wanted =
            |h: ColliderHandle, _: &Collider| self.colliders.get(&h).is_some_and(|i| keep(i.user));
        let filter = QueryFilter::default().exclude_sensors().predicate(&wanted);
        let hit = |h: ColliderHandle, i: RayIntersection| {
            let info = self.colliders.get(&h)?;
            let c = self.w.colliders.get(h)?;
            Some(RayHit {
                user: info.user,
                key: info.key(ray_child(c, &ray, i.time_of_impact)),
                pos: ray.point_at(i.time_of_impact),
                normal: i.normal,
                fraction: i.time_of_impact,
            })
        };
        if !all {
            return self
                .w
                .cast_ray_and_get_normal(&ray, 1.0, true, filter)
                .and_then(|(h, i)| hit(h, i))
                .into_iter()
                .collect();
        }
        let mut hits: Vec<RayHit> = self
            .w
            .intersect_ray(ray, 1.0, true, filter)
            .filter_map(|(h, _, i)| hit(h, i))
            .collect();
        hits.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
        hits
    }

    fn aabb(&self, id: u64) -> Option<(V3, V3)> {
        let b = self.w.bodies.get(self.bodies.get(&id)?.handle)?;
        let mut out: Option<(V3, V3)> = None;
        for c in b.colliders() {
            let a = self.w.colliders.get(*c)?.compute_aabb();
            let (lo, hi) = (V3::from(a.mins), V3::from(a.maxs));
            out = Some(match out {
                Some((l, h)) => (l.min(lo), h.max(hi)),
                None => (lo, hi),
            });
        }
        out
    }

    fn add_part(&mut self, id: u64, prim: &Prim) -> Option<u64> {
        let e = self.bodies.get(&id)?;
        let c = Self::collider(prim)?
            .density(0.0)
            .friction(e.friction)
            .restitution(e.restitution)
            .collision_groups(e.groups)
            .active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS | ActiveHooks::FILTER_CONTACT_PAIRS);
        let user = e.user;
        let h = self
            .w
            .colliders
            .insert_with_parent(c, e.handle, &mut self.w.bodies);
        self.colliders.insert(
            h,
            ColliderInfo {
                user,
                keys: vec![prim.key],
                phantom: 0,
            },
        );
        let part = self.next;
        self.next += 1;
        self.parts.insert(part, h);
        Some(part)
    }

    fn overlaps(&self, out: &mut Vec<(u64, u64, u64, u32)>) {
        let from = out.len();
        for (h, info) in &self.colliders {
            if info.phantom == 0 {
                continue;
            }
            let Some(sensor) = self.w.colliders.get(*h) else {
                continue;
            };
            for (c1, c2, touching) in self.w.narrow_phase.intersection_pairs_with(*h) {
                let other = if c1 == *h { c2 } else { c1 };
                let (Some(o), Some(oc), true) = (
                    self.colliders.get(&other),
                    self.w.colliders.get(other),
                    touching,
                ) else {
                    continue;
                };
                if o.user == info.user {
                    continue;
                }
                let Some(compound) = oc.shape().as_compound() else {
                    out.push((info.phantom, info.user, o.user, o.key(0)));
                    continue;
                };
                // Havok reports each child of a container on its own
                let rel = oc.position().inv_mul(sensor.position());
                let aabb = sensor.shape().compute_aabb(&rel);
                for i in compound.bvh().intersect_aabb(&aabb) {
                    let (cp, cs) = &compound.shapes()[i as usize];
                    let hit = rapier3d_f64::parry::query::intersection_test(
                        &rel,
                        sensor.shape(),
                        cp,
                        &**cs,
                    )
                    .is_ok_and(|h| h.intersecting);
                    if hit {
                        out.push((info.phantom, info.user, o.user, o.key(i)));
                    }
                }
            }
        }
        out[from..].sort_unstable();
        out.dedup();
    }

    fn overlap(
        &self,
        prims: &[Prim],
        pos: V3,
        rot: Q,
        keep: &dyn Fn(u64) -> bool,
    ) -> Vec<(u64, u32)> {
        let Some((local, shape)) = query_shape(prims) else {
            return vec![];
        };
        let qpos = Pose::from_parts(pos, rot) * local;
        let wanted =
            |h: ColliderHandle, _: &Collider| self.colliders.get(&h).is_some_and(|i| keep(i.user));
        let filter = QueryFilter::default().exclude_sensors().predicate(&wanted);
        let mut out = vec![];
        for (h, c) in self.w.intersect_shape(qpos, &*shape, filter) {
            let Some(info) = self.colliders.get(&h) else {
                continue;
            };
            let Some(compound) = c.shape().as_compound() else {
                out.push((info.user, info.key(0)));
                continue;
            };
            // The children of a grid's compound the shape overlaps
            let rel = c.position().inv_mul(&qpos);
            let aabb = shape.compute_aabb(&rel);
            for i in compound.bvh().intersect_aabb(&aabb) {
                let (cp, cs) = &compound.shapes()[i as usize];
                let hit = rapier3d_f64::parry::query::intersection_test(&rel, &*shape, cp, &**cs)
                    .is_ok_and(|h| h.intersecting);
                if hit {
                    out.push((info.user, info.key(i)));
                }
            }
        }
        out.sort_by_key(|x| x.0);
        out.dedup();
        out
    }

    fn cast_shape(
        &self,
        prims: &[Prim],
        pos: V3,
        rot: Q,
        to: V3,
        all: bool,
        keep: &dyn Fn(u64) -> bool,
    ) -> Vec<RayHit> {
        let Some((local, shape)) = query_shape(prims) else {
            return vec![];
        };
        let start = Pose::from_parts(pos, rot) * local;
        let vel = to - pos;
        let end = Pose::from_parts(start.translation + vel, start.rotation);
        let swept = shape.compute_aabb(&start).merged(&shape.compute_aabb(&end));
        let wanted =
            |h: ColliderHandle, _: &Collider| self.colliders.get(&h).is_some_and(|i| keep(i.user));
        let filter = QueryFilter::default().exclude_sensors().predicate(&wanted);
        // A cast starting in a body and moving out of it hits nothing, as Havok's does
        let opts = ShapeCastOptions {
            max_time_of_impact: 1.0,
            target_distance: 0.0,
            stop_at_penetration: false,
            compute_impact_geometry_on_penetration: true,
        };
        // The first hit of the cast on one shape placed at `at`
        let cast = |at: &Pose, s: &dyn Shape| {
            rapier3d_f64::parry::query::cast_shapes(&start, vel, &*shape, at, V3::ZERO, s, opts)
                .ok()
                .flatten()
                .map(|h| (h.time_of_impact, *at * h.witness2, at.rotation * h.normal2))
        };
        // Havok reports a hit for each child of a container the cast passes through
        let mut hits = vec![];
        for (h, c) in self.w.intersect_aabb_conservative(swept, filter) {
            let Some(info) = self.colliders.get(&h) else {
                continue;
            };
            let found: Vec<(u32, (f64, V3, V3))> = match c.shape().as_compound() {
                None => cast(c.position(), c.shape())
                    .map(|x| (0, x))
                    .into_iter()
                    .collect(),
                Some(compound) => {
                    let local_swept = swept.transform_by(&c.position().inverse());
                    compound
                        .bvh()
                        .intersect_aabb(&local_swept)
                        .filter_map(|i| {
                            let (cp, cs) = &compound.shapes()[i as usize];
                            cast(&(*c.position() * *cp), &**cs).map(|x| (i, x))
                        })
                        .collect()
                }
            };
            hits.extend(found.into_iter().map(|(i, (toi, pos, normal))| RayHit {
                user: info.user,
                key: info.key(i),
                pos,
                normal,
                fraction: toi,
            }));
        }
        hits.sort_by(|a, b| a.fraction.total_cmp(&b.fraction));
        if !all {
            hits.truncate(1);
        }
        hits
    }

    fn remove_part(&mut self, part: u64) {
        if let Some(h) = self.parts.remove(&part) {
            self.colliders.remove(&h);
            self.faces.retain(|(a, b), _| *a != h && *b != h);
            let w = &mut self.w;
            w.colliders
                .remove(h, &mut w.islands, &mut w.bodies, &mut w.soft_bodies, true);
        }
    }
}
