//! Keen's HkCharacterRigidBody: the player's character, a dynamic body that the solver
//! never rotates, driven by Havok's character state machine (on ground, jumping, in
//! air, climbing; 5 is Keen's flying state for the jetpack).
//!
//! The game sets the input every frame (MyCharacter.UpdateMovement) and calls
//! StepSimulation and UpdateVelocity; with the jetpack on it only calls UpdateSupport and
//! sets the velocity itself. The numbers below are what the real Havok does in the
//! `native/abi-bench` scene `character`: the walking velocity reaches its target within
//! a few steps and stops at once, a jump gives the vertical speed below, and in the air
//! only gravity changes the velocity.

use crate::abi::*;
use crate::backend::V3;
use crate::contacts::{touching, velocity_of};
use crate::shapes::{q, to_v3, v3, Shape};
use crate::world::{
    body, cinfo, new_body, Body, HkRigidBodyCinfo_Create, HkRigidBodyCinfo_GetShape,
    HkRigidBody_GetLinearVelocity, HkRigidBody_GetPosition, HkRigidBody_SetLinearVelocity,
    HkRigidBody_SetWorldMatrix, World, MT_CHARACTER,
};
use std::ffi::c_void;

// HkCharacterStateType, plus Keen's flying state
const ON_GROUND: i32 = 0;
const JUMPING: i32 = 1;
const IN_AIR: i32 = 2;
const FLYING: i32 = 5;

/// Velocity change per step on the ground, at most (Havok: 3.33 m/s per 1/60 s)
const MAX_ACCELERATION: f64 = 200.0;
/// Havok's jump speed over sqrt(2 g h) for the astronaut
const JUMP_FACTOR: f64 = 1.3435;

pub struct Character {
    body: *mut c_void,
    state: i32,
    supported: bool,
    support_normal: V3,
    ground_velocity: V3,
    support_distance: f64,
    max_slope_cos: f64,
    up: V3,
    /// Velocity computed by StepSimulation, applied by UpdateVelocity
    velocity: V3,
    support_bodies: Vec<*mut c_void>,
    support_version: i32,
}

unsafe fn ch<'a>(c: *mut c_void) -> &'a mut Character {
    &mut *(c as *mut Character)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBodyCinfo_Create() -> *mut c_void {
    HkRigidBodyCinfo_Create()
}

crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetShape, *mut c_void, |b, v| b
    .shape =
    v as *mut Shape);
crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetMass, f32, |b, v| b.mass =
    v as f64);
crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetFriction, f32, |b, v| b
    .friction =
    v as f64);
crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetPosition, Vector3, |b, v| b
    .pos =
    v3(v));
crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetRotation, Quaternion, |b, v| {
    b.rot = q(v)
});
crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetMaxSlope, f32, |b, v| b
    .char_max_slope =
    v);
crate::cinfo_setter!(HkCharacterRigidBodyCinfo_SetUp, Vector3, |b, v| b.char_up =
    v3(v));
crate::cinfo_setter!(
    HkCharacterRigidBodyCinfo_SetCollisionFilterInfo,
    i32,
    |b, v| b.filter_info = v as u32
);

#[no_mangle]
pub extern "C" fn HkCharacterRigidBodyCinfo_GetShape(p: *mut c_void) -> *mut c_void {
    HkRigidBodyCinfo_GetShape(p)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_Create(c: *mut c_void, max_speed: f32) -> *mut c_void {
    let info = unsafe { cinfo(c) };
    let (slope, up) = (info.char_max_slope, info.char_up);
    let b = new_body(info);
    // Havok's character body doesn't bounce, and its speed limit is the one given here
    // (the game sets the construction info's limit to a million)
    unsafe {
        let b = body(b);
        (b.motion_type, b.restitution) = (MT_CHARACTER, 0.0);
        b.max_linear_velocity = max_speed;
    }
    Box::into_raw(Box::new(Character {
        body: b,
        state: IN_AIR,
        supported: false,
        support_normal: V3::ZERO,
        ground_velocity: V3::ZERO,
        support_distance: 0.1,
        max_slope_cos: (slope as f64).cos(),
        up: up.normalize_or(V3::Y),
        velocity: V3::ZERO,
        support_bodies: vec![],
        support_version: 0,
    })) as *mut c_void
}

/// Finds the ground: contacts of the last step whose normal is within the maximum slope
/// of up and that are no farther than the support distance.
fn update_support(c: &mut Character) {
    let b = unsafe { &*(c.body as *const Body) };
    let (mut normal, mut ground, mut count) = (V3::ZERO, V3::ZERO, 0);
    let mut bodies = vec![];
    if !b.world.is_null() {
        let w = unsafe { &*(b.world as *const World) };
        for (other, n, points) in touching(&w.contacts, c.body as *mut Body) {
            if n.dot(c.up) < c.max_slope_cos {
                continue;
            }
            let o = unsafe { &*other };
            let before = count;
            for (p, _) in points.iter().filter(|p| p.1 <= c.support_distance) {
                normal += n;
                ground += velocity_of(o, *p);
                count += 1;
            }
            if count > before {
                bodies.push(other as *mut c_void);
            }
        }
    }
    // No contact under the character: Havok still counts ground within the support
    // distance (walking over an edge or a bump)
    if count == 0 && c.support_distance > 0.0 && !b.world.is_null() {
        let w = unsafe { &*(b.world as *const World) };
        if let Some((other, p, n, _)) = b
            .backend_id
            .and_then(|id| w.backend.sweep(id, -c.up, c.support_distance))
        {
            if n.dot(c.up) >= c.max_slope_cos {
                normal = n;
                ground = velocity_of(unsafe { &*(other as *const Body) }, p);
                count = 1;
                bodies.push(other as *mut c_void);
            }
        }
    }
    c.supported = count > 0;
    c.support_normal = normal.normalize_or_zero();
    c.ground_velocity = if count > 0 {
        ground / count as f64
    } else {
        V3::ZERO
    };
    if bodies != c.support_bodies {
        c.support_bodies = bodies;
        c.support_version += 1;
    }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_UpdateSupport(c: *mut c_void, _dt: f32) {
    update_support(unsafe { ch(c) });
}

#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_StepSimulation(
    c: *mut c_void,
    dt: f32,
    jump: u8,
    _want_jump: u8,
    _at_ladder: u8,
    pos_x: f32,
    pos_y: f32,
    speed: f32,
    _elevate: f32,
    up: Vector3,
    forward: Vector3,
    _elevate_vector: Vector3,
    _elevate_up: Vector3,
    gravity: Vector3,
    jump_height: f32,
    angular_velocity: *mut c_void,
) {
    let c = unsafe { ch(c) };
    let dt = dt as f64;
    let (up, forward, g) = (v3(up).normalize_or(c.up), v3(forward), v3(gravity));
    c.up = up;
    update_support(c);
    let current = unsafe { body(c.body).lin_vel };
    c.state = match c.state {
        ON_GROUND if flag(jump) => JUMPING,
        ON_GROUND if !c.supported => IN_AIR,
        JUMPING => IN_AIR,
        IN_AIR | FLYING if c.supported && (current - c.ground_velocity).dot(up) <= 0.1 => ON_GROUND,
        s => s,
    };
    c.velocity = match c.state {
        ON_GROUND => {
            let n = c.support_normal.normalize_or(up);
            let right = forward.cross(up);
            let mut wish = -(forward * pos_y as f64 + right * pos_x as f64);
            if wish.length() > 1.0 {
                wish = wish.normalize();
            }
            let wish = wish * speed as f64;
            // Along the ground at full speed, as Havok does on slopes and edges
            let along = (wish - n * wish.dot(n)).normalize_or_zero() * wish.length();
            let target = c.ground_velocity + along;
            let rel = current - c.ground_velocity;
            let tangent = rel - n * rel.dot(n);
            let step = (target - c.ground_velocity) - tangent;
            let max = MAX_ACCELERATION * dt;
            let step = if step.length() > max {
                step.normalize() * max
            } else {
                step
            };
            // Keep moving into the ground, never away from it, and press with gravity
            c.ground_velocity + tangent + step + n * rel.dot(n).min(0.0) + g * dt
        }
        JUMPING => {
            let v_up = JUMP_FACTOR * (2.0 * g.length() * jump_height as f64).sqrt();
            current - up * current.dot(up) + up * v_up
        }
        _ => current + g * dt,
    };
    out(angular_velocity, Vector3::default());
}

/// Applies the velocity StepSimulation computed and turns the body to the orientation the
/// game wants (the solver doesn't rotate characters).
#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_UpdateVelocity(
    c: *mut c_void,
    _dt: f32,
    _supported: u8,
    _angular_velocity: Vector3,
    orientation: Quaternion,
) {
    let c = unsafe { ch(c) };
    let b = unsafe { body(c.body) };
    let mut m = Matrix::default();
    let r = rapier3d_f64::glamx::DMat3::from_quat(q(orientation).normalize());
    for i in 0..3 {
        let row = r.col(i);
        m.m[i * 4] = row.x as f32;
        m.m[i * 4 + 1] = row.y as f32;
        m.m[i * 4 + 2] = row.z as f32;
    }
    let p = b.pos;
    m.m[12] = p.x as f32;
    m.m[13] = p.y as f32;
    m.m[14] = p.z as f32;
    HkRigidBody_SetWorldMatrix(c.body, m);
    HkRigidBody_SetLinearVelocity(c.body, to_v3(c.velocity));
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetState(c: *mut c_void) -> i32 {
    unsafe { ch(c).state }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetState(c: *mut c_void, v: i32) {
    unsafe { ch(c).state = v }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetWalkingState(
    c: *mut c_void,
    _shape: *mut c_void,
    _jump_height: f32,
    _gain: f32,
    max_speed: f32,
) {
    let c = unsafe { ch(c) };
    unsafe { body(c.body).max_linear_velocity = max_speed };
    if c.state == FLYING {
        c.state = IN_AIR;
    }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetFlyingState(
    c: *mut c_void,
    _shape: *mut c_void,
    max_speed: f32,
    _max_acceleration: f32,
) {
    let c = unsafe { ch(c) };
    c.state = FLYING;
    unsafe { body(c.body).max_linear_velocity = max_speed };
}

/// Crouching swaps the body's shape
#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetShapeForCrouch(c: *mut c_void, shape: *mut c_void) {
    crate::world::HkRigidBody_SetShape(unsafe { ch(c).body }, shape);
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetDefaultShape(c: *mut c_void, shape: *mut c_void) {
    crate::world::HkRigidBody_SetShape(unsafe { ch(c).body }, shape);
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetSupportDistance(c: *mut c_void, d: f32) {
    unsafe { ch(c).support_distance = d as f64 }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetMaxSlope(c: *mut c_void, v: f32) {
    unsafe { ch(c).max_slope_cos = (v as f64).cos() }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetMaxSlope(c: *mut c_void) -> f32 {
    unsafe { ch(c).max_slope_cos.acos() as f32 }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_IsSupported(c: *mut c_void) -> i32 {
    unsafe { ch(c).supported as i32 }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetPreviousSupportedState(c: *mut c_void, v: u8) {
    unsafe { ch(c).supported = flag(v) }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetSupportNormal(c: *mut c_void) -> Vector3 {
    to_v3(unsafe { ch(c).support_normal })
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetGroundVelocity(c: *mut c_void) -> Vector3 {
    to_v3(unsafe { ch(c).ground_velocity })
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_ResetSurfaceVelocity(c: *mut c_void) {
    unsafe { ch(c).ground_velocity = V3::ZERO }
}

/// The list stays valid until the supports change; `version` tells the game when.
#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetSupportBodies(
    c: *mut c_void,
    size: *mut c_void,
    version: *mut c_void,
    list: *mut c_void,
) {
    let c = unsafe { ch(c) };
    out(size, c.support_bodies.len() as i32);
    out(version, c.support_version);
    out(list, c.support_bodies.as_ptr() as *mut c_void);
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetCharacterRigidbody(c: *mut c_void) -> *mut c_void {
    unsafe { ch(c).body }
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetRigidBodyTransform(c: *mut c_void) -> Matrix {
    let b = unsafe { body(ch(c).body) };
    let mut m = Matrix {
        m: crate::world::mem_transform(b),
    };
    m.m[3] = 0.0;
    m.m[7] = 0.0;
    m.m[11] = 0.0;
    m.m[15] = 1.0;
    m
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetRigidBodyTransform(c: *mut c_void, m: Matrix) {
    HkRigidBody_SetWorldMatrix(unsafe { ch(c).body }, m)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetPosition(c: *mut c_void) -> Vector3 {
    HkRigidBody_GetPosition(unsafe { ch(c).body })
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetPosition(c: *mut c_void, p: Vector3) {
    let b = unsafe { ch(c).body };
    let mut m = HkCharacterRigidBody_GetRigidBodyTransform(c);
    m.m[12] = p.x;
    m.m[13] = p.y;
    m.m[14] = p.z;
    HkRigidBody_SetWorldMatrix(b, m)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_SetLinearVelocity(c: *mut c_void, v: Vector3) {
    HkRigidBody_SetLinearVelocity(unsafe { ch(c).body }, v)
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetLinearVelocity(c: *mut c_void) -> Vector3 {
    HkRigidBody_GetLinearVelocity(unsafe { ch(c).body })
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_ApplyLinearImpulse(c: *mut c_void, imp: Vector3) {
    let b = unsafe { body(ch(c).body) };
    let v = b.lin_vel + v3(imp) / b.mass.max(1e-6);
    HkRigidBody_SetLinearVelocity(unsafe { ch(c).body }, to_v3(v))
}

#[no_mangle]
pub extern "C" fn HkCharacterRigidBody_GetAngularVelocity(_c: *mut c_void) -> Vector3 {
    Vector3::default()
}
