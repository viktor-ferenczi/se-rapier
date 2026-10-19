//! Constraint data, motors and constraint instances. Fixed constraints (connectors,
//! landing gear, pistons), hinges and limited hinges with their velocity motor, limits
//! and braking (rotors, hinge blocks, connectors) and custom wheels (suspensions) become
//! backend joints; other constraint types are kept as bookkeeping only.

use crate::abi::*;
use crate::backend::{JointDesc, JointKind, Q, V3};
use crate::shapes::{decompose, v3};
use crate::world::{body, lock, World};
use std::ffi::c_void;

/// Marks constraint data this module created (stubbed data types are zeroed blocks).
const MAGIC: u64 = 0x4b43_4f4e_5354_5231;

pub enum DataKind {
    Fixed,
    /// Ragdoll joints: a ball socket with twist, cone and planes limits and friction
    Ragdoll {
        limits: crate::tagfile::JointLimits,
        /// HkRagdollConstraintData.MaxFrictionTorque (MyPhysicsBody sets 3 N m)
        friction: f64,
    },
    /// HkLimitedHingeConstraintData (rotors, hinge blocks) and HkHingeConstraintData
    /// (connectors): free about the frames' X axis
    Hinge(Hinge),
    Wheel(Wheel),
    /// HkPrismaticConstraintData (merge blocks): slides along the frames' X axis
    Prismatic {
        limits: (f64, f64),
    },
    /// HkBreakableConstraintData (landing gear, ladders) around another constraint's data
    Breakable(Breakable),
    /// HkMalleableConstraintData (connectors, merge blocks): another constraint's data,
    /// soft by its strength
    Malleable {
        inner: *mut c_void,
        strength: f64,
    },
}

pub struct Breakable {
    inner: *mut c_void,
    /// Havok breaks the constraint when its linear impulse in a step goes over this
    /// (ABI bench breakable: a 1 t load at 60 Hz breaks a threshold of 163 but not 164)
    threshold: f64,
    remove_on_break: bool,
    reapply_velocity: bool,
}

/// Joint softness (Hz) of a malleable constraint: Havok's strength scales the
/// constraint's stiffness; a 1 t box on a malleable hinge sags 3.5 cm at strength 0.001
/// and 4 mm at 0.01 (ABI bench malleable). Rapier's soft joints sag as about the -2.8th
/// power of their frequency, hence 107 Hz times the strength to the 0.34th.
fn malleable_hz(strength: f64) -> f64 {
    107.0 * strength.max(0.0).powf(0.34)
}

pub struct Hinge {
    motor: *mut Motor,
    motor_enabled: bool,
    /// Angle limits, in the angle GetCurrentAngle reports. Havok starts with -pi to pi;
    /// DisableLimits sets them to +-1e14.
    limits: (f64, f64),
    /// Braking torque while the motor is off (MaxFrictionTorque, MyMotorStator's braking
    /// torque)
    friction: f64,
}

impl Hinge {
    fn new(limits: (f64, f64)) -> Self {
        Hinge {
            motor: std::ptr::null_mut(),
            motor_enabled: false,
            limits,
            friction: 0.0,
        }
    }
}

const NO_LIMITS: (f64, f64) = (-1e14, 1e14);

/// HkCustomWheelConstraintData. Frame 1 (`Data::f1`) is the wheel's pivot and axle; the
/// chassis frame comes from these axes and the steering angle.
pub struct Wheel {
    pivot_b: V3,
    axle_b: V3,
    suspension_b: V3,
    steering_b: V3,
    steering: f64,
    travel: (f64, f64),
    strength: f64,
    damping: f64,
    friction_on: bool,
    friction: f64,
    /// Spin angle limits, in the angle GetCurrentAngle reports; Havok starts with -pi to
    /// pi enabled and MyMotorSuspension disables them, except for the parking brake
    limits_on: bool,
    limits: (f64, f64),
}

/// Suspension spring stiffness per unit of strength and effective mass,
/// HAVOK_SHIM_WHEEL_STIFFNESS (step 10). Havok's strength works like a constraint's tau.
fn wheel_stiffness() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| crate::backend::env_param("HAVOK_SHIM_WHEEL_STIFFNESS", 310000.0))
}

/// Suspension damping per unit of damping and effective mass, HAVOK_SHIM_WHEEL_DAMPING
fn wheel_damping() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| crate::backend::env_param("HAVOK_SHIM_WHEEL_DAMPING", 600.0))
}

/// Factor on a wheel's axle friction torque, HAVOK_SHIM_AXLE_FRICTION
fn axle_friction() -> f64 {
    static K: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *K.get_or_init(|| crate::backend::env_param("HAVOK_SHIM_AXLE_FRICTION", 1.0))
}

impl Wheel {
    /// The chassis frame: X the axle turned by the steering angle, Y the suspension axis
    fn frame_b(&self) -> (V3, Q) {
        let axle =
            Q::from_axis_angle(self.steering_b.normalize_or(V3::Y), self.steering) * self.axle_b;
        frame_v(self.pivot_b, axle, self.suspension_b)
    }
}

#[repr(C)]
pub struct Data {
    magic: u64,
    kind: DataKind,
    f1: (V3, Q),
    f2: (V3, Q),
}

pub struct Motor {
    target: f64,
    max_force: f64,
}

pub struct Constraint {
    a: *mut c_void,
    b: *mut c_void,
    data: *mut c_void,
    world: *mut World,
    joint: Option<u64>,
    enabled: bool,
    listeners: Vec<*mut Listener>,
    /// The angle GetCurrentAngle reports for a hinge or a wheel: the joint's angle,
    /// counted over whole turns as Havok does (`track`)
    angle: f64,
    /// The joint's -pi to pi angle when `angle` was last updated
    raw: Option<f64>,
    /// A breakable constraint broke (Havok doesn't mend it)
    broken: bool,
    /// What SetCurrentAngle set: GetCurrentAngle reports it until the next step. Havok's
    /// limits keep acting on the joint's real angle (MyMotorStator writes its cached
    /// angle back every frame while its limits change, and Havok's rotor still stops at
    /// the limit and then reports where it really is).
    reported: Option<f64>,
}

pub struct Listener {
    added: Option<extern "C" fn(*mut c_void)>,
    removed: Option<extern "C" fn(*mut c_void)>,
}

/// Every constraint in a world, for re-attaching joints when a body is rebuilt
static LIVE: std::sync::Mutex<Vec<usize>> = std::sync::Mutex::new(Vec::new());

unsafe fn data<'a>(p: *mut c_void) -> Option<&'a mut Data> {
    let d = p as *mut Data;
    (!d.is_null() && (*d).magic == MAGIC).then(|| &mut *d)
}

unsafe fn hinge<'a>(p: *mut c_void) -> Option<&'a mut Hinge> {
    match data(p) {
        Some(Data {
            kind: DataKind::Hinge(h),
            ..
        }) => Some(h),
        _ => None,
    }
}

unsafe fn constraint<'a>(p: *mut c_void) -> &'a mut Constraint {
    &mut *(p as *mut Constraint)
}

fn new_data(kind: DataKind) -> *mut c_void {
    let id = (V3::ZERO, Q::IDENTITY);
    Box::into_raw(Box::new(Data {
        magic: MAGIC,
        kind,
        f1: id,
        f2: id,
    })) as *mut c_void
}

/// A frame whose X axis is `axis` and Y axis is `perp`, at `pivot`
fn frame(pivot: Vector3, axis: Vector3, perp: Vector3) -> (V3, Q) {
    frame_v(v3(pivot), v3(axis), v3(perp))
}

fn frame_v(pivot: V3, axis: V3, perp: V3) -> (V3, Q) {
    let x = axis.normalize_or(V3::X);
    let y = (perp - x * x.dot(perp)).normalize_or(x.any_orthonormal_vector());
    let m = rapier3d_f64::glamx::DMat3::from_cols(x, y, x.cross(y));
    (pivot, Q::from_mat3(&m).normalize())
}

fn wrap(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    a - t * ((a + t / 2.0) / t).floor()
}

/// The joint's -pi to pi angle about its X axis: as in Havok, body A's frame turned
/// about body B's (a wheel about its chassis)
fn spin(c: &Constraint, d: &Data) -> Option<f64> {
    let (_, ra) = crate::world::pose(c.a);
    let (_, rb) = crate::world::pose(c.b);
    let fb = match &d.kind {
        DataKind::Hinge(_) => d.f2,
        DataKind::Wheel(w) => w.frame_b(),
        _ => return None,
    };
    let rel = (rb * fb.1).inverse() * (ra * d.f1.1);
    Some(wrap(2.0 * rel.x.atan2(rel.w)))
}

/// Brings `angle` up to date: Havok counts the angle over whole turns. Done after every
/// step (`after_step`), so no step turns the joint by half a turn or more unseen.
fn track(c: &mut Constraint, d: &Data) {
    if let Some(t) = spin(c, d) {
        c.angle += c.raw.map_or(t - c.angle, |r| wrap(t - r));
        c.raw = Some(t);
    }
}

/// After a step: updates the joints' angles and breaks the breakable constraints whose
/// impulse went over their threshold. Returns the broken ones to take out of the world
/// (`remove_broken`, without BIG). Caller holds BIG.
pub fn after_step() -> Vec<*mut c_void> {
    let mut removed = vec![];
    for &p in LIVE.lock().unwrap().iter() {
        let c = unsafe { constraint(p as *mut c_void) };
        c.reported = None;
        let (Some(j), Some(d)) = (c.joint, unsafe { data(c.data) }) else {
            continue;
        };
        track(c, d);
        if let DataKind::Breakable(b) = &d.kind {
            let impulse = unsafe { (*c.world).backend.joint_impulse(j) };
            if impulse.is_some_and(|(i, _)| i.length() > b.threshold) {
                c.broken = true;
                detach(c);
                if b.remove_on_break {
                    removed.push(p as *mut c_void);
                }
            }
        }
    }
    removed
}

/// Takes broken constraints out of their world, as Havok does when they break with
/// RemoveFromWorldOnBrake (MyLandingGear sees it out of the world and unlocks)
pub fn remove_broken(cs: Vec<*mut c_void>) {
    for c in cs {
        let w = unsafe { constraint(c).world };
        if !w.is_null() {
            HkWorld_RemoveConstraint(w as *mut c_void, c);
        }
    }
}

/// Angle limits on Rapier's -pi to pi joint angle: the joint frame turns to the middle
/// of the range, and the limits are half the range on either side. An angle out of the
/// range is counted, by whole turns, to within half a turn of its middle, so the joint
/// goes to the nearest limit; Havok limits the angle counted over all turns and unwinds
/// them, but MyMotorStator only turns its limits on while the angle is in the range.
/// None: no limit (a range of a full turn or more). Returns (frame turn, half range).
fn limit_frame(c: &mut Constraint, d: &Data, (min, max): (f64, f64)) -> Option<(f64, f64)> {
    if max - min >= std::f64::consts::TAU {
        return None;
    }
    track(c, d);
    let mid = (min + max) / 2.0;
    if !(min..=max).contains(&c.angle) {
        c.angle = mid + wrap(c.angle - mid);
    }
    let k = c.angle - c.raw.unwrap_or(0.0);
    Some((mid - k, ((max - min) / 2.0).max(0.0)))
}

/// A frame turned about its X axis
fn turned((p, r): (V3, Q), a: f64) -> (V3, Q) {
    (p, r * Q::from_rotation_x(a))
}

fn desc(c: &mut Constraint, d: &Data) -> JointDesc {
    match &d.kind {
        DataKind::Breakable(b) => match unsafe { data(b.inner) } {
            Some(inner) => desc(c, inner),
            None => fixed_desc(d),
        },
        DataKind::Malleable { inner, strength } => match unsafe { data(*inner) } {
            Some(i) => JointDesc {
                softness: (*strength < 1.0).then(|| malleable_hz(*strength)),
                ..desc(c, i)
            },
            None => fixed_desc(d),
        },
        DataKind::Prismatic { limits } => JointDesc {
            kind: JointKind::Prismatic {
                limits: (limits.1 - limits.0 < 1e13).then_some(*limits),
            },
            f1: d.f1,
            f2: d.f2,
            softness: None,
        },
        DataKind::Wheel(w) => {
            let lim = w.limits_on.then(|| limit_frame(c, d, w.limits)).flatten();
            JointDesc {
                kind: JointKind::Wheel {
                    travel: w.travel,
                    spring: (w.strength * wheel_stiffness(), w.damping * wheel_damping()),
                    friction: w.friction_on.then_some(w.friction * axle_friction()),
                    lock: lim.map(|l| l.1),
                },
                f1: d.f1,
                f2: turned(w.frame_b(), lim.map_or(0.0, |l| l.0)),
                softness: None,
            }
        }
        DataKind::Hinge(h) => {
            let lim = limit_frame(c, d, h.limits);
            let motor = (h.motor_enabled && !h.motor.is_null())
                .then(|| unsafe { ((*h.motor).target, (*h.motor).max_force) });
            JointDesc {
                kind: JointKind::Hinge {
                    motor,
                    friction: (motor.is_none() && h.friction > 0.0).then_some(h.friction),
                    limit: lim.map(|l| l.1),
                },
                f1: d.f1,
                f2: turned(d.f2, lim.map_or(0.0, |l| l.0)),
                softness: None,
            }
        }
        DataKind::Ragdoll { limits, friction } => JointDesc {
            kind: JointKind::Ragdoll {
                twist: limits.twist,
                cone: limits.cone,
                planes: limits.planes,
                friction: *friction,
            },
            ..fixed_desc(d)
        },
        DataKind::Fixed => fixed_desc(d),
    }
}

fn fixed_desc(d: &Data) -> JointDesc {
    JointDesc {
        kind: JointKind::Fixed,
        f1: d.f1,
        f2: d.f2,
        softness: None,
    }
}

/// Creates the backend joint if the constraint is in a world, enabled, and both bodies
/// are simulated. Caller holds BIG.
fn attach(c: &mut Constraint) {
    let (Some(d), false) = (unsafe { data(c.data) }, c.world.is_null()) else {
        return;
    };
    if c.joint.is_some() || !c.enabled || c.broken {
        return;
    }
    let (a, b) = unsafe { (body(c.a).backend_id, body(c.b).backend_id) };
    if let (Some(a), Some(b)) = (a, b) {
        let j = desc(c, d);
        c.joint = unsafe { (*c.world).backend.add_joint(a, b, &j) };
        if crate::abi::debug() {
            let (pa, pb) = (crate::world::pose(c.a).0, crate::world::pose(c.b).0);
            eprintln!(
                "[havok-shim] constraint {:p}: {:?} {:p} at {pa:.2?} to {:p} at {pb:.2?}, frames {:.2?} {:.2?}",
                c as *const Constraint, j.kind, c.a, c.b, j.f1.0, j.f2.0
            );
        }
    }
}

fn detach(c: &mut Constraint) {
    if let (Some(j), false) = (c.joint.take(), c.world.is_null()) {
        unsafe { (*c.world).backend.remove_joint(j) };
    }
}

/// Re-creates the joints of a body that the backend just re-created. Caller holds BIG.
pub fn reattach(_w: &mut World, b: *mut c_void) {
    for &p in LIVE.lock().unwrap().iter() {
        let c = unsafe { constraint(p as *mut c_void) };
        if c.a == b || c.b == b {
            c.joint = None; // the backend dropped it with the old body
            attach(c);
        }
    }
}

/// The data a breakable or malleable constraint wraps
fn inner(d: *mut c_void) -> *mut c_void {
    match unsafe { data(d) } {
        Some(Data {
            kind: DataKind::Breakable(Breakable { inner, .. }) | DataKind::Malleable { inner, .. },
            ..
        }) => *inner,
        _ => std::ptr::null_mut(),
    }
}

/// Pushes changed frames or motor settings of `d` to the joints using it.
fn refresh(d: *mut c_void) {
    for &p in LIVE.lock().unwrap().iter() {
        let c = unsafe { constraint(p as *mut c_void) };
        if c.data == d || inner(c.data) == d {
            if let (Some(j), Some(dd)) = (c.joint, unsafe { data(d) }) {
                let jd = desc(c, dd);
                unsafe { (*c.world).backend.update_joint(j, &jd) };
            }
        }
    }
}

/// A constraint between bodies `a` and `b` of a loaded physics system (the ragdoll),
/// with its data: (constraint, data).
pub fn system_joint(
    a: *mut c_void,
    b: *mut c_void,
    ragdoll: bool,
    limits: Option<crate::tagfile::JointLimits>,
    fa: (V3, Q),
    fb: (V3, Q),
) -> (*mut c_void, *mut c_void) {
    let d = new_data(match (ragdoll, limits) {
        (true, l) => DataKind::Ragdoll {
            limits: l.unwrap_or_default(),
            friction: 0.0,
        },
        (false, Some(l)) => DataKind::Hinge(Hinge::new(l.twist)),
        (false, None) => DataKind::Hinge(Hinge::new(NO_LIMITS)),
    });
    if let Some(dd) = unsafe { data(d) } {
        (dd.f1, dd.f2) = (fa, fb);
    }
    (HkConstraint_Create(a, b, d, 0), d)
}

// ---- constraint data ----

#[no_mangle]
pub extern "C" fn HkFixedConstraintData_Create() -> *mut c_void {
    new_data(DataKind::Fixed)
}

#[no_mangle]
pub extern "C" fn HkFixedConstraintData_SetInBodySpaceInternal(
    d: *mut c_void,
    pivot_a: Matrix,
    pivot_b: Matrix,
) {
    defer_in_step!(HkFixedConstraintData_SetInBodySpaceInternal(
        d, pivot_a, pivot_b
    ));
    let _g = lock();
    if let Some(dd) = unsafe { data(d) } {
        dd.f1 = decompose(&pivot_a);
        dd.f2 = decompose(&pivot_b);
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkFixedConstraintData_SetInertiaStabilizationFactor(
    _d: *mut c_void,
    _v: f32,
) -> i32 {
    1
}

#[no_mangle]
pub extern "C" fn HkConstraintData_SetSolvingMethod(_d: *mut c_void, _method: i32) {}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_Create() -> *mut c_void {
    let pi = std::f64::consts::PI;
    new_data(DataKind::Hinge(Hinge::new((-pi, pi))))
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetInBodySpaceInternal(
    d: *mut c_void,
    pivot_a: Vector3,
    pivot_b: Vector3,
    axis_a: Vector3,
    axis_b: Vector3,
    perp_a: Vector3,
    perp_b: Vector3,
) {
    defer_in_step!(HkLimitedHingeConstraintData_SetInBodySpaceInternal(
        d, pivot_a, pivot_b, axis_a, axis_b, perp_a, perp_b
    ));
    let _g = lock();
    if let Some(dd) = unsafe { data(d) } {
        dd.f1 = frame(pivot_a, axis_a, perp_a);
        dd.f2 = frame(pivot_b, axis_b, perp_b);
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetMotor(d: *mut c_void, m: *mut c_void) {
    defer_in_step!(HkLimitedHingeConstraintData_SetMotor(d, m));
    let _g = lock();
    if let Some(h) = unsafe { hinge(d) } {
        h.motor = m as *mut Motor;
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetMotorEnabled(
    d: *mut c_void,
    _c: *mut c_void,
    enabled: u8,
) {
    defer_in_step!(HkLimitedHingeConstraintData_SetMotorEnabled(d, _c, enabled));
    let _g = lock();
    if let Some(h) = unsafe { hinge(d) } {
        h.motor_enabled = flag(enabled);
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_IsMotorEnabled(d: *mut c_void) -> i32 {
    unsafe { hinge(d) }.is_some_and(|h| h.motor_enabled) as i32
}

#[no_mangle]
pub extern "C" fn HkVelocityConstraintMotor_Create(target: f32, max_force: f32) -> *mut c_void {
    Box::into_raw(Box::new(Motor {
        target: target as f64,
        max_force: max_force as f64,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkVelocityConstraintMotor_SetVelocityTarget(m: *mut c_void, v: f32) {
    defer_in_step!(HkVelocityConstraintMotor_SetVelocityTarget(m, v));
    let _g = lock();
    unsafe { (*(m as *mut Motor)).target = v as f64 };
    refresh_motor(m);
}

/// Pushes a changed motor to the joints using it. Caller holds BIG.
fn refresh_motor(m: *mut c_void) {
    for &p in LIVE.lock().unwrap().iter() {
        let c = unsafe { constraint(p as *mut c_void) };
        if let (Some(j), Some(dd)) = (c.joint, unsafe { data(c.data) }) {
            if matches!(&dd.kind, DataKind::Hinge(h) if h.motor == m as *mut Motor) {
                let jd = desc(c, dd);
                unsafe { (*c.world).backend.update_joint(j, &jd) };
            }
        }
    }
}

#[no_mangle]
pub extern "C" fn HkVelocityConstraintMotor_GetVelocityTarget(m: *mut c_void) -> f32 {
    unsafe { (*(m as *mut Motor)).target as f32 }
}

#[no_mangle]
pub extern "C" fn HkLimitedForceConstraintMotor_SetMaxForce(m: *mut c_void, v: f32) {
    defer_in_step!(HkLimitedForceConstraintMotor_SetMaxForce(m, v));
    let _g = lock();
    unsafe { (*(m as *mut Motor)).max_force = v as f64 };
    refresh_motor(m);
}

#[no_mangle]
pub extern "C" fn HkLimitedForceConstraintMotor_SetMinForce(_m: *mut c_void, _v: f32) {}

// ---- constraint instances ----

#[no_mangle]
pub extern "C" fn HkConstraint_Create(
    a: *mut c_void,
    b: *mut c_void,
    d: *mut c_void,
    _priority: i32,
) -> *mut c_void {
    Box::into_raw(Box::new(Constraint {
        a,
        b,
        data: d,
        world: std::ptr::null_mut(),
        joint: None,
        enabled: true,
        listeners: vec![],
        angle: 0.0,
        raw: None,
        broken: false,
        reported: None,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkConstraint_GetRigidBodyA(c: *mut c_void) -> *mut c_void {
    unsafe { constraint(c).a }
}

#[no_mangle]
pub extern "C" fn HkConstraint_GetRigidBodyB(c: *mut c_void) -> *mut c_void {
    unsafe { constraint(c).b }
}

#[no_mangle]
pub extern "C" fn HkConstraint_IsInWorld(c: *mut c_void) -> i32 {
    unsafe { !constraint(c).world.is_null() as i32 }
}

#[no_mangle]
pub extern "C" fn HkConstraint_GetEnabled(c: *mut c_void) -> i32 {
    unsafe { constraint(c).enabled as i32 }
}

#[no_mangle]
pub extern "C" fn HkConstraint_SetEnabled(c: *mut c_void, v: u8) {
    defer_in_step!(HkConstraint_SetEnabled(c, v));
    let _g = lock();
    let c = unsafe { constraint(c) };
    c.enabled = flag(v);
    if c.enabled {
        attach(c);
    } else {
        detach(c);
    }
}

#[no_mangle]
pub extern "C" fn HkConstraint_GetPivotsInWorld(
    c: *mut c_void,
    out_a: *mut c_void,
    out_b: *mut c_void,
) {
    let c = unsafe { constraint(c) };
    if let Some(d) = unsafe { data(c.data) } {
        // A wheel's chassis frame comes from its axes (MyMotorSuspension detaches the
        // wheel when the pivots drift apart across the suspension axis)
        let f2 = match &d.kind {
            DataKind::Wheel(w) => w.frame_b(),
            _ => d.f2,
        };
        for (p, b, f) in [(out_a, c.a, d.f1), (out_b, c.b, f2)] {
            let (pos, rot) = crate::world::pose(b);
            out(p, crate::shapes::to_v3(pos + rot * f.0));
        }
    }
}

#[no_mangle]
pub extern "C" fn HkConstraintListener_Create() -> *mut c_void {
    Box::into_raw(Box::new(Listener {
        added: None,
        removed: None,
    })) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkConstraintListener_SetCallbacks(
    l: *mut c_void,
    added: *mut c_void,
    removed: *mut c_void,
    _breaking: *mut c_void,
) {
    let l = unsafe { &mut *(l as *mut Listener) };
    l.added = (!added.is_null())
        .then(|| unsafe { std::mem::transmute::<*mut c_void, extern "C" fn(*mut c_void)>(added) });
    l.removed = (!removed.is_null()).then(|| unsafe {
        std::mem::transmute::<*mut c_void, extern "C" fn(*mut c_void)>(removed)
    });
}

#[no_mangle]
pub extern "C" fn HkConstraintListener_Release(_l: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkConstraint_AddConstraintListener(c: *mut c_void, l: *mut c_void) {
    unsafe { constraint(c).listeners.push(l as *mut Listener) }
}

#[no_mangle]
pub extern "C" fn HkConstraint_RemoveConstraintListener(c: *mut c_void, l: *mut c_void) {
    unsafe { constraint(c).listeners.retain(|x| *x != l as *mut Listener) }
}

/// Calls the listeners outside the lock: their managed handlers call back into the shim.
fn notify(c: *mut c_void, added: bool) {
    let listeners = unsafe { constraint(c).listeners.clone() };
    for l in listeners {
        let l = unsafe { &*l };
        if let Some(cb) = if added { l.added } else { l.removed } {
            cb(l as *const Listener as *mut c_void);
        }
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_AddConstraint(w: *mut c_void, c: *mut c_void) {
    defer_in_step!(HkWorld_AddConstraint(w, c));
    {
        let _g = lock();
        let cc = unsafe { constraint(c) };
        cc.world = w as *mut World;
        LIVE.lock().unwrap().push(c as usize);
        attach(cc);
    }
    notify(c, true);
}

#[no_mangle]
pub extern "C" fn HkWorld_RemoveConstraint(_w: *mut c_void, c: *mut c_void) {
    defer_in_step!(HkWorld_RemoveConstraint(_w, c));
    {
        let _g = lock();
        let cc = unsafe { constraint(c) };
        detach(cc);
        cc.world = std::ptr::null_mut();
        LIVE.lock().unwrap().retain(|x| *x != c as usize);
    }
    notify(c, false);
}

// ---- custom wheel (MyMotorSuspension) ----

unsafe fn wheel<'a>(p: *mut c_void) -> Option<&'a mut Wheel> {
    match data(p) {
        Some(Data {
            kind: DataKind::Wheel(w),
            ..
        }) => Some(w),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_Create() -> *mut c_void {
    new_data(DataKind::Wheel(Wheel {
        pivot_b: V3::ZERO,
        axle_b: V3::X,
        suspension_b: V3::Y,
        steering_b: V3::Y,
        steering: 0.0,
        travel: (0.0, 0.0),
        strength: 0.5,
        damping: 1.0,
        friction_on: false,
        friction: 0.0,
        limits_on: true,
        limits: (-std::f64::consts::PI, std::f64::consts::PI),
    }))
}

/// Changes a wheel's data under the lock and pushes it to the joints using it
fn set_wheel(d: *mut c_void, f: impl FnOnce(&mut Wheel)) {
    let _g = lock();
    if let Some(w) = unsafe { wheel(d) } {
        f(w);
    }
    refresh(d);
}

fn get_wheel<T: Default>(d: *mut c_void, f: impl FnOnce(&Wheel) -> T) -> T {
    unsafe { wheel(d) }.map(|w| f(w)).unwrap_or_default()
}

#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_SetInBodySpaceInternal(
    d: *mut c_void,
    pivot_a: Vector3,
    pivot_b: Vector3,
    axle_a: Vector3,
    axle_b: Vector3,
    suspension_b: Vector3,
    steering_b: Vector3,
) {
    defer_in_step!(HkCustomWheelConstraintData_SetInBodySpaceInternal(
        d,
        pivot_a,
        pivot_b,
        axle_a,
        axle_b,
        suspension_b,
        steering_b
    ));
    let _g = lock();
    if let Some(dd) = unsafe { data(d) } {
        let axle = v3(axle_a).normalize_or(V3::X);
        dd.f1 = frame_v(v3(pivot_a), axle, axle.any_orthonormal_vector());
        if let DataKind::Wheel(w) = &mut dd.kind {
            (w.pivot_b, w.axle_b) = (v3(pivot_b), v3(axle_b));
            (w.suspension_b, w.steering_b) = (v3(suspension_b), v3(steering_b));
        }
    }
    refresh(d);
}

macro_rules! wheel_setter {
    ($name:ident, $t:ty, |$w:ident, $v:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(d: *mut c_void, $v: $t) {
            defer_in_step!($name(d, $v));
            set_wheel(d, |$w| $body);
        }
    };
}

macro_rules! wheel_getter {
    ($name:ident, $t:ty, |$w:ident| $body:expr) => {
        #[no_mangle]
        pub extern "C" fn $name(d: *mut c_void) -> $t {
            get_wheel(d, |$w| $body)
        }
    };
}

wheel_setter!(
    HkCustomWheelConstraintData_SetSuspensionStrength,
    f32,
    |w, v| w.strength = v as f64
);
wheel_setter!(
    HkCustomWheelConstraintData_SetSuspensionDamping,
    f32,
    |w, v| w.damping = v as f64
);
wheel_setter!(HkCustomWheelConstraintData_SetSteeringAngle, f32, |w, v| {
    w.steering = v as f64
});
wheel_setter!(
    HkCustomWheelConstraintData_SetSuspensionMinLimit,
    f32,
    |w, v| w.travel.0 = v as f64
);
wheel_setter!(
    HkCustomWheelConstraintData_SetSuspensionMaxLimit,
    f32,
    |w, v| w.travel.1 = v as f64
);
wheel_setter!(
    HkCustomWheelConstraintData_SetFrictionEnabled,
    u8,
    |w, v| w.friction_on = flag(v)
);
wheel_setter!(
    HkCustomWheelConstraintData_SetMaxFrictionTorque,
    f32,
    |w, v| w.friction = v as f64
);
wheel_setter!(HkCustomWheelConstraintData_SetLimitsEnabled, u8, |w, v| w
    .limits_on =
    flag(v));
wheel_getter!(
    HkCustomWheelConstraintData_GetSuspensionMinLimit,
    f32,
    |w| w.travel.0 as f32
);
wheel_getter!(
    HkCustomWheelConstraintData_GetSuspensionMaxLimit,
    f32,
    |w| w.travel.1 as f32
);
wheel_getter!(
    HkCustomWheelConstraintData_GetFrictionEnabled,
    i32,
    |w| w.friction_on as i32
);
wheel_getter!(
    HkCustomWheelConstraintData_GetMaxFrictionTorque,
    f32,
    |w| w.friction as f32
);
wheel_getter!(
    HkCustomWheelConstraintData_GetLimitsEnabled,
    i32,
    |w| w.limits_on as i32
);
wheel_getter!(
    HkCustomWheelConstraintData_GetAngleLimitsMin,
    f32,
    |w| w.limits.0 as f32
);
wheel_getter!(
    HkCustomWheelConstraintData_GetAngleLimitsMax,
    f32,
    |w| w.limits.1 as f32
);

#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_SetAngleLimits(d: *mut c_void, min: f32, max: f32) {
    defer_in_step!(HkCustomWheelConstraintData_SetAngleLimits(d, min, max));
    set_wheel(d, |w| {
        w.limits = (min as f64, max as f64);
        w.limits_on = true;
    });
}

/// Havok's DisableLimits sets the limits to +-1e14 and leaves them enabled
#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_DisableLimits(d: *mut c_void) {
    defer_in_step!(HkCustomWheelConstraintData_DisableLimits(d));
    set_wheel(d, |w| w.limits = (-1e14, 1e14));
}

/// The wheel's spin angle, counted over whole turns (`track`), or what SetCurrentAngle
/// set until the next step
#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_GetCurrentAngle(c: *mut c_void) -> f32 {
    current_angle(c)
}

fn current_angle(c: *mut c_void) -> f32 {
    let c = unsafe { constraint(c) };
    if let Some(d) = unsafe { data(c.data) } {
        track(c, d);
    }
    c.reported.unwrap_or(c.angle) as f32
}

fn set_current_angle(c: *mut c_void, angle: f32) {
    let _g = lock();
    unsafe { constraint(c) }.reported = Some(angle as f64);
}

#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_SetCurrentAngle(c: *mut c_void, angle: f32) {
    defer_in_step!(HkCustomWheelConstraintData_SetCurrentAngle(c, angle));
    set_current_angle(c, angle)
}

// ---- hinges (MyMotorStator, MyShipConnector) ----

#[no_mangle]
pub extern "C" fn HkHingeConstraintData_Create() -> *mut c_void {
    new_data(DataKind::Hinge(Hinge::new(NO_LIMITS)))
}

/// The frames of a hinge about `axis` through `pivot`, both given in each body's space
fn hinge_frames(d: *mut c_void, pivot_a: V3, pivot_b: V3, axis_a: V3, axis_b: V3) {
    if let Some(dd) = unsafe { data(d) } {
        // The same perpendicular in both bodies' space, so the angle starts near 0 when
        // the bodies' rotations agree
        let perp = axis_a.any_orthonormal_vector();
        dd.f1 = frame_v(pivot_a, axis_a, perp);
        dd.f2 = frame_v(pivot_b, axis_b, perp);
    }
}

#[no_mangle]
pub extern "C" fn HkHingeConstraintData_SetInBodySpaceInternal(
    d: *mut c_void,
    pivot_a: Vector3,
    pivot_b: Vector3,
    axis_a: Vector3,
    axis_b: Vector3,
) {
    defer_in_step!(HkHingeConstraintData_SetInBodySpaceInternal(
        d, pivot_a, pivot_b, axis_a, axis_b
    ));
    let _g = lock();
    hinge_frames(d, v3(pivot_a), v3(pivot_b), v3(axis_a), v3(axis_b));
    refresh(d);
}

/// A world space pivot and axis in the space of two bodies at the given transforms
fn world_to_bodies(ta: Matrix, tb: Matrix, pivot: Vector3, axis: Vector3) -> [V3; 4] {
    let ((pa, ra), (pb, rb)) = (decompose(&ta), decompose(&tb));
    let (p, x) = (v3(pivot), v3(axis));
    [
        ra.inverse() * (p - pa),
        rb.inverse() * (p - pb),
        ra.inverse() * x,
        rb.inverse() * x,
    ]
}

#[no_mangle]
pub extern "C" fn HkHingeConstraintData_SetInWorldSpace(
    d: *mut c_void,
    ta: Matrix,
    tb: Matrix,
    pivot: Vector3,
    axis: Vector3,
) {
    defer_in_step!(HkHingeConstraintData_SetInWorldSpace(
        d, ta, tb, pivot, axis
    ));
    let _g = lock();
    let [pa, pb, xa, xb] = world_to_bodies(ta, tb, pivot, axis);
    hinge_frames(d, pa, pb, xa, xb);
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetInWorldSpace(
    d: *mut c_void,
    ta: Matrix,
    tb: Matrix,
    pivot: Vector3,
    axis: Vector3,
) {
    defer_in_step!(HkLimitedHingeConstraintData_SetInWorldSpace(
        d, ta, tb, pivot, axis
    ));
    let _g = lock();
    let [pa, pb, xa, xb] = world_to_bodies(ta, tb, pivot, axis);
    hinge_frames(d, pa, pb, xa, xb);
    refresh(d);
}

/// Changes a hinge's data under the lock and pushes it to the joints using it
fn set_hinge(d: *mut c_void, f: impl FnOnce(&mut Hinge)) {
    let _g = lock();
    if let Some(h) = unsafe { hinge(d) } {
        f(h);
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetMinAngularLimit(d: *mut c_void, v: f32) {
    defer_in_step!(HkLimitedHingeConstraintData_SetMinAngularLimit(d, v));
    set_hinge(d, |h| h.limits.0 = v as f64)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetMaxAngularLimit(d: *mut c_void, v: f32) {
    defer_in_step!(HkLimitedHingeConstraintData_SetMaxAngularLimit(d, v));
    set_hinge(d, |h| h.limits.1 = v as f64)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_DisableLimits(d: *mut c_void) {
    defer_in_step!(HkLimitedHingeConstraintData_DisableLimits(d));
    set_hinge(d, |h| h.limits = NO_LIMITS)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetMaxFrictionTorque(d: *mut c_void, v: f32) {
    defer_in_step!(HkLimitedHingeConstraintData_SetMaxFrictionTorque(d, v));
    // MyMotorStator sets it every frame: refresh only on a change
    if unsafe { hinge(d) }.is_some_and(|h| h.friction != v as f64) {
        set_hinge(d, |h| h.friction = v as f64)
    }
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_GetMinAngularLimit(d: *mut c_void) -> f32 {
    unsafe { hinge(d) }.map_or(0.0, |h| h.limits.0 as f32)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_GetMaxAngularLimit(d: *mut c_void) -> f32 {
    unsafe { hinge(d) }.map_or(0.0, |h| h.limits.1 as f32)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_GetMaxFrictionTorque(d: *mut c_void) -> f32 {
    unsafe { hinge(d) }.map_or(0.0, |h| h.friction as f32)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_GetBodyAPos(d: *mut c_void) -> Vector3 {
    unsafe { data(d) }.map_or(Vector3::default(), |d| crate::shapes::to_v3(d.f1.0))
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_GetBodyBPos(d: *mut c_void) -> Vector3 {
    unsafe { data(d) }.map_or(Vector3::default(), |d| crate::shapes::to_v3(d.f2.0))
}

/// The rotor's angle, counted over whole turns (`track`), or what SetCurrentAngle set
/// until the next step
#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_GetCurrentAngle(c: *mut c_void) -> f32 {
    current_angle(c)
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_SetCurrentAngle(c: *mut c_void, angle: f32) {
    defer_in_step!(HkLimitedHingeConstraintData_SetCurrentAngle(c, angle));
    set_current_angle(c, angle)
}

// ---- breakable, malleable and prismatic (landing gear, ladders, connectors, merge) ----

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_Create(inner: *mut c_void) -> *mut c_void {
    new_data(DataKind::Breakable(Breakable {
        inner,
        threshold: f64::INFINITY,
        remove_on_break: false,
        reapply_velocity: false,
    }))
}

unsafe fn breakable<'a>(p: *mut c_void) -> Option<&'a mut Breakable> {
    match data(p) {
        Some(Data {
            kind: DataKind::Breakable(b),
            ..
        }) => Some(b),
        _ => None,
    }
}

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_SetThreshold(d: *mut c_void, v: f32) {
    let _g = lock();
    if let Some(b) = unsafe { breakable(d) } {
        b.threshold = v as f64;
    }
}

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_GetThreshold(d: *mut c_void) -> f32 {
    unsafe { breakable(d) }.map_or(0.0, |b| b.threshold as f32)
}

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_SetRemoveFromWorldOnBrake(d: *mut c_void, v: u8) {
    if let Some(b) = unsafe { breakable(d) } {
        b.remove_on_break = flag(v);
    }
}

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_GetRemoveFromWorldOnBrake(d: *mut c_void) -> i32 {
    unsafe { breakable(d) }.is_some_and(|b| b.remove_on_break) as i32
}

/// Stored only: the shim doesn't give the bodies back the impulse of the step the
/// constraint broke in
#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_SetReapplyVelocityOnBreak(d: *mut c_void, v: u8) {
    if let Some(b) = unsafe { breakable(d) } {
        b.reapply_velocity = flag(v);
    }
}

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_GetReapplyVelocityOnBreak(d: *mut c_void) -> i32 {
    unsafe { breakable(d) }.is_some_and(|b| b.reapply_velocity) as i32
}

#[no_mangle]
pub extern "C" fn HkBreakableConstraintData_GetIsBroken(_d: *mut c_void, c: *mut c_void) -> i32 {
    (!c.is_null() && unsafe { constraint(c) }.broken) as i32
}

#[no_mangle]
pub extern "C" fn HkMalleableConstraintData_Create(inner: *mut c_void) -> *mut c_void {
    new_data(DataKind::Malleable {
        inner,
        strength: 1.0,
    })
}

#[no_mangle]
pub extern "C" fn HkMalleableConstraintData_SetStrength(d: *mut c_void, v: f32) {
    defer_in_step!(HkMalleableConstraintData_SetStrength(d, v));
    let _g = lock();
    if let Some(Data {
        kind: DataKind::Malleable { strength, .. },
        ..
    }) = unsafe { data(d) }
    {
        if *strength == v as f64 {
            return;
        }
        *strength = v as f64;
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkMalleableConstraintData_GetStrength(d: *mut c_void) -> f32 {
    match unsafe { data(d) } {
        Some(Data {
            kind: DataKind::Malleable { strength, .. },
            ..
        }) => *strength as f32,
        _ => 0.0,
    }
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_Create() -> *mut c_void {
    new_data(DataKind::Prismatic { limits: NO_LIMITS })
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_SetInBodySpaceInternal(
    d: *mut c_void,
    pivot_a: Vector3,
    pivot_b: Vector3,
    axis_a: Vector3,
    axis_b: Vector3,
    perp_a: Vector3,
    perp_b: Vector3,
) {
    defer_in_step!(HkPrismaticConstraintData_SetInBodySpaceInternal(
        d, pivot_a, pivot_b, axis_a, axis_b, perp_a, perp_b
    ));
    let _g = lock();
    if let Some(dd) = unsafe { data(d) } {
        dd.f1 = frame(pivot_a, axis_a, perp_a);
        dd.f2 = frame(pivot_b, axis_b, perp_b);
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_SetInWorldSpace(
    d: *mut c_void,
    ta: Matrix,
    tb: Matrix,
    pivot: Vector3,
    axis: Vector3,
) {
    defer_in_step!(HkPrismaticConstraintData_SetInWorldSpace(
        d, ta, tb, pivot, axis
    ));
    let _g = lock();
    let [pa, pb, xa, xb] = world_to_bodies(ta, tb, pivot, axis);
    let perp = v3(axis).any_orthonormal_vector();
    let (_, ra) = decompose(&ta);
    let (_, rb) = decompose(&tb);
    if let Some(dd) = unsafe { data(d) } {
        dd.f1 = frame_v(pa, xa, ra.inverse() * perp);
        dd.f2 = frame_v(pb, xb, rb.inverse() * perp);
    }
    refresh(d);
}

fn set_prismatic_limit(d: *mut c_void, max: bool, v: f32) {
    let _g = lock();
    if let Some(Data {
        kind: DataKind::Prismatic { limits },
        ..
    }) = unsafe { data(d) }
    {
        if max {
            limits.1 = v as f64;
        } else {
            limits.0 = v as f64;
        }
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_SetMinimumLinearLimit(d: *mut c_void, v: f32) {
    defer_in_step!(HkPrismaticConstraintData_SetMinimumLinearLimit(d, v));
    set_prismatic_limit(d, false, v)
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_SetMaximumLinearLimit(d: *mut c_void, v: f32) {
    defer_in_step!(HkPrismaticConstraintData_SetMaximumLinearLimit(d, v));
    set_prismatic_limit(d, true, v)
}

fn prismatic_limits(d: *mut c_void) -> (f64, f64) {
    match unsafe { data(d) } {
        Some(Data {
            kind: DataKind::Prismatic { limits },
            ..
        }) => *limits,
        _ => (0.0, 0.0),
    }
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_GetMinimumLinearLimit(d: *mut c_void) -> f32 {
    prismatic_limits(d).0 as f32
}

#[no_mangle]
pub extern "C" fn HkPrismaticConstraintData_GetMaximumLinearLimit(d: *mut c_void) -> f32 {
    prismatic_limits(d).1 as f32
}

/// HkConstraint.GetAttachedConstraints: the constraints in a world that a body takes part
/// in, handed to the game's reader (MyPhysicsBody notifies them when the body leaves the
/// world and comes back)
#[no_mangle]
pub extern "C" fn HkConstraint_FindConnectedConstraints(
    rb: *mut c_void,
    reader: Option<extern "C" fn(*mut c_void, i32, *mut c_void)>,
    user: *mut c_void,
) {
    let found: Vec<*mut c_void> = {
        let _g = lock();
        LIVE.lock()
            .unwrap()
            .iter()
            .map(|&p| p as *mut c_void)
            .filter(|&p| {
                let c = unsafe { constraint(p) };
                !c.world.is_null() && (c.a == rb || c.b == rb)
            })
            .collect()
    };
    if let Some(read) = reader {
        read(found.as_ptr() as *mut c_void, found.len() as i32, user);
    }
}

#[no_mangle]
pub extern "C" fn HkRagdollConstraintData_SetMaxFrictionTorque(d: *mut c_void, torque: f32) {
    let _g = lock();
    if let Some(Data {
        kind: DataKind::Ragdoll { friction, .. },
        ..
    }) = unsafe { data(d) }
    {
        *friction = torque as f64;
    }
    refresh(d);
}
