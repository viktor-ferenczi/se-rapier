//! Constraint data, motors and constraint instances. Fixed constraints (connectors,
//! landing gear, pistons), limited hinges with a velocity motor (rotors) and custom
//! wheels (suspensions) become backend joints; other constraint types are kept as
//! bookkeeping only.

use crate::abi::*;
use crate::backend::{JointDesc, JointKind, Q, V3};
use crate::shapes::{decompose, v3};
use crate::world::{body, lock, World};
use std::ffi::c_void;

/// Marks constraint data this module created (stubbed data types are zeroed blocks).
const MAGIC: u64 = 0x4b43_4f4e_5354_5231;

pub enum DataKind {
    Fixed,
    /// Ragdoll joints: a ball socket (the cone and twist limits aren't simulated yet)
    Ragdoll,
    Hinge {
        motor: *mut Motor,
        motor_enabled: bool,
    },
    Wheel(Wheel),
}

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
    /// What SetCurrentAngle added to the joint's own angle
    angle_offset: f64,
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

/// The joint's spin angle (-pi to pi): the wheel frame turned about the chassis frame's X
fn wheel_angle(c: &Constraint, w: &Wheel, d: &Data) -> f64 {
    let (_, ra) = crate::world::pose(c.a);
    let (_, rb) = crate::world::pose(c.b);
    let rel = (rb * w.frame_b().1).inverse() * (ra * d.f1.1);
    wrap(2.0 * rel.x.atan2(rel.w))
}

fn desc(c: &Constraint, d: &Data) -> JointDesc {
    if let DataKind::Wheel(w) = &d.kind {
        // Limits a full turn wide or wider don't limit the joint's -pi to pi angle
        let lock = (w.limits_on && w.limits.1 - w.limits.0 < std::f64::consts::TAU).then(|| {
            let lo = wrap(w.limits.0 - c.angle_offset);
            (lo, lo + (w.limits.1 - w.limits.0))
        });
        return JointDesc {
            kind: JointKind::Wheel {
                travel: w.travel,
                spring: (w.strength * wheel_stiffness(), w.damping * wheel_damping()),
                friction: w.friction_on.then_some(w.friction),
                lock,
            },
            f1: d.f1,
            f2: w.frame_b(),
        };
    }
    let kind = match &d.kind {
        DataKind::Fixed => JointKind::Fixed,
        DataKind::Ragdoll => JointKind::Ball,
        DataKind::Hinge {
            motor,
            motor_enabled,
        } => JointKind::Hinge {
            motor: (*motor_enabled && !motor.is_null())
                .then(|| unsafe { ((**motor).target, (**motor).max_force) }),
        },
        DataKind::Wheel(_) => unreachable!(),
    };
    JointDesc {
        kind,
        f1: d.f1,
        f2: d.f2,
    }
}

/// Creates the backend joint if the constraint is in a world, enabled, and both bodies
/// are simulated. Caller holds BIG.
fn attach(c: &mut Constraint) {
    let (Some(d), false) = (unsafe { data(c.data) }, c.world.is_null()) else {
        return;
    };
    if c.joint.is_some() || !c.enabled {
        return;
    }
    let (a, b) = unsafe { (body(c.a).backend_id, body(c.b).backend_id) };
    if let (Some(a), Some(b)) = (a, b) {
        c.joint = unsafe { (*c.world).backend.add_joint(a, b, &desc(c, d)) };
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

/// Pushes changed frames or motor settings of `d` to the joints using it.
fn refresh(d: *mut c_void) {
    for &p in LIVE.lock().unwrap().iter() {
        let c = unsafe { constraint(p as *mut c_void) };
        if c.data == d {
            if let (Some(j), Some(dd)) = (c.joint, unsafe { data(d) }) {
                unsafe { (*c.world).backend.update_joint(j, &desc(c, dd)) };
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
    fa: (V3, Q),
    fb: (V3, Q),
) -> (*mut c_void, *mut c_void) {
    let d = new_data(if ragdoll {
        DataKind::Ragdoll
    } else {
        DataKind::Hinge {
            motor: std::ptr::null_mut(),
            motor_enabled: false,
        }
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
    new_data(DataKind::Hinge {
        motor: std::ptr::null_mut(),
        motor_enabled: false,
    })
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
    if let Some(Data {
        kind: DataKind::Hinge { motor, .. },
        ..
    }) = unsafe { data(d) }
    {
        *motor = m as *mut Motor;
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
    if let Some(Data {
        kind: DataKind::Hinge { motor_enabled, .. },
        ..
    }) = unsafe { data(d) }
    {
        *motor_enabled = flag(enabled);
    }
    refresh(d);
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_IsMotorEnabled(d: *mut c_void) -> i32 {
    match unsafe { data(d) } {
        Some(Data {
            kind: DataKind::Hinge { motor_enabled, .. },
            ..
        }) => *motor_enabled as i32,
        _ => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkLimitedHingeConstraintData_DisableLimits(_d: *mut c_void) {}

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
            if matches!(dd.kind, DataKind::Hinge { motor, .. } if motor == m as *mut Motor) {
                unsafe { (*c.world).backend.update_joint(j, &desc(c, dd)) };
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
        angle_offset: 0.0,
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

/// The wheel's spin angle. Havok counts whole turns; this one is the joint's -pi to pi
/// angle plus what SetCurrentAngle added. The game reads it only to lock the wheel where
/// it is (the parking brake) and to restore it after a removal, both relative.
#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_GetCurrentAngle(c: *mut c_void) -> f32 {
    let c = unsafe { constraint(c) };
    let Some(d) = (unsafe { data(c.data) }) else {
        return 0.0;
    };
    match &d.kind {
        DataKind::Wheel(w) => (wheel_angle(c, w, d) + c.angle_offset) as f32,
        _ => 0.0,
    }
}

#[no_mangle]
pub extern "C" fn HkCustomWheelConstraintData_SetCurrentAngle(c: *mut c_void, angle: f32) {
    defer_in_step!(HkCustomWheelConstraintData_SetCurrentAngle(c, angle));
    let _g = lock();
    let cc = unsafe { constraint(c) };
    if let Some(d) = unsafe { data(cc.data) } {
        if let DataKind::Wheel(w) = &d.kind {
            cc.angle_offset = angle as f64 - wheel_angle(cc, w, d);
        }
    }
    refresh(cc.data);
}
