//! Constraint data, motors and constraint instances. Fixed constraints (connectors,
//! landing gear, pistons) and limited hinges with a velocity motor (rotors) become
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
    /// Ragdoll joints: a ball socket (the cone and twist limits aren't simulated yet)
    Ragdoll,
    Hinge {
        motor: *mut Motor,
        motor_enabled: bool,
    },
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
    let x = v3(axis).normalize_or(V3::X);
    let y = (v3(perp) - x * x.dot(v3(perp))).normalize_or(x.any_orthonormal_vector());
    let m = rapier3d_f64::glamx::DMat3::from_cols(x, y, x.cross(y));
    (v3(pivot), Q::from_mat3(&m).normalize())
}

fn desc(d: &Data) -> JointDesc {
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
        c.joint = unsafe { (*c.world).backend.add_joint(a, b, &desc(d)) };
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
                unsafe { (*c.world).backend.update_joint(j, &desc(dd)) };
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
                unsafe { (*c.world).backend.update_joint(j, &desc(dd)) };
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
        for (p, b, f) in [(out_a, c.a, d.f1), (out_b, c.b, d.f2)] {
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
