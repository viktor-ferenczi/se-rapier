//! Physics systems loaded from tagfiles: the character ragdoll. The game builds an
//! HkRagdoll from the bodies and constraints of the hkpPhysicsSystem in the character
//! model's collision data, and a character can't spawn without it.

use crate::abi::*;
use crate::tagfile::{load_system, JointType, System};
use std::ffi::{c_char, c_void, CStr, CString};

/// HkRagdoll.BodyInfo
#[repr(C)]
#[derive(Clone, Copy)]
struct BodyInfo {
    body: *mut c_void,
    shape: *mut c_void,
}

/// HkRagdoll.ConstraintInfo (Pack = 1)
#[repr(C, packed)]
#[derive(Clone, Copy)]
struct ConstraintInfo {
    constraint: *mut c_void,
    data: *mut c_void,
    ty: i32,
}

// HkRagdoll.ConstraintDataType
const RAGDOLL: i32 = 0;
const HINGE: i32 = 1;
const LIMITED_HINGE: i32 = 2;

struct PhysicsSystem {
    name: CString,
    bodies: Vec<*mut c_void>,
    constraints: Vec<ConstraintInfo>,
    active: bool,
}

fn loaded(s: Result<System, String>) -> *mut c_void {
    match s {
        Ok(s) => Box::into_raw(Box::new(s)) as *mut c_void,
        Err(e) => {
            eprintln!("[havok-shim] physics system not loaded: {e}");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_LoadRagdollFromBuffer(buf: *mut c_void, len: i32) -> *mut c_void {
    if buf.is_null() || len <= 0 {
        return std::ptr::null_mut();
    }
    let data = unsafe { std::slice::from_raw_parts(buf as *const u8, len as usize) };
    loaded(load_system(data))
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_LoadRagdollFromFile(path: *const c_char) -> *mut c_void {
    if path.is_null() {
        return std::ptr::null_mut();
    }
    let path = unsafe { CStr::from_ptr(path) }
        .to_string_lossy()
        .into_owned();
    loaded(
        std::fs::read(&path)
            .map_err(|e| format!("{path}: {e}"))
            .and_then(|d| load_system(&d)),
    )
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_InitFromData(
    data: *mut c_void,
    out_system: *mut c_void,
    body_buffer: *mut c_void,
) -> i32 {
    if data.is_null() {
        return 0;
    }
    let sys = unsafe { Box::from_raw(data as *mut System) };
    let bodies: Vec<*mut c_void> = sys.bodies.iter().map(crate::world::system_body).collect();
    let infos: Vec<BodyInfo> = bodies
        .iter()
        .zip(&sys.bodies)
        .map(|(&body, sb)| BodyInfo {
            body,
            shape: sb.shape as *mut c_void,
        })
        .collect();
    crate::grid::write_buffer(body_buffer, &infos);
    let constraints = sys
        .joints
        .iter()
        .map(|j| {
            let ragdoll = matches!(j.ty, JointType::Ragdoll);
            let limits = match j.ty {
                JointType::Hinge => None,
                _ => Some(j.limits),
            };
            let (constraint, data) = crate::constraints::system_joint(
                bodies[j.a],
                bodies[j.b],
                ragdoll,
                limits,
                j.fa,
                j.fb,
            );
            ConstraintInfo {
                constraint,
                data,
                ty: match j.ty {
                    JointType::Ragdoll => RAGDOLL,
                    JointType::Hinge => HINGE,
                    JointType::LimitedHinge => LIMITED_HINGE,
                },
            }
        })
        .collect();
    let system = Box::into_raw(Box::new(PhysicsSystem {
        name: CString::new(sys.name.clone()).unwrap_or_default(),
        bodies: bodies.clone(),
        constraints,
        active: true,
    }));
    out(out_system, system as *mut c_void);
    1
}

unsafe fn system<'a>(p: *mut c_void) -> Option<&'a mut PhysicsSystem> {
    (p as *mut PhysicsSystem).as_mut()
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_GetConstraintDataFromSystem(s: *mut c_void, buf: *mut c_void) {
    if let Some(s) = unsafe { system(s) } {
        crate::grid::write_buffer(buf, &s.constraints);
    }
}

/// The game reads the name without releasing it; the system owns it.
#[no_mangle]
pub extern "C" fn HkPhysicsSystem_GetName(s: *mut c_void) -> *mut c_void {
    unsafe { system(s) }.map_or(std::ptr::null_mut(), |s| s.name.as_ptr() as *mut c_void)
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_IsActive(s: *mut c_void) -> i32 {
    unsafe { system(s) }.is_some_and(|s| s.active) as i32
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_SetActive(s: *mut c_void, v: u8) {
    if let Some(s) = unsafe { system(s) } {
        s.active = flag(v);
    }
}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_RecreateConstraints(_s: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkPhysicsSystem_Release(_s: *mut c_void) {}

/// HkWorld.AddRagdoll: the system's bodies, then its constraints
#[no_mangle]
pub extern "C" fn HkWorld_AddPhysicsSystem(w: *mut c_void, s: *mut c_void) {
    let Some(s) = (unsafe { system(s) }) else {
        return;
    };
    for &b in &s.bodies {
        crate::world::HkWorld_AddEntity(w, b);
    }
    for c in s.constraints.clone() {
        crate::constraints::HkWorld_AddConstraint(w, c.constraint);
    }
}

#[no_mangle]
pub extern "C" fn HkWorld_RemovePhysicsSystem(w: *mut c_void, s: *mut c_void) {
    let Some(s) = (unsafe { system(s) }) else {
        return;
    };
    for c in s.constraints.clone() {
        crate::constraints::HkWorld_RemoveConstraint(w, c.constraint);
    }
    for &b in &s.bodies {
        crate::world::HkWorld_RemoveEntity(w, b);
    }
}
