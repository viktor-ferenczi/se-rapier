//! Havok shape objects, the shape exports the game uses, and flattening a shape tree
//! into backend primitives.

use crate::abi::*;
use crate::backend::{Geom, Prim, Q, V3};
use std::ffi::c_void;

/// HavokWrapper's HkShapeType values
pub mod ty {
    pub const SPHERE: i32 = 0;
    pub const CYLINDER: i32 = 1;
    pub const BOX: i32 = 3;
    pub const CAPSULE: i32 = 4;
    pub const CONVEX_VERTICES: i32 = 5;
    pub const LIST: i32 = 8;
    pub const CONVEX_TRANSLATE: i32 = 10;
    pub const CONVEX_TRANSFORM: i32 = 11;
    pub const TRANSFORM: i32 = 14;
    pub const STATIC_COMPOUND: i32 = 16;
    pub const BV_COMPRESSED_MESH: i32 = 17;
    /// Keen's grid shape and the voxel uniform grid, as the real Havok reports them
    pub const BV_TREE: i32 = 22;
    pub const BV: i32 = 30;
    pub const PHANTOM_CALLBACK: i32 = 32;
    pub const INVALID: i32 = 34;
}

pub enum Kind {
    Box {
        half: V3,
    },
    Sphere,
    Capsule {
        a: V3,
        b: V3,
    },
    Cylinder {
        a: V3,
        b: V3,
        cyl_radius: f64,
    },
    Convex {
        points: Vec<V3>,
    },
    Translate {
        child: *mut Shape,
        t: V3,
    },
    /// Havok's scale is ignored: it is 1 in every vanilla model
    Transform {
        child: *mut Shape,
        t: V3,
        q: Q,
        /// hkpConvexTransformShape (true) or hkpTransformShape (false)
        convex: bool,
    },
    List {
        children: Vec<*mut Shape>,
    },
    /// Keen's HkGridShape (grid.rs)
    Grid(Box<crate::grid::GridData>),
    /// A bounding volume shape around its child. A phantom callback child turns the
    /// bounding volume into a sensor.
    Bv {
        bv: *mut Shape,
        child: *mut Shape,
    },
    /// HkPhantomCallbackShape: enter and leave callbacks for bodies overlapping the
    /// bounding volume of the Bv shape it is the child of
    Phantom {
        enter: Option<PhantomHandler>,
        leave: Option<PhantomHandler>,
    },
    StaticCompound {
        instances: Vec<(*mut Shape, Matrix)>,
    },
    Mesh {
        vertices: Vec<V3>,
        triangles: Vec<[u32; 3]>,
    },
    /// Keen's HkUniformGridShape of voxel cells (voxels.rs)
    UniformGrid(Box<std::sync::Mutex<crate::voxels::UGrid>>),
}

/// The game's phantom handler: (phantom callback shape, rigid body)
pub type PhantomHandler = extern "C" fn(*mut c_void, *mut c_void);

pub struct Shape {
    pub kind: Kind,
    pub radius: f64,
    pub user_data: u64,
    pub refs: i32,
}

pub fn new_shape(kind: Kind, radius: f64) -> *mut c_void {
    Box::into_raw(Box::new(Shape {
        kind,
        radius,
        user_data: 0,
        refs: 1,
    })) as *mut c_void
}

pub unsafe fn shape<'a>(p: *mut c_void) -> &'a mut Shape {
    &mut *(p as *mut Shape)
}

pub fn v3(v: Vector3) -> V3 {
    V3::new(v.x as f64, v.y as f64, v.z as f64)
}

pub fn to_v3(v: V3) -> Vector3 {
    Vector3 {
        x: v.x as f32,
        y: v.y as f32,
        z: v.z as f32,
    }
}

pub fn q(v: Quaternion) -> Q {
    Q::from_xyzw(v.x as f64, v.y as f64, v.z as f64, v.w as f64).normalize()
}

/// Rotation and translation of a VRageMath matrix (row vectors)
pub fn decompose(m: &Matrix) -> (V3, Q) {
    let r = rapier3d_f64::glamx::DMat3::from_cols(
        V3::new(m.m[0] as f64, m.m[1] as f64, m.m[2] as f64),
        V3::new(m.m[4] as f64, m.m[5] as f64, m.m[6] as f64),
        V3::new(m.m[8] as f64, m.m[9] as f64, m.m[10] as f64),
    );
    (
        V3::new(m.m[12] as f64, m.m[13] as f64, m.m[14] as f64),
        Q::from_mat3(&r).normalize(),
    )
}

pub fn shape_type(s: &Shape) -> i32 {
    match &s.kind {
        Kind::Box { .. } => ty::BOX,
        Kind::Sphere => ty::SPHERE,
        Kind::Capsule { .. } => ty::CAPSULE,
        Kind::Cylinder { .. } => ty::CYLINDER,
        Kind::Convex { .. } => ty::CONVEX_VERTICES,
        Kind::Translate { .. } => ty::CONVEX_TRANSLATE,
        // Havok reports a plain HkTransformShape (debris, welded bodies) as Transform and
        // not convex, and the game branches on the type, so keep the two apart.
        Kind::Transform { convex: true, .. } => ty::CONVEX_TRANSFORM,
        Kind::Transform { convex: false, .. } => ty::TRANSFORM,
        Kind::List { .. } => ty::LIST,
        Kind::Grid(_) | Kind::UniformGrid(_) => ty::BV_TREE,
        Kind::Bv { .. } => ty::BV,
        Kind::StaticCompound { .. } => ty::STATIC_COMPOUND,
        Kind::Mesh { .. } => ty::BV_COMPRESSED_MESH,
        Kind::Phantom { .. } => ty::PHANTOM_CALLBACK,
    }
}

/// Flattens a shape tree into primitives in the space of `pos`/`rot`. Each primitive
/// carries the shape key of its child in the root container (NO_KEY for a root that is
/// no container), which contact events report.
pub fn flatten(p: *mut Shape, pos: V3, rot: Q, out: &mut Vec<Prim>) {
    flatten_key(p, pos, rot, NO_KEY, true, out)
}

fn flatten_key(p: *mut Shape, pos: V3, rot: Q, key: u32, root: bool, out: &mut Vec<Prim>) {
    if p.is_null() {
        return;
    }
    let s = unsafe { &*p };
    let prim = |geom| Prim {
        pos,
        rot,
        radius: s.radius,
        key,
        geom,
        sensor: 0,
    };
    // Children of the root container get their own key; deeper levels keep the root's.
    let child_key = |k: u32| if root { k } else { key };
    let flatten = |c: *mut Shape, pos: V3, rot: Q, k: u32, out: &mut Vec<Prim>| {
        flatten_key(c, pos, rot, child_key(k), false, out)
    };
    match &s.kind {
        Kind::Box { half } => out.push(prim(Geom::Box { half: *half })),
        Kind::Sphere => out.push(Prim {
            pos,
            rot,
            radius: 0.0,
            key,
            geom: Geom::Sphere { radius: s.radius },
            sensor: 0,
        }),
        Kind::Capsule { a, b } => out.push(Prim {
            pos,
            rot,
            radius: 0.0,
            key,
            geom: Geom::Capsule {
                a: *a,
                b: *b,
                radius: s.radius,
            },
            sensor: 0,
        }),
        Kind::Cylinder { a, b, cyl_radius } => out.push(prim(Geom::Cylinder {
            a: *a,
            b: *b,
            radius: *cyl_radius,
        })),
        Kind::Convex { points } => out.push(prim(Geom::Convex {
            points: points.clone(),
        })),
        Kind::Mesh {
            vertices,
            triangles,
        } => out.push(Prim {
            pos,
            rot,
            radius: s.radius,
            key,
            geom: Geom::Mesh {
                vertices: vertices.clone(),
                triangles: triangles.clone(),
            },
            sensor: 0,
        }),
        // Pass-through wrappers keep the key of what they wrap
        Kind::Translate { child, t } => flatten_key(*child, pos + rot * *t, rot, key, root, out),
        Kind::Transform { child, t, q, .. } => {
            flatten_key(*child, pos + rot * *t, rot * *q, key, root, out)
        }
        // The bounding volume of a phantom becomes a sensor reporting to the phantom
        Kind::Bv { bv, child } if is_phantom(*child) => {
            let from = out.len();
            flatten_key(*bv, pos, rot, key, root, out);
            for p in &mut out[from..] {
                p.sensor = *child as u64;
            }
        }
        Kind::Bv { child, .. } => flatten_key(*child, pos, rot, key, root, out),
        Kind::List { children } => children
            .iter()
            .enumerate()
            .for_each(|(i, c)| flatten(*c, pos, rot, i as u32, out)),
        Kind::Grid(g) => {
            for (e, entry) in g.live() {
                for (c, child) in entry.shapes.iter().enumerate() {
                    flatten(*child, pos, rot, crate::grid::GridData::key(e, c), out);
                }
            }
        }
        Kind::StaticCompound { instances } => {
            for (i, (c, m)) in instances.iter().enumerate() {
                let (t, r) = decompose(m);
                flatten(*c, pos + rot * t, rot * r, i as u32, out);
            }
        }
        // Voxel cells become colliders of their own, see World::sync_voxels
        Kind::UniformGrid(_) | Kind::Phantom { .. } => {}
    }
}

fn is_phantom(p: *mut Shape) -> bool {
    !p.is_null() && matches!(unsafe { &(*p).kind }, Kind::Phantom { .. })
}

/// The phantom's enter (or leave) callback
pub fn phantom_handler(p: *mut Shape, enter: bool) -> Option<PhantomHandler> {
    match unsafe { &(*p).kind } {
        Kind::Phantom { enter: e, leave: l } => {
            if enter {
                *e
            } else {
                *l
            }
        }
        _ => None,
    }
}

/// Children a shape container iterates over, by shape key
fn children(s: &Shape) -> Vec<*mut Shape> {
    match &s.kind {
        Kind::List { children } => children.clone(),
        Kind::StaticCompound { instances } => instances.iter().map(|i| i.0).collect(),
        Kind::Translate { child, .. } | Kind::Transform { child, .. } | Kind::Bv { child, .. } => {
            vec![*child]
        }
        _ => vec![],
    }
}

pub const NO_KEY: u32 = 0xFFFF_FFFF;

unsafe fn shapes_from(ptr: *mut c_void, count: usize) -> Vec<*mut Shape> {
    if ptr.is_null() {
        return vec![];
    }
    std::slice::from_raw_parts(ptr as *const *mut Shape, count).to_vec()
}

// ---- creation ----

#[no_mangle]
pub extern "C" fn HkBoxShape_Create(half: Vector3) -> *mut c_void {
    new_shape(Kind::Box { half: v3(half) }, 0.05)
}

#[no_mangle]
pub extern "C" fn HkBoxShape_CreateWithConvexRadius(half: Vector3, radius: f32) -> *mut c_void {
    new_shape(Kind::Box { half: v3(half) }, radius as f64)
}

#[no_mangle]
pub extern "C" fn HkBoxShape_GetHalfExtents(p: *mut c_void) -> Vector3 {
    match unsafe { &shape(p).kind } {
        Kind::Box { half } => to_v3(*half),
        _ => Vector3::default(),
    }
}

#[no_mangle]
pub extern "C" fn HkBoxShape_SetHalfExtents(p: *mut c_void, half: Vector3) {
    if let Kind::Box { half: h } = unsafe { &mut shape(p).kind } {
        *h = v3(half);
    }
}

#[no_mangle]
pub extern "C" fn HkSphereShape_Create(radius: f32) -> *mut c_void {
    new_shape(Kind::Sphere, radius as f64)
}

#[no_mangle]
pub extern "C" fn HkCapsuleShape_Create(a: Vector3, b: Vector3, radius: f32) -> *mut c_void {
    new_shape(Kind::Capsule { a: v3(a), b: v3(b) }, radius as f64)
}

#[no_mangle]
pub extern "C" fn HkCylinderShape_Create(a: Vector3, b: Vector3, cyl_radius: f32) -> *mut c_void {
    new_shape(
        Kind::Cylinder {
            a: v3(a),
            b: v3(b),
            cyl_radius: cyl_radius as f64,
        },
        0.05,
    )
}

#[no_mangle]
pub extern "C" fn HkCylinderShape_CreateWithConvexRadius(
    a: Vector3,
    b: Vector3,
    cyl_radius: f32,
    radius: f32,
) -> *mut c_void {
    new_shape(
        Kind::Cylinder {
            a: v3(a),
            b: v3(b),
            cyl_radius: cyl_radius as f64,
        },
        radius as f64,
    )
}

#[no_mangle]
pub extern "C" fn HkCylinderShape_SetNumberOfVirtualSideSegments(_n: i32) {}

#[no_mangle]
pub extern "C" fn HkConvexVerticesShape_Create(verts: *mut c_void, count: i32) -> *mut c_void {
    HkConvexVerticesShape_CreateWithRadius(verts, count, 0, 0.05)
}

#[no_mangle]
pub extern "C" fn HkConvexVerticesShape_CreateWithRadius(
    verts: *mut c_void,
    count: i32,
    _shrink: u8,
    radius: f32,
) -> *mut c_void {
    let points = if verts.is_null() {
        vec![]
    } else {
        unsafe { std::slice::from_raw_parts(verts as *const Vector3, count.max(0) as usize) }
            .iter()
            .map(|v| v3(*v))
            .collect()
    };
    new_shape(Kind::Convex { points }, radius as f64)
}

#[no_mangle]
pub extern "C" fn HkConvexTranslateShape_CreateWithChild(
    child: *mut c_void,
    t: Vector3,
    _ref_policy: i32,
) -> *mut c_void {
    let r = if child.is_null() {
        0.0
    } else {
        unsafe { shape(child).radius }
    };
    new_shape(
        Kind::Translate {
            child: child as *mut Shape,
            t: v3(t),
        },
        r,
    )
}

#[no_mangle]
pub extern "C" fn HkConvexTransformShape_CreateTranslated(
    child: *mut c_void,
    t: Vector3,
    r: Quaternion,
    _s: Vector3,
    _ref_policy: i32,
) -> *mut c_void {
    let radius = if child.is_null() {
        0.0
    } else {
        unsafe { shape(child).radius }
    };
    new_shape(
        Kind::Transform {
            child: child as *mut Shape,
            t: v3(t),
            q: q(r),
            convex: true,
        },
        radius,
    )
}

#[no_mangle]
pub extern "C" fn HkConvexTransformShape_Create(
    child: *mut c_void,
    m: Matrix,
    _ref_policy: i32,
) -> *mut c_void {
    let (t, r) = decompose(&m);
    let radius = if child.is_null() {
        0.0
    } else {
        unsafe { shape(child).radius }
    };
    new_shape(
        Kind::Transform {
            child: child as *mut Shape,
            t,
            q: r,
            convex: true,
        },
        radius,
    )
}

#[no_mangle]
pub extern "C" fn HkTransformShape_CreateWithTranslation(
    child: *mut c_void,
    t: Vector3,
    r: Quaternion,
) -> *mut c_void {
    new_shape(
        Kind::Transform {
            child: child as *mut Shape,
            t: v3(t),
            q: q(r),
            convex: false,
        },
        0.0,
    )
}

#[no_mangle]
pub extern "C" fn HkListShape_Create(
    shapes: *mut c_void,
    count: i32,
    _ref_policy: i32,
) -> *mut c_void {
    new_shape(
        Kind::List {
            children: unsafe { shapes_from(shapes, count.max(0) as usize) },
        },
        0.0,
    )
}

#[no_mangle]
pub extern "C" fn HkListShape_GetTotalChildrenCount(p: *mut c_void) -> i32 {
    children(unsafe { shape(p) }).len() as i32
}

#[no_mangle]
pub extern "C" fn HkListShape_GetChildByIndex(p: *mut c_void, i: i32) -> *mut c_void {
    children(unsafe { shape(p) })
        .get(i as usize)
        .copied()
        .unwrap_or(std::ptr::null_mut()) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkBvShape_Create(bv: *mut c_void, child: *mut c_void) -> *mut c_void {
    new_shape(
        Kind::Bv {
            bv: bv as *mut Shape,
            child: child as *mut Shape,
        },
        0.0,
    )
}

#[no_mangle]
pub extern "C" fn HkBvShape_GetChildShape(p: *mut c_void) -> *mut c_void {
    match unsafe { &shape(p).kind } {
        Kind::Bv { child, .. } => *child as *mut c_void,
        _ => std::ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "C" fn HkBvShape_GetBoundingVolumeShape(p: *mut c_void) -> *mut c_void {
    match unsafe { &shape(p).kind } {
        Kind::Bv { bv, .. } => *bv as *mut c_void,
        _ => std::ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "C" fn HkStaticCompoundShape_Create(_ref_policy: i32) -> *mut c_void {
    new_shape(Kind::StaticCompound { instances: vec![] }, 0.0)
}

#[no_mangle]
pub extern "C" fn HkStaticCompoundShape_AddInstance(
    p: *mut c_void,
    child: *mut c_void,
    m: Matrix,
) -> i32 {
    match unsafe { &mut shape(p).kind } {
        Kind::StaticCompound { instances } => {
            instances.push((child as *mut Shape, m));
            instances.len() as i32 - 1
        }
        _ => -1,
    }
}

#[no_mangle]
pub extern "C" fn HkStaticCompoundShape_GetInstanceCount(p: *mut c_void) -> i32 {
    match unsafe { &shape(p).kind } {
        Kind::StaticCompound { instances } => instances.len() as i32,
        _ => 0,
    }
}

#[no_mangle]
pub extern "C" fn HkStaticCompoundShape_Bake(_p: *mut c_void) {}

#[no_mangle]
pub extern "C" fn HkBvCompressedMeshShape_CreateUnsafe(
    vertices: *mut c_void,
    vcount: i32,
    indices: *mut c_void,
    icount: i32,
    _materials: *mut c_void,
    _mcount: i32,
    _welding: i32,
    radius: f32,
) -> *mut c_void {
    let (vertices, triangles) = unsafe {
        let v = std::slice::from_raw_parts(vertices as *const Vector3, vcount.max(0) as usize);
        let i = std::slice::from_raw_parts(indices as *const u32, icount.max(0) as usize);
        (
            v.iter().map(|x| v3(*x)).collect(),
            i.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect(),
        )
    };
    new_shape(
        Kind::Mesh {
            vertices,
            triangles,
        },
        radius as f64,
    )
}

#[no_mangle]
pub extern "C" fn HkPhantomCallbackShape_Create(
    enter: Option<PhantomHandler>,
    leave: Option<PhantomHandler>,
    _delete: *mut c_void,
) -> *mut c_void {
    new_shape(Kind::Phantom { enter, leave }, 0.0)
}

// ---- queries ----

#[no_mangle]
pub extern "C" fn HkShape_GetShapeType(p: *mut c_void) -> i32 {
    if p.is_null() {
        return ty::INVALID;
    }
    shape_type(unsafe { shape(p) })
}

#[no_mangle]
pub extern "C" fn HkShape_IsConvex(p: *mut c_void) -> i32 {
    matches!(
        HkShape_GetShapeType(p),
        ty::SPHERE
            | ty::CYLINDER
            | ty::BOX
            | ty::CAPSULE
            | ty::CONVEX_VERTICES
            | ty::CONVEX_TRANSLATE
            | ty::CONVEX_TRANSFORM
    ) as i32
}

#[no_mangle]
pub extern "C" fn HkShape_IsContainer(p: *mut c_void) -> i32 {
    let s = unsafe { shape(p) };
    (matches!(s.kind, Kind::UniformGrid(_) | Kind::Grid(_)) || !children(s).is_empty()) as i32
}

#[no_mangle]
pub extern "C" fn HkShape_GetConvexRadius(p: *mut c_void) -> f32 {
    unsafe { shape(p).radius as f32 }
}

#[no_mangle]
pub extern "C" fn HkShape_GetReferenceCount(p: *mut c_void) -> i32 {
    if p.is_null() {
        0
    } else {
        unsafe { shape(p).refs }
    }
}

#[no_mangle]
pub extern "C" fn HkShape_AddReference(p: *mut c_void) {
    unsafe { shape(p).refs += 1 }
}

#[no_mangle]
pub extern "C" fn HkShape_RemoveReference(p: *mut c_void) {
    unsafe { shape(p).refs -= 1 }
}

#[no_mangle]
pub extern "C" fn HkShape_GetUserData(p: *mut c_void) -> u64 {
    unsafe { shape(p).user_data }
}

#[no_mangle]
pub extern "C" fn HkShape_SetUserData(p: *mut c_void, value: u64) {
    unsafe { shape(p).user_data = value }
}

#[no_mangle]
pub extern "C" fn HkShape_GetContainer(p: *mut c_void) -> *mut c_void {
    if p.is_null() || HkShape_IsContainer(p) == 0 {
        std::ptr::null_mut()
    } else {
        p
    }
}

#[no_mangle]
pub extern "C" fn HkShapeContainer_GetFirstKey(p: *mut c_void) -> u32 {
    if let Some(g) = unsafe { crate::grid::grid(p) } {
        return g.key_from(0);
    }
    if children(unsafe { shape(p) }).is_empty() {
        NO_KEY
    } else {
        0
    }
}

#[no_mangle]
pub extern "C" fn HkShapeContainer_GetNextKey(p: *mut c_void, key: u32) -> u32 {
    if let Some(g) = unsafe { crate::grid::grid(p) } {
        return if key == NO_KEY {
            NO_KEY
        } else {
            g.key_from(key + 1)
        };
    }
    if (key as usize + 1) < children(unsafe { shape(p) }).len() {
        key + 1
    } else {
        NO_KEY
    }
}

#[no_mangle]
pub extern "C" fn HkShapeContainer_GetShape(p: *mut c_void, key: u32) -> *mut c_void {
    if let Kind::UniformGrid(g) = unsafe { &shape(p).kind } {
        let g = g.lock().unwrap();
        return g.cells.get(&g.cell_of_key(key)).copied().unwrap_or(0) as *mut c_void;
    }
    if let Some(g) = unsafe { crate::grid::grid(p) } {
        return g.child(key).unwrap_or(std::ptr::null_mut()) as *mut c_void;
    }
    children(unsafe { shape(p) })
        .get(key as usize)
        .copied()
        .unwrap_or(std::ptr::null_mut()) as *mut c_void
}

#[no_mangle]
pub extern "C" fn HkShapeContainer_IsShapeKeyValid(p: *mut c_void, key: u32) -> i32 {
    if let Kind::UniformGrid(g) = unsafe { &shape(p).kind } {
        let g = g.lock().unwrap();
        return g.cells.get(&g.cell_of_key(key)).is_some_and(|c| *c != 0) as i32;
    }
    if let Some(g) = unsafe { crate::grid::grid(p) } {
        return g.child(key).is_some() as i32;
    }
    ((key as usize) < children(unsafe { shape(p) }).len()) as i32
}

// ---- mass properties ----

fn diag(x: f64, y: f64, z: f64) -> Matrix {
    let mut m = Matrix::default();
    m.m[0] = x as f32;
    m.m[5] = y as f32;
    m.m[10] = z as f32;
    m
}

#[no_mangle]
pub extern "C" fn HkInertiaTensorComputer_ComputeBoxVolumeMassProperties(
    h: Vector3,
    mass: f32,
    out_props: *mut c_void,
) {
    let (x, y, z, m) = (h.x as f64, h.y as f64, h.z as f64, mass as f64);
    let k = m / 3.0;
    out(
        out_props,
        HkMassProperties {
            volume: (8.0 * x * y * z) as f32,
            mass,
            center_of_mass: Vector3::default(),
            inertia_tensor: diag(
                k * (y * y + z * z),
                k * (x * x + z * z),
                k * (x * x + y * y),
            ),
        },
    );
}

#[no_mangle]
pub extern "C" fn HkInertiaTensorComputer_ComputeSphereVolumeMassProperties(
    r: f32,
    mass: f32,
    out_props: *mut c_void,
) {
    let i = 0.4 * mass as f64 * (r as f64).powi(2);
    out(
        out_props,
        HkMassProperties {
            volume: (4.0 / 3.0 * std::f64::consts::PI * (r as f64).powi(3)) as f32,
            mass,
            center_of_mass: Vector3::default(),
            inertia_tensor: diag(i, i, i),
        },
    );
}

#[no_mangle]
pub extern "C" fn HkInertiaTensorComputer_ComputeCylinderVolumeMassProperties(
    a: Vector3,
    b: Vector3,
    r: f32,
    mass: f32,
    out_props: *mut c_void,
) {
    // Inertia of a cylinder along its own axis, then expressed in the frame of a and b
    let (a, b, r, m) = (v3(a), v3(b), r as f64, mass as f64);
    let axis = b - a;
    let h = axis.length();
    let (iz, ix) = (0.5 * m * r * r, m * (3.0 * r * r + h * h) / 12.0);
    let d = axis.normalize_or(V3::Y);
    let t = rapier3d_f64::glamx::DMat3::from_diagonal(V3::splat(ix))
        + rapier3d_f64::glamx::DMat3::from_cols(d * d.x, d * d.y, d * d.z) * (iz - ix);
    let mut it = Matrix::default();
    for i in 0..3 {
        for j in 0..3 {
            it.m[i * 4 + j] = t.col(i)[j] as f32;
        }
    }
    out(
        out_props,
        HkMassProperties {
            volume: (std::f64::consts::PI * r * r * h) as f32,
            mass,
            center_of_mass: to_v3((a + b) / 2.0),
            inertia_tensor: it,
        },
    );
}

#[repr(C)]
#[derive(Clone, Copy)]
struct MassElement {
    props: HkMassProperties,
    transform: Matrix,
}

#[no_mangle]
pub extern "C" fn HkInertiaTensorComputer_Create() -> *mut c_void {
    placeholder("HkInertiaTensorComputer_Create")
}

#[no_mangle]
pub extern "C" fn HkInertiaTensorComputer_Release(_p: *mut c_void) {}

/// Sums mass elements: masses, mass-weighted centers, and inertias moved to the common
/// center with the parallel axis theorem (rotations of the elements applied).
#[no_mangle]
pub extern "C" fn HkInertiaTensorComputer_CombineMassPropertiesInstance(
    _p: *mut c_void,
    elements: *mut c_void,
    count: i32,
    out_props: *mut c_void,
) {
    use rapier3d_f64::glamx::DMat3;
    let els = unsafe {
        std::slice::from_raw_parts(elements as *const MassElement, count.max(0) as usize)
    };
    let (mut mass, mut volume, mut com) = (0.0, 0.0, V3::ZERO);
    let mut parts = vec![];
    for e in els {
        let (t, r) = decompose(&e.transform);
        let m = e.props.mass as f64;
        let c = t + r * v3(e.props.center_of_mass);
        let it = &e.props.inertia_tensor.m;
        let local = DMat3::from_cols(
            V3::new(it[0] as f64, it[1] as f64, it[2] as f64),
            V3::new(it[4] as f64, it[5] as f64, it[6] as f64),
            V3::new(it[8] as f64, it[9] as f64, it[10] as f64),
        );
        let rm = DMat3::from_quat(r);
        parts.push((m, c, rm * local * rm.transpose()));
        mass += m;
        volume += e.props.volume as f64;
        com += c * m;
    }
    if mass > 0.0 {
        com /= mass;
    }
    let mut total = DMat3::ZERO;
    for (m, c, i) in parts {
        let d = c - com;
        total += i
            + (DMat3::from_diagonal(V3::splat(d.dot(d)))
                - DMat3::from_cols(d * d.x, d * d.y, d * d.z))
                * m;
    }
    let mut it = Matrix::default();
    for i in 0..3 {
        for j in 0..3 {
            it.m[i * 4 + j] = total.col(i)[j] as f32;
        }
    }
    out(
        out_props,
        HkMassProperties {
            volume: volume as f32,
            mass: mass as f32,
            center_of_mass: to_v3(com),
            inertia_tensor: it,
        },
    );
}

/// Corners of the AABB of a primitive in its parent's space
fn prim_aabb(p: &Prim) -> (V3, V3) {
    let pts: Vec<V3> = match &p.geom {
        Geom::Box { half } => (0..8)
            .map(|i| {
                V3::new(
                    if i & 1 == 0 { -half.x } else { half.x },
                    if i & 2 == 0 { -half.y } else { half.y },
                    if i & 4 == 0 { -half.z } else { half.z },
                )
            })
            .collect(),
        Geom::Sphere { .. } => vec![V3::ZERO],
        Geom::Capsule { a, b, .. } | Geom::Cylinder { a, b, .. } => vec![*a, *b],
        Geom::Convex { points } => points.clone(),
        Geom::Mesh { vertices, .. } => vertices.clone(),
    };
    let grow = p.radius
        + match &p.geom {
            Geom::Sphere { radius }
            | Geom::Capsule { radius, .. }
            | Geom::Cylinder { radius, .. } => *radius,
            _ => 0.0,
        };
    let (mut lo, mut hi) = (V3::splat(f64::MAX), V3::splat(f64::MIN));
    for q in pts {
        let w = p.pos + p.rot * q;
        lo = lo.min(w);
        hi = hi.max(w);
    }
    (lo - V3::splat(grow), hi + V3::splat(grow))
}

#[no_mangle]
pub extern "C" fn HkShape_GetLocalAABB(
    p: *mut c_void,
    tolerance: f32,
    out_min: *mut c_void,
    out_max: *mut c_void,
) {
    if p.is_null() {
        return;
    }
    let (mut lo, mut hi) = match unsafe { &shape(p).kind } {
        Kind::UniformGrid(g) => {
            let g = g.lock().unwrap();
            let c = g.count;
            (
                V3::ZERO,
                V3::new(c[0] as f64, c[1] as f64, c[2] as f64) * g.size,
            )
        }
        _ => {
            let mut prims = vec![];
            flatten(p as *mut Shape, V3::ZERO, Q::IDENTITY, &mut prims);
            if prims.is_empty() {
                (V3::ZERO, V3::ZERO)
            } else {
                prims.iter().map(prim_aabb).fold(
                    (V3::splat(f64::MAX), V3::splat(f64::MIN)),
                    |(l, h), (a, b)| (l.min(a), h.max(b)),
                )
            }
        }
    };
    lo -= V3::splat(tolerance as f64);
    hi += V3::splat(tolerance as f64);
    out(out_min, to_v3(lo));
    out(out_max, to_v3(hi));
}

/// Havok's default convex radius; HkConvexShape reads it once for the shapes the game
/// builds with the default
#[no_mangle]
pub extern "C" fn HkConvexShape_GetDefaultConvexRadius() -> f32 {
    0.05
}
