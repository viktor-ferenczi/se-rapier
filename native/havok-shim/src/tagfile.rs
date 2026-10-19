//! Havok binary tagfile reader (file versions 4 and 5, Havok 2012.2 to 2014.2), as the
//! collision geometry of .mwm models uses it, and HkShapeLoader on top of it. A port of
//! spike3-tagfile/hktagfile.py and shapes.py of the havok-replacement-research workspace
//! note (#623), which were checked against Havok on all 7,610 vanilla models.

use crate::abi::*;
use crate::backend::{Q, V3};
use crate::shapes::{new_shape, Kind, Shape};
use std::collections::HashMap;
use std::ffi::c_void;

const MAGIC: &[u8] = b"\x1e\x0d\xb0\xca\xce\xfa\x11\xd0";
const VOID: i64 = 0;
const BYTE: i64 = 1;
const INT: i64 = 2;
const REAL: i64 = 3;
const VEC4: i64 = 4;
const VEC8: i64 = 5;
const VEC12: i64 = 6;
const VEC16: i64 = 7;
const OBJ: i64 = 8;
const STRUCT: i64 = 9;
const CSTRING: i64 = 10;
const BASIC: i64 = 0xF;
const ARRAY: i64 = 0x10;
const TUPLE: i64 = 0x20;

#[derive(Clone, Debug)]
pub enum Value {
    Int(i64),
    Real(f32),
    Vec(Vec<f32>),
    Str(Option<String>),
    Ref(usize),
    Obj(Box<Object>),
    List(Vec<Value>),
}

#[derive(Clone, Debug)]
pub struct Object {
    pub class: usize,
    pub fields: HashMap<String, Value>,
}

struct Member {
    name: String,
    ty: i64,
    tuple: usize,
    class: Option<String>,
}

struct Class {
    name: String,
    parent: usize,
    members: Vec<Member>,
}

struct Reader<'a> {
    d: &'a [u8],
    p: usize,
    strings: Vec<Option<String>>,
    classes: Vec<Class>,
    objects: Vec<Object>,
}

type R<T> = Result<T, String>;

impl<'a> Reader<'a> {
    fn byte(&mut self) -> R<u8> {
        let b = *self.d.get(self.p).ok_or("truncated")?;
        self.p += 1;
        Ok(b)
    }

    fn int(&mut self) -> R<i64> {
        let mut b = self.byte()? as i64;
        let neg = b & 1;
        let mut v = (b & 0x7f) >> 1;
        let mut shift = 6;
        while b & 0x80 != 0 {
            b = self.byte()? as i64;
            v |= (b & 0x7f) << shift;
            shift += 7;
        }
        Ok(if neg != 0 { -v } else { v })
    }

    fn floats(&mut self, n: usize) -> R<Vec<f32>> {
        let bytes = self.d.get(self.p..self.p + 4 * n).ok_or("truncated")?;
        self.p += 4 * n;
        Ok(bytes
            .chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect())
    }

    fn string(&mut self) -> R<Option<String>> {
        let n = self.int()?;
        if n <= 0 {
            return self
                .strings
                .get((-n) as usize)
                .cloned()
                .ok_or_else(|| "bad string ref".into());
        }
        let bytes = self.d.get(self.p..self.p + n as usize).ok_or("truncated")?;
        self.p += n as usize;
        let s = Some(String::from_utf8_lossy(bytes).into_owned());
        self.strings.push(s.clone());
        Ok(s)
    }

    fn metadata(&mut self) -> R<()> {
        let name = self.string()?.unwrap_or_default();
        let _version = self.int()?;
        let parent = self.int()? as usize;
        let mut members = vec![];
        for _ in 0..self.int()? {
            let name = self.string()?.unwrap_or_default();
            let ty = self.int()?;
            let tuple = if ty & TUPLE != 0 {
                self.int()? as usize
            } else {
                0
            };
            let class = if matches!(ty & BASIC, OBJ | STRUCT) {
                self.string()?
            } else {
                None
            };
            members.push(Member {
                name,
                ty,
                tuple,
                class,
            });
        }
        self.classes.push(Class {
            name,
            parent,
            members,
        });
        Ok(())
    }

    /// Indices into `classes` of the class and its parents, base first
    fn chain(&self, mut c: usize) -> Vec<usize> {
        let mut v = vec![];
        while c != 0 {
            v.push(c);
            c = self.classes[c].parent;
        }
        v.reverse();
        v
    }

    fn members(&self, c: usize) -> Vec<(String, i64, usize, Option<String>)> {
        self.chain(c)
            .into_iter()
            .flat_map(|k| {
                self.classes[k]
                    .members
                    .iter()
                    .map(|m| (m.name.clone(), m.ty, m.tuple, m.class.clone()))
            })
            .collect()
    }

    fn class_by_name(&self, name: &str) -> R<usize> {
        (1..self.classes.len())
            .rev()
            .find(|&i| self.classes[i].name == name)
            .ok_or_else(|| format!("no class {name}"))
    }

    fn bitfield(&mut self, n: usize) -> R<Vec<bool>> {
        let nbytes = n.div_ceil(8);
        let bytes = self
            .d
            .get(self.p..self.p + nbytes)
            .ok_or("truncated")?
            .to_vec();
        self.p += nbytes;
        Ok((0..n).map(|i| bytes[i / 8] >> (i % 8) & 1 != 0).collect())
    }

    fn body(&mut self, class: usize) -> R<Object> {
        let members = self.members(class);
        let present = self.bitfield(members.len())?;
        let mut fields = HashMap::new();
        for (on, (name, ty, tuple, mclass)) in present.into_iter().zip(members) {
            if on {
                let v = self.value(ty, tuple, mclass.as_deref())?;
                fields.insert(name, v);
            }
        }
        Ok(Object { class, fields })
    }

    fn scalar(&mut self, basic: i64, mclass: Option<&str>) -> R<Value> {
        Ok(match basic {
            BYTE => Value::Int(self.byte()? as i64),
            INT => Value::Int(self.int()?),
            REAL => Value::Real(self.floats(1)?[0]),
            VEC4 | VEC8 | VEC12 | VEC16 => Value::Vec(self.floats(vec_size(basic))?),
            OBJ => Value::Ref(self.int()? as usize),
            STRUCT => {
                let c = self.class_by_name(mclass.unwrap_or_default())?;
                Value::Obj(Box::new(self.body(c)?))
            }
            CSTRING => Value::Str(self.string()?),
            VOID => Value::Int(0),
            _ => return Err(format!("unknown type {basic}")),
        })
    }

    fn value(&mut self, ty: i64, tuple: usize, mclass: Option<&str>) -> R<Value> {
        let basic = ty & BASIC;
        if ty & TUPLE != 0 {
            return self.array(basic, mclass, tuple);
        }
        if ty & ARRAY != 0 {
            let n = self.int()? as usize;
            return self.array(basic, mclass, n);
        }
        self.scalar(basic, mclass)
    }

    fn array(&mut self, basic: i64, mclass: Option<&str>, n: usize) -> R<Value> {
        match basic {
            STRUCT => {
                // stored member by member: a bitfield, then each present member for all elements
                let c = self.class_by_name(mclass.unwrap_or_default())?;
                let members = self.members(c);
                let mut items: Vec<Object> = (0..n)
                    .map(|_| Object {
                        class: c,
                        fields: HashMap::new(),
                    })
                    .collect();
                let present = self.bitfield(members.len())?;
                for (on, (name, ty, tuple, mc)) in present.into_iter().zip(members) {
                    if !on {
                        continue;
                    }
                    let column: Vec<Value> = if ty & (ARRAY | TUPLE) == 0 && ty & BASIC == STRUCT {
                        list(self.array(STRUCT, mc.as_deref(), n)?)
                    } else if ty & TUPLE != 0 {
                        (0..n)
                            .map(|_| self.array(ty & BASIC, mc.as_deref(), tuple))
                            .collect::<R<_>>()?
                    } else if ty & ARRAY != 0 {
                        (0..n)
                            .map(|_| self.value(ty, tuple, mc.as_deref()))
                            .collect::<R<_>>()?
                    } else {
                        list(self.array(ty & BASIC, mc.as_deref(), n)?)
                    };
                    for (item, v) in items.iter_mut().zip(column) {
                        item.fields.insert(name.clone(), v);
                    }
                }
                Ok(Value::List(
                    items.into_iter().map(|o| Value::Obj(Box::new(o))).collect(),
                ))
            }
            INT if n > 0 => {
                let _width = self.int()?;
                Ok(Value::List(
                    (0..n)
                        .map(|_| self.int().map(Value::Int))
                        .collect::<R<_>>()?,
                ))
            }
            BYTE => Ok(Value::List(
                (0..n)
                    .map(|_| self.byte().map(|b| Value::Int(b as i64)))
                    .collect::<R<_>>()?,
            )),
            REAL => Ok(Value::List(
                self.floats(n)?.into_iter().map(Value::Real).collect(),
            )),
            VEC4 | VEC8 | VEC12 | VEC16 => {
                // hkVector4 arrays store the floats per element first (3 when every w is 0)
                let k = vec_size(basic);
                let stored = if basic == VEC4 {
                    self.int()? as usize
                } else {
                    k
                };
                let f = self.floats(n * stored)?;
                Ok(Value::List(
                    (0..n)
                        .map(|i| {
                            let mut v = f[i * stored..(i + 1) * stored].to_vec();
                            v.resize(k, 0.0);
                            Value::Vec(v)
                        })
                        .collect(),
                ))
            }
            _ => Ok(Value::List(
                (0..n)
                    .map(|_| self.scalar(basic, mclass))
                    .collect::<R<_>>()?,
            )),
        }
    }

    fn read(&mut self) -> R<()> {
        if !self.d.starts_with(MAGIC) {
            return Err("not a Havok binary tagfile".into());
        }
        self.p = MAGIC.len();
        while self.p < self.d.len() {
            match self.int()? {
                1 => {
                    let version = self.int()?;
                    if version >= 4 {
                        self.string()?;
                    }
                    if version >= 5 {
                        self.p += 6; // constant block of the 2014 files
                    }
                }
                2 => self.metadata()?,
                t @ (3 | 4) => {
                    let c = self.int()? as usize;
                    let o = self.body(c)?;
                    if t == 4 {
                        self.objects.push(o);
                    }
                }
                7 => break,
                t => return Err(format!("unknown tag {t} at {}", self.p)),
            }
        }
        Ok(())
    }

    fn is_a(&self, o: &Object, name: &str) -> bool {
        self.chain(o.class)
            .iter()
            .any(|&c| self.classes[c].name == name)
    }

    /// Objects are numbered from 1 in the order they were remembered.
    fn deref<'b>(&'b self, v: Option<&'b Value>) -> Option<&'b Object> {
        match v? {
            Value::Ref(i) if *i > 0 => self.objects.get(i - 1),
            Value::Obj(o) => Some(o),
            _ => None,
        }
    }
}

fn vec_size(basic: i64) -> usize {
    match basic {
        VEC4 => 4,
        VEC8 => 8,
        VEC12 => 12,
        _ => 16,
    }
}

fn list(v: Value) -> Vec<Value> {
    match v {
        Value::List(l) => l,
        other => vec![other],
    }
}

fn vec3(v: Option<&Value>) -> V3 {
    match v {
        Some(Value::Vec(f)) => V3::new(f[0] as f64, f[1] as f64, f[2] as f64),
        _ => V3::ZERO,
    }
}

fn real(v: Option<&Value>) -> f64 {
    match v {
        Some(Value::Real(r)) => *r as f64,
        _ => 0.0,
    }
}

impl Reader<'_> {
    fn shape(&self, o: &Object) -> R<*mut Shape> {
        let f = &o.fields;
        let r = real(f.get("radius"));
        let child = |o: &Object| -> R<*mut Shape> {
            let container = self
                .deref(o.fields.get("childShape"))
                .ok_or("no child container")?;
            self.shape(
                self.deref(container.fields.get("childShape"))
                    .ok_or("no child shape")?,
            )
        };
        let s = if self.is_a(o, "hkpBoxShape") {
            new_shape(
                Kind::Box {
                    half: vec3(f.get("halfExtents")),
                },
                r,
            )
        } else if self.is_a(o, "hkpSphereShape") {
            new_shape(Kind::Sphere, r)
        } else if self.is_a(o, "hkpCapsuleShape") {
            new_shape(
                Kind::Capsule {
                    a: vec3(f.get("vertexA")),
                    b: vec3(f.get("vertexB")),
                },
                r,
            )
        } else if self.is_a(o, "hkpCylinderShape") {
            new_shape(
                Kind::Cylinder {
                    a: vec3(f.get("vertexA")),
                    b: vec3(f.get("vertexB")),
                    cyl_radius: real(f.get("cylRadius")),
                },
                r,
            )
        } else if self.is_a(o, "hkpConvexVerticesShape") {
            let mut points = vec![];
            if let Some(Value::List(blocks)) = f.get("rotatedVertices") {
                for b in blocks {
                    // four points, transposed: x of all four, then y, then z
                    let v: Vec<f32> = match b {
                        Value::Vec(v) => v.clone(),
                        Value::Obj(o) => list(
                            o.fields
                                .get("vertices")
                                .cloned()
                                .unwrap_or(Value::List(vec![])),
                        )
                        .into_iter()
                        .flat_map(|x| {
                            if let Value::Vec(v) = x {
                                v[..4].to_vec()
                            } else {
                                vec![]
                            }
                        })
                        .collect(),
                        _ => vec![],
                    };
                    if v.len() >= 12 {
                        points.extend(
                            (0..4).map(|i| V3::new(v[i] as f64, v[4 + i] as f64, v[8 + i] as f64)),
                        );
                    }
                }
            }
            if let Some(Value::Int(n)) = f.get("numVertices") {
                points.truncate(*n as usize);
            }
            new_shape(Kind::Convex { points }, r)
        } else if self.is_a(o, "hkpConvexTranslateShape") {
            new_shape(
                Kind::Translate {
                    child: child(o)?,
                    t: vec3(f.get("translation")),
                },
                r,
            )
        } else if self.is_a(o, "hkpConvexTransformShape") {
            let t = match f.get("transform") {
                Some(Value::Vec(t)) => t.clone(),
                _ => vec![0., 0., 0., 0., 0., 0., 0., 1., 1., 1., 1., 1.],
            };
            let q = Q::from_xyzw(t[4] as f64, t[5] as f64, t[6] as f64, t[7] as f64).normalize();
            new_shape(
                Kind::Transform {
                    child: child(o)?,
                    t: V3::new(t[0] as f64, t[1] as f64, t[2] as f64),
                    q,
                    convex: true,
                },
                r,
            )
        } else if self.is_a(o, "hkpListShape") {
            let mut children = vec![];
            for c in list(f.get("childInfo").cloned().unwrap_or(Value::List(vec![]))) {
                if let Value::Obj(info) = c {
                    children.push(
                        self.shape(
                            self.deref(info.fields.get("shape"))
                                .ok_or("no list child")?,
                        )?,
                    );
                }
            }
            new_shape(Kind::List { children }, 0.0)
        } else {
            return Err(format!(
                "unsupported shape class {}",
                self.classes[o.class].name
            ));
        };
        Ok(s as *mut Shape)
    }

    /// The shapes of the rigid bodies of the file's hkpPhysicsData, in the order of its
    /// systems and their body lists, as the game's loader returns them
    fn body_shapes(&self) -> R<Vec<*mut Shape>> {
        let refs = |o: &Object, name: &str| -> Vec<Value> {
            list(o.fields.get(name).cloned().unwrap_or(Value::List(vec![])))
        };
        let mut shapes = vec![];
        let root = self.objects.first().ok_or("empty file")?;
        for nv in refs(root, "namedVariants") {
            let Value::Obj(nv) = nv else { continue };
            let Some(data) = self.deref(nv.fields.get("variant")) else {
                continue;
            };
            if !self.is_a(data, "hkpPhysicsData") {
                continue;
            }
            for system in refs(data, "systems") {
                let Some(system) = self.deref(Some(&system)) else {
                    continue;
                };
                for rb in refs(system, "rigidBodies") {
                    let rb = self.deref(Some(&rb)).ok_or("no rigid body")?;
                    let collidable = self
                        .deref(rb.fields.get("collidable"))
                        .ok_or("no collidable")?;
                    shapes.push(
                        self.shape(
                            self.deref(collidable.fields.get("shape"))
                                .ok_or("no shape")?,
                        )?,
                    );
                }
            }
        }
        Ok(shapes)
    }
}

/// A rigid body of an hkpPhysicsSystem (the character ragdoll)
pub struct SystemBody {
    pub name: String,
    pub shape: *mut Shape,
    pub pos: V3,
    pub rot: Q,
    pub com: V3,
    pub mass: f64,
    pub inertia: V3,
    pub friction: f64,
    pub restitution: f64,
    pub angular_damping: f64,
}

pub enum JointType {
    Ragdoll,
    Hinge,
    LimitedHinge,
}

/// A constraint of an hkpPhysicsSystem between bodies `a` and `b`, with its frame in each
pub struct SystemJoint {
    pub ty: JointType,
    pub a: usize,
    pub b: usize,
    pub fa: (V3, Q),
    pub fb: (V3, Q),
    /// Ragdoll: twist (min, max), cone max, planes (min, max). Limited hinge: the angle
    /// (min, max) in the twist slot. Radians; a limit the file leaves out is 0.
    pub limits: JointLimits,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointLimits {
    pub twist: (f64, f64),
    pub cone: f64,
    pub planes: (f64, f64),
}

pub struct System {
    pub name: String,
    pub bodies: Vec<SystemBody>,
    pub joints: Vec<SystemJoint>,
}

/// hkTransform: three rotation columns, then the translation, as 16 floats
fn transform(v: Option<&Value>) -> (V3, Q) {
    match v {
        Some(Value::Vec(f)) if f.len() >= 16 => {
            let col = |i: usize| V3::new(f[i * 4] as f64, f[i * 4 + 1] as f64, f[i * 4 + 2] as f64);
            let m = rapier3d_f64::glamx::DMat3::from_cols(col(0), col(1), col(2));
            (col(3), Q::from_mat3(&m).normalize())
        }
        _ => (V3::ZERO, Q::IDENTITY),
    }
}

impl Reader<'_> {
    fn field<'b>(&'b self, o: &'b Object, path: &[&str]) -> Option<&'b Value> {
        let (last, objs) = path.split_last()?;
        let mut o = o;
        for name in objs {
            o = self.deref(o.fields.get(*name))?;
        }
        o.fields.get(*last)
    }

    fn system(&self) -> R<System> {
        let root = self.objects.first().ok_or("empty file")?;
        let nvs = list(
            root.fields
                .get("namedVariants")
                .cloned()
                .ok_or("no variants")?,
        );
        for nv in nvs {
            let Value::Obj(nv) = nv else { continue };
            let Some(data) = self.deref(nv.fields.get("variant")) else {
                continue;
            };
            if !self.is_a(data, "hkpPhysicsData") {
                continue;
            }
            let systems = list(data.fields.get("systems").cloned().ok_or("no systems")?);
            let sys = self.deref(systems.first()).ok_or("no system")?;
            let name = match sys.fields.get("name") {
                Some(Value::Str(Some(n))) => n.clone(),
                _ => String::new(),
            };
            let refs = list(sys.fields.get("rigidBodies").cloned().ok_or("no bodies")?);
            let mut bodies = vec![];
            for r in &refs {
                let rb = self.deref(Some(r)).ok_or("no rigid body")?;
                let shape = self.shape(
                    self.deref(self.field(rb, &["collidable", "shape"]))
                        .ok_or("no shape")?,
                )?;
                let (pos, rot) = transform(self.field(rb, &["motion", "motionState", "transform"]));
                let swept = match self.field(rb, &["motion", "motionState", "sweptTransform"]) {
                    Some(Value::List(l)) => l.clone(),
                    _ => vec![],
                };
                let inv = match self.field(rb, &["motion", "inertiaAndMassInv"]) {
                    Some(Value::Vec(f)) => [f[0], f[1], f[2], f[3]].map(|x| x as f64),
                    _ => [1.0; 4],
                };
                let recip = |x: f64| if x > 0.0 { 1.0 / x } else { 0.0 };
                bodies.push(SystemBody {
                    name: match rb.fields.get("name") {
                        Some(Value::Str(Some(n))) => n.clone(),
                        _ => String::new(),
                    },
                    shape,
                    pos,
                    rot,
                    com: vec3(swept.get(4)),
                    mass: recip(inv[3]),
                    inertia: V3::new(recip(inv[0]), recip(inv[1]), recip(inv[2])),
                    friction: real(self.field(rb, &["material", "friction"])),
                    restitution: real(self.field(rb, &["material", "restitution"])),
                    angular_damping: real(
                        self.field(rb, &["motion", "motionState", "angularDamping"]),
                    ),
                });
            }
            let index = |v: &Value| match v {
                Value::Ref(i) => refs
                    .iter()
                    .position(|r| matches!(r, Value::Ref(j) if j == i)),
                _ => None,
            };
            let mut joints = vec![];
            for c in list(
                sys.fields
                    .get("constraints")
                    .cloned()
                    .unwrap_or(Value::List(vec![])),
            ) {
                let Some(c) = self.deref(Some(&c)) else {
                    continue;
                };
                let ents = list(
                    c.fields
                        .get("entities")
                        .cloned()
                        .unwrap_or(Value::List(vec![])),
                );
                let (Some(a), Some(b)) =
                    (ents.first().and_then(index), ents.get(1).and_then(index))
                else {
                    continue;
                };
                let Some(data) = self.deref(c.fields.get("data")) else {
                    continue;
                };
                let ty = if self.is_a(data, "hkpRagdollConstraintData") {
                    JointType::Ragdoll
                } else if self.is_a(data, "hkpLimitedHingeConstraintData") {
                    JointType::LimitedHinge
                } else if self.is_a(data, "hkpHingeConstraintData") {
                    JointType::Hinge
                } else {
                    continue;
                };
                let real = |atom: &str, name: &str| match self.field(data, &["atoms", atom, name]) {
                    Some(Value::Real(v)) => *v as f64,
                    _ => 0.0,
                };
                let limits = match ty {
                    JointType::Ragdoll => JointLimits {
                        twist: (
                            real("twistLimit", "minAngle"),
                            real("twistLimit", "maxAngle"),
                        ),
                        cone: real("coneLimit", "maxAngle"),
                        planes: (
                            real("planesLimit", "minAngle"),
                            real("planesLimit", "maxAngle"),
                        ),
                    },
                    JointType::LimitedHinge => JointLimits {
                        twist: (real("angLimit", "minAngle"), real("angLimit", "maxAngle")),
                        ..Default::default()
                    },
                    JointType::Hinge => JointLimits::default(),
                };
                joints.push(SystemJoint {
                    ty,
                    a,
                    b,
                    fa: transform(self.field(data, &["atoms", "transforms", "transformA"])),
                    fb: transform(self.field(data, &["atoms", "transforms", "transformB"])),
                    limits,
                });
            }
            return Ok(System {
                name,
                bodies,
                joints,
            });
        }
        Err("no physics system".into())
    }
}

/// Reads the physics system (bodies and constraints) of a tagfile, as the ragdoll loads it
pub fn load_system(data: &[u8]) -> R<System> {
    let mut r = reader(data);
    r.read()?;
    r.system()
}

fn reader(data: &[u8]) -> Reader<'_> {
    let mut r = Reader {
        d: data,
        p: 0,
        strings: vec![Some(String::new()), None],
        classes: vec![],
        objects: vec![],
    };
    r.classes.push(Class {
        name: String::new(),
        parent: 0,
        members: vec![],
    }); // index 0 is "none"
    r
}

pub fn load(data: &[u8]) -> R<Vec<*mut Shape>> {
    let mut r = reader(data);
    r.read()?;
    r.body_shapes()
}

#[no_mangle]
pub extern "C" fn HkShapeLoader_LoadShapesListFromBuffer(
    len: i32,
    data: *mut c_void,
    buf: *mut c_void,
    contains_scene: *mut c_void,
    contains_destruction: *mut c_void,
) -> i32 {
    out(contains_scene, 0u8);
    out(contains_destruction, 0u8);
    let bytes = unsafe { std::slice::from_raw_parts(data as *const u8, len.max(0) as usize) };
    let shapes = match load(bytes) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("[havok-shim] collision tagfile not loaded: {e}");
            return 0;
        }
    };
    crate::grid::write_shapes(buf, &shapes);
    1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::shape_type;

    /// The astronaut ragdoll, when the game is installed in Steam's default place: the
    /// bodies and constraints the Python reader of spike 3 finds.
    #[test]
    fn reads_the_astronaut_ragdoll() {
        let path = std::path::Path::new(&std::env::var("HOME").unwrap()).join(
            ".steam/steam/steamapps/common/SpaceEngineers/Content/Models/Characters/Astronaut/SE_astronaut.hkt",
        );
        let Ok(data) = std::fs::read(path) else {
            return;
        };
        let sys = load_system(&data).unwrap();
        assert_eq!(sys.bodies.len(), 17);
        assert_eq!(sys.joints.len(), 16);
        assert_eq!(sys.bodies[0].name, "Ragdoll_SE_rig_Pelvis001");
        assert!(sys
            .bodies
            .iter()
            .all(|b| b.mass > 0.0 && !b.shape.is_null()));
        assert!(
            (sys.bodies[0].pos.y - 0.938).abs() < 0.01,
            "{:?}",
            sys.bodies[0].pos
        );
        let ragdolls = sys
            .joints
            .iter()
            .filter(|j| matches!(j.ty, JointType::Ragdoll))
            .count();
        assert_eq!(ragdolls, 8);
        // The first ragdoll joint (the spine): twist +-10 degrees, a 40 degree cone and
        // planes up to 40 degrees on one side
        let j = sys
            .joints
            .iter()
            .find(|j| matches!(j.ty, JointType::Ragdoll))
            .unwrap();
        assert!((j.limits.twist.1 - 0.1745).abs() < 1e-3, "{:?}", j.limits);
        assert!((j.limits.cone - 0.6981).abs() < 1e-3, "{:?}", j.limits);
        let knee = sys
            .joints
            .iter()
            .find(|j| matches!(j.ty, JointType::LimitedHinge))
            .unwrap();
        assert!(
            knee.limits.twist.0 < 0.0 && knee.limits.twist.1 > 0.0,
            "{:?}",
            knee.limits
        );
    }

    /// Shape types per file against the Havok oracle output of spike 3 (havok.jsonl),
    /// when the cached blobs exist on this machine.
    #[test]
    fn matches_havok_on_vanilla_models() {
        let dir =
            std::path::Path::new(&std::env::var("HOME").unwrap()).join(".se-test/SE1-0056-blobs");
        let Ok(oracle) = std::fs::read_to_string(dir.join("havok.jsonl")) else {
            return;
        };
        let (mut files, mut shapes) = (0, 0);
        for line in oracle.lines() {
            let file = line
                .split("\"file\":\"")
                .nth(1)
                .unwrap()
                .split('"')
                .next()
                .unwrap();
            let expected: Vec<i32> = line
                .split("\"shapes\":[")
                .nth(1)
                .unwrap()
                .match_indices("{\"htype\":")
                .map(|(i, _)| i)
                .collect::<Vec<_>>()
                .iter()
                .map(|&i| {
                    line.split("\"shapes\":[").nth(1).unwrap()[i + 9..]
                        .split(',')
                        .next()
                        .unwrap()
                        .parse()
                        .unwrap()
                })
                .collect();
            let got = load(&std::fs::read(file).unwrap()).unwrap_or_else(|e| panic!("{file}: {e}"));
            let mut types = vec![];
            fn walk(s: *mut Shape, out: &mut Vec<i32>) {
                let s = unsafe { &*s };
                out.push(shape_type(s));
                match &s.kind {
                    Kind::Translate { child, .. } | Kind::Transform { child, .. } => {
                        walk(*child, out)
                    }
                    Kind::List { children } => children.iter().for_each(|c| walk(*c, out)),
                    _ => {}
                }
            }
            got.iter().for_each(|s| walk(*s, &mut types));
            assert_eq!(types, expected, "{file}");
            files += 1;
            shapes += types.len();
        }
        eprintln!("{files} files, {shapes} shapes match Havok's types");
    }
}
