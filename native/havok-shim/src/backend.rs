//! The engine boundary. The ABI layer (world.rs, shapes.rs) keeps Havok's object model
//! and talks to a physics engine only through `Backend`, with shapes already flattened
//! into primitives. Rapier implements it here; another engine (Jolt, Bullet) would be a
//! second implementation of the same trait.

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
    /// Along `axis` from `a` to `b`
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
    pub geom: Geom,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    Dynamic,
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
    pub prims: Vec<Prim>,
}

#[derive(Clone, Copy, Debug)]
pub enum JointKind {
    Fixed,
    /// Rotor: free about the frames' X axis; velocity motor (rad/s, max torque)
    Hinge {
        motor: Option<(f64, f64)>,
    },
}

/// A joint between two bodies, with its frame in each body's space
#[derive(Clone, Copy, Debug)]
pub struct JointDesc {
    pub kind: JointKind,
    pub f1: (V3, Q),
    pub f2: (V3, Q),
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
    fn set_pose(&mut self, id: u64, pos: V3, rot: Q);
    fn set_velocity(&mut self, id: u64, lin: V3, ang: V3);
    fn apply_impulse(&mut self, id: u64, impulse: V3, point: Option<V3>);
    fn apply_angular_impulse(&mut self, id: u64, impulse: V3);
    /// A force kept for the next step only (gravity actions)
    fn add_force(&mut self, id: u64, force: V3);
    fn add_joint(&mut self, a: u64, b: u64, joint: &JointDesc) -> Option<u64>;
    fn update_joint(&mut self, id: u64, joint: &JointDesc);
    fn remove_joint(&mut self, id: u64);
    fn step(&mut self, dt: f64);
    fn state(&self, id: u64) -> BodyState;
    fn contacts(&self) -> usize;
}

pub struct RapierBackend {
    w: PhysicsWorld,
    bodies: HashMap<u64, RigidBodyHandle>,
    joints: HashMap<u64, ImpulseJointHandle>,
    next: u64,
}

impl RapierBackend {
    /// `gravity` is the world's global gravity; SE leaves it at zero and gives every
    /// body its own gravity action instead.
    pub fn new(iterations: usize, gravity: V3) -> Self {
        let mut w = PhysicsWorld::default();
        w.gravity = gravity;
        w.integration_parameters.num_solver_iterations = iterations;
        RapierBackend {
            w,
            bodies: HashMap::new(),
            joints: HashMap::new(),
            next: 1,
        }
    }

    fn joint(j: &JointDesc) -> GenericJoint {
        let (axes, motor) = match j.kind {
            JointKind::Fixed => (JointAxesMask::LOCKED_FIXED_AXES, None),
            JointKind::Hinge { motor } => (JointAxesMask::LOCKED_REVOLUTE_AXES, motor),
        };
        let mut b = GenericJointBuilder::new(axes)
            .local_frame1(Pose::from_parts(j.f1.0, j.f1.1))
            .local_frame2(Pose::from_parts(j.f2.0, j.f2.1))
            .contacts_enabled(false);
        if let Some((velocity, max_torque)) = motor {
            b = b
                .motor_velocity(JointAxis::AngX, velocity, 1.0)
                .motor_max_force(JointAxis::AngX, max_torque);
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
            Geom::Mesh {
                vertices,
                triangles,
            } => ColliderBuilder::trimesh(vertices.clone(), triangles.clone()).ok()?,
        };
        Some(b.position(Pose::from_parts(p.pos, p.rot)))
    }
}

impl Backend for RapierBackend {
    fn add_body(&mut self, d: &BodyDesc) -> u64 {
        let builder = match d.motion {
            Motion::Dynamic => RigidBodyBuilder::dynamic(),
            Motion::Keyframed => RigidBodyBuilder::kinematic_position_based(),
            Motion::Fixed => RigidBodyBuilder::fixed(),
        };
        let mut builder = builder
            .pose(Pose::from_parts(d.pos, d.rot))
            .linvel(d.lin_vel)
            .angvel(d.ang_vel)
            .linear_damping(d.linear_damping)
            .angular_damping(d.angular_damping);
        if d.motion == Motion::Dynamic && d.mass > 0.0 {
            let inertia = d.inertia.max(V3::splat(1e-6));
            builder =
                builder.additional_mass_properties(MassProperties::new(d.com, d.mass, inertia));
        }
        let handle = self.w.bodies.insert(builder);
        let groups = InteractionGroups::new(
            Group::from_bits_truncate(1 << d.layer),
            Group::from_bits_truncate(d.layer_mask),
            InteractionTestMode::And,
        );
        // Convex pieces go into one compound collider (its own BVH, like Havok's grid
        // shape): a collider per block piece costs 3 to 30 times the step time.
        let mut parts = vec![];
        let mut singles = vec![];
        for p in &d.prims {
            if let Some(c) = Self::collider(p) {
                match p.geom {
                    Geom::Mesh { .. } => singles.push(c),
                    _ => parts.push((c.position, c.shape)),
                }
            }
        }
        if parts.len() == 1 {
            let (pos, shape) = parts.pop().unwrap();
            singles.push(ColliderBuilder::new(shape).position(pos));
        } else if !parts.is_empty() {
            singles.push(ColliderBuilder::compound(parts));
        }
        for c in singles {
            let c = c
                .density(0.0)
                .friction(d.friction)
                .restitution(d.restitution)
                .collision_groups(groups);
            self.w
                .colliders
                .insert_with_parent(c, handle, &mut self.w.bodies);
        }
        let id = self.next;
        self.next += 1;
        self.bodies.insert(id, handle);
        id
    }

    fn remove_body(&mut self, id: u64) {
        if let Some(h) = self.bodies.remove(&id) {
            let w = &mut self.w;
            w.bodies.remove(
                h,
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
        if let Some(b) = self.bodies.get(&id).and_then(|h| self.w.bodies.get_mut(*h)) {
            if b.is_kinematic() {
                b.set_next_kinematic_position(Pose::from_parts(pos, rot));
            }
            b.set_position(Pose::from_parts(pos, rot), true);
        }
    }

    fn set_velocity(&mut self, id: u64, lin: V3, ang: V3) {
        if let Some(b) = self.bodies.get(&id).and_then(|h| self.w.bodies.get_mut(*h)) {
            b.set_linvel(lin, true);
            b.set_angvel(ang, true);
        }
    }

    fn apply_impulse(&mut self, id: u64, impulse: V3, point: Option<V3>) {
        if let Some(b) = self.bodies.get(&id).and_then(|h| self.w.bodies.get_mut(*h)) {
            match point {
                Some(p) => b.apply_impulse_at_point(impulse, p, true),
                None => b.apply_impulse(impulse, true),
            }
        }
    }

    fn apply_angular_impulse(&mut self, id: u64, impulse: V3) {
        if let Some(b) = self.bodies.get(&id).and_then(|h| self.w.bodies.get_mut(*h)) {
            b.apply_torque_impulse(impulse, true);
        }
    }

    fn add_force(&mut self, id: u64, force: V3) {
        if let Some(b) = self.bodies.get(&id).and_then(|h| self.w.bodies.get_mut(*h)) {
            b.add_force(force, true);
        }
    }

    fn add_joint(&mut self, a: u64, b: u64, j: &JointDesc) -> Option<u64> {
        let (a, b) = (*self.bodies.get(&a)?, *self.bodies.get(&b)?);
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
            .and_then(|h| self.w.impulse_joints.get_mut(*h, true))
        {
            joint.data = Self::joint(j);
        }
    }

    fn remove_joint(&mut self, id: u64) {
        if let Some(h) = self.joints.remove(&id) {
            self.w.impulse_joints.remove(h, true);
        }
    }

    fn step(&mut self, dt: f64) {
        self.w.integration_parameters.dt = dt;
        self.w.step();
        for (_, b) in self.w.bodies.iter_mut() {
            b.reset_forces(false);
        }
    }

    fn state(&self, id: u64) -> BodyState {
        match self.bodies.get(&id).and_then(|h| self.w.bodies.get(*h)) {
            Some(b) => BodyState {
                pos: b.translation(),
                rot: *b.rotation(),
                lin_vel: b.linvel(),
                ang_vel: b.angvel(),
            },
            None => BodyState::default(),
        }
    }

    fn contacts(&self) -> usize {
        self.w
            .narrow_phase
            .contact_pairs()
            .filter(|p| p.has_any_active_contact())
            .count()
    }
}
