# Vendored crates

`rapier3d-f64` is Rapier 0.36.1 from crates.io (https://github.com/dimforge/rapier,
Apache-2.0, see its `Cargo.toml`), patched into the build by `havok-shim/Cargo.toml`
with two changes:

- `src/geometry/narrow_phase/pair_update.rs`: collider pairs with a contact
  modification hook use contact recycling as all others do. Upstream turns recycling
  off for hooked pairs, and the shim hooks every pair (contact events, Havok's
  friction, grid seams). Recycled contacts keep what the hook made of them at the last
  full update, which is what the shim needs.
- `ImpulseJoint::step_impulses`: a joint's impulses summed over all substeps of the
  last step (`impulses` holds the last substep's only). Each joint row carries
  `step_impulse` from substep to substep (`joint_velocity_constraint.rs`,
  `joint_constraint_builder.rs`, `joint_constraint_helper.rs`, `impulse_joint.rs`,
  `impulse_joint_set.rs`). Havok breaks a breakable constraint on its impulse in a step,
  and a load applied before the step (the game applies thruster forces as impulses)
  only shows in the first substep.

When updating Rapier, copy the new release's `src`, `Cargo.toml`, `Cargo.toml.orig` and
`README.md` here and make the same changes again.
