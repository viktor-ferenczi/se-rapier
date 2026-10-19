# havok-shim: Havok.dll's C ABI on Rapier

Research prototype for SE1-0056. It builds a `libHavok.so` that exports every function
of the `Havok.dll` C ABI the game's `HavokWrapper` calls (864, generated from the same
declarations as linux-native-wrappers' `Havok.cpp`), so LinuxCompat loads it in place
of the PE-loader wrapper. The physics behind it is Rapier (`rapier3d-f64` 0.36.1).
Not a plugin yet: for a test, swap the built library into an isolated instance's
LinuxCompat `Bin` folder.

```bash
python3 gen_stubs.py <linux-native-wrappers>/src/Havok.cpp   # after adding or removing exports,
cargo fmt                                                   # then format src/generated.rs
cargo build --release                                       # target/release/libHavok.so
cargo build --profile profiling                             # same code with debug info
python3 check_exports.py target/release/libHavok.so          # exports match src/
```

The release profile uses fat LTO, one codegen unit and no debug info, and
`.cargo/config.toml` sets the CPU baseline to `x86-64-v2` (SSE4.2), so local builds
match the released ones.

Setting `HAVOK_SHIM_DEBUG` (to any value) logs body creation and motion type changes to
stderr. `HAVOK_SHIM_TRACE=<n>` logs the first n calls of each traced export (velocity,
force, impulse, mass and gravity setters) with their arguments.
`HAVOK_SHIM_SLEEP_DEBUG=<seconds>` logs every awake dynamic body that often: its speeds,
sleep timer, contacts, and how often its sleep timer went back to zero between steps
(the game's calls) and inside them (Rapier's stillness check).

## Engine parameters

Each parameter has a default and a valid range (`src/params.rs`). An environment variable
overrides the default; `HavokShimSetParam(name, value)` sets one at run time (the plugins
do it from their settings before a world loads) and refuses a value out of range, and
`HavokShimParams()` lists the values in effect. Each new world logs them.


| Variable | Default | What it does |
|---|---|---|
| `HAVOK_SHIM_GRID_FRICTION` | 1.1 | Friction factor between non-voxel bodies (Havok's grids hold on a 28 degree grid ramp) |
| `HAVOK_SHIM_VOXEL_SPEED_FRICTION` | 0.35 | On voxels, sliding friction grows by this per m/s of speed (at most 3 times): Havok's terrain brakes fast grids |
| `HAVOK_SHIM_SLEEP_SPEED` | 0.1 | Bodies slower than this (m/s at their farthest point) for `HAVOK_SHIM_SLEEP_SECONDS` fall asleep; negative: never |
| `HAVOK_SHIM_SLEEP_SECONDS` | 1.0 | See above |
| `HAVOK_SHIM_BREAK_CAP` | 2 | Impulse cap at the break-off limit (a contact that would break is dropped for the step and the limit's impulse applied instead, as Havok clips it): 2 on an impact's first step, 1 on every step, 0 off |
| `HAVOK_SHIM_WHEEL_STIFFNESS` | 310000 | Suspension spring stiffness per unit of the game's suspension strength and of effective mass (a 1500 kg corner sags 3 cm at strength 0.005, as in Havok) |
| `HAVOK_SHIM_WHEEL_DAMPING` | 600 | Suspension damping per unit of the game's damping and of effective mass |
| `HAVOK_SHIM_WHEEL_FRICTION` | 0.45 | Factor on a wheel contact's combined friction (a rover accelerates and turns as Havok's at the game's wheel friction settings 0.1 to 0.5) |
| `HAVOK_SHIM_WHEEL_SOFTNESS` | 60 | Natural frequency (Hz) of the wheel joints' locked axes; Rapier's default corrects a joint error in one substep, and a wheel steered at once then spins the vehicle |
| `HAVOK_SHIM_MOTOR_GAIN` | 1e6 | Gain of the velocity motors (rotors, braking, axle friction); Rapier's motor gives way under a steady load in proportion to 1/gain, where Havok's holds up to its maximum force (at 1000 a braked bench vehicle crept 0.008 m/s, a parked one on a 3 degree slope 0.010 m/s) |
| `HAVOK_SHIM_AXLE_FRICTION` | 1 | Factor on a wheel's axle friction torque (MyMotorSuspension's axle friction) |
| `HAVOK_SHIM_BREAK_POINTS` | 1 | Contact points a break-off parts callback reports, the deepest first; the game deforms the grid at each |

## Build and release

`.github/workflows/havok-shim.yml` builds `libHavok.so` and a Windows `libHavok.dll`
(cross-built with MinGW-w64, `x86_64-pc-windows-gnu`) on one Ubuntu runner, checks
their exports with `check_exports.py`, runs the ABI bench scenes against the Linux
library (`native/abi-bench/check.py`: the expected outputs in `native/abi-bench/expected`,
regenerated with `--update` after a change compared with Havok on a machine with the game)
and packs both libraries into `havok-shim-<version>.zip`. The RapierPhysics plugins load
the library from their folder (or `RAPIER_SHIM`) in place of Havok, `libHavok.dll` as
`Havok.dll` on Windows.

The version is the resolved `rapier3d-f64` version from `Cargo.lock` plus a build
number: `0.36.1.1`, `0.36.1.2`, ... Each push to `main` publishes the next one as a
release; the number is one more than the highest `v0.36.1.N` tag and starts again at 1
when Rapier changes. A pull request that is ready for review gets a draft release
`v<next>-pr.<number>`, replaced on every push and deleted when the pull request closes
or goes back to draft. Draft pull requests only build. A manual run is a dry run that
uploads the ZIP as a workflow artifact for 3 days. `HavokShimVersion()` returns the
version string (`<crate version>-dev` for local builds).

## Layout

- `abi.rs`: the value types as HavokWrapper marshals them, stub logging.
- `shapes.rs`: Havok shape objects (box, sphere, capsule, cylinder, convex vertices,
  convex translate and transform, list, BV, static compound, compressed mesh) and the
  mass property computations, plus flattening a shape tree into backend primitives with
  the shape keys contact events report.
- `grid.rs`: Keen's `HkGridShape`, the shape of a cube grid: blocks added and removed by
  cell, and the shape keys and buffers the game reads back.
- `voxels.rs`: Keen's `HkUniformGridShape` of 8 m voxel cells. Its bookkeeping (missing,
  hit and invalidated cells) returns what Havok returns. Before each step the world asks
  the game, through its blocking request handler, for the missing cells that dynamic
  bodies are about to reach, and every non-empty cell becomes a trimesh collider of the
  voxel body.
- `world.rs`: worlds, rigid bodies, construction info, gravity actions, the group
  filter and the step. HavokWrapper reads entity transform,
  rotation, velocities, motion type, island and world straight from native memory;
  `EntityMem` is that layout and `HkEntity_GetFieldOffsets` reports it.
- `contacts.rs`: contact point, collision and contact sound events, contact point
  properties and the break-off util (collision damage). Events for new contact points
  run inside the step from the backend's contact hook, so friction, restitution and
  disabled contacts the game sets there reach the solver in the same step; the others
  run after it. Calls that would change the backend inside the step are queued until
  it ends.
- `character.rs`: `HkCharacterRigidBody`, the player's character: a dynamic body the
  solver doesn't rotate, with Havok's state machine (on ground, jumping, in air, Keen's
  flying state) and the ground check, tuned against the real Havok in the ABI bench
  scene `character`.
- `ragdoll.rs`: physics systems loaded from tagfiles, the character's ragdoll bodies
  and constraints (ragdoll constraints become ball joints with their twist, cone and
  plane limits and friction).
- `constraints.rs`: fixed constraints (connectors, landing gear, pistons with their
  moving pivot) and limited hinges with a velocity motor (rotors) become joints;
  constraint listeners get their added and removed callbacks.
- `tagfile.rs`: `HkShapeLoader_LoadShapesListFromBuffer`, a reader for the Havok
  tagfiles in .mwm models (port of the SE1-0056 spike 3 Python reader). Its test
  (`cargo test`) checks the shape types in the trees of all 1,281 distinct vanilla
  collision files against what the real Havok loads, when the spike 3 cache in
  `~/.se-test/SE1-0056-blobs` exists.
- `backend.rs`: the engine boundary. The ABI layer only calls the `Backend` trait with
  flattened primitives, body descriptions and joint frames, so another engine (Jolt,
  Bullet) is one more implementation of the trait. `RapierBackend` is the only one.
- `generated.rs`: written by `gen_stubs.py`, a stub for every export without a hand
  implementation. A stub logs its first call to stderr and returns zero; stubbed
  `*_Create*` functions return a zeroed block so callers always get a handle.

## State

Works: model collision loading, world creation with the game's solver settings
(iterations times microsteps become Rapier solver iterations), rigid bodies with their
shapes, mass properties, gravity actions and collision layers, the multithreaded step
entry points, fixed, hinge, limited hinge (rotor) and prismatic joints with velocity
motors, breakable and malleable constraints, custom wheels (suspension, steering, axle
friction, the parking brake's angle lock), constraint listeners, voxel collision,
contact events and collision damage with the impulse cap at the break-off limit, the
character controller, the ragdoll, sleeping (deactivation) with the activation
listeners (as in Havok, setting a pose or velocity, an impulse or Activate wakes a
sleeping body but leaves an awake body's sleep timer alone, and a collision filter
change wakes nothing), ray casts, shape casts, penetration queries and phantom callback shapes
(connectors, merge blocks, gravity generators: an enter and a leave per child of a
container, as Havok reports them). Run through the SE1-0172 `havok_bench` (scenes built
the way the game builds them, through the C ABI), it reproduces the standalone Rapier
results; the ABI bench compares it with the real Havok.

Stubbed: the phantom objects (`HkSimpleShapePhantom`, `HkpAabbPhantom`; only a
character proxy the game doesn't use takes one), the shape cast that returns a native
contact point, MOPP shape queries, and every function in
`generated.rs`. Convex transform shapes ignore their scale, which is 1 in every vanilla
model.
