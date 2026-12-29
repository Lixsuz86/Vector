# Vectors 3D Public API

This document is the English reference for the stable 3D public API in
`include/vectors/`. All public headers carry English Doxygen comments; this
guide summarizes the contracts, units, lifetime rules and error handling that
users can rely on. The physics core depends only on the C++20 standard
library; file and render helpers live outside the core. The 2D API is described
in [`API_2D.md`](API_2D.md).

## Conventions

- **Units:** metres (`m`), kilograms (`kg`), seconds (`s`), radians (`rad`).
  Forces are newtons (`N`), torques are newton-metres (`N*m`).
- **Scalar type:** `using Real = float;` (`vectors/math/real.hpp`). Comparisons
  use named tolerances (`IsNearlyEqual`, `IsNearlyZero`), never `==`.
- **Space:** right-handed, `+Y` up. Positive angles are counter-clockwise when
  looking from the positive axis towards the origin. Default gravity is
  `(0, -9.81, 0) m/s^2` (`kDefaultGravity3`).
- **Time:** fixed positive finite step `World3::Step(fixedDt)`; the core never
  reads wall-clock time. Anti-tunnelling uses translational CCD.
- **Determinism:** bodies, joints, pairs and events are processed in stable
  slot order; the hot path allocates no heap memory after warm-up.

## Math and transforms

`vectors/math/` provides `Vec3`, `Mat3`, `Quat`, `Transform3`, `AABB3` and
`OrthonormalBasis3` in headers with matching names. `Quat` composes as
Hamilton product (`q1 * q2` applies `q2` first) and rotates vectors with
`Rotate`; `Transform3` stores rotation and translation as `Transform3{rotation,
translation}` and transforms points/directions with `TransformPoint` /
`TransformDirection`. `AABB3` stores `min`/`max` and supports `Overlaps`,
`Expand`, `Contains` and `Center`/`Extents` helpers.

## Shapes and mass properties

**`vectors/collision/shapes3d.hpp`:**

- `Sphere` (radius > `kShape3LengthTolerance`), `Box3` (positive half extents),
  `Capsule` (radius > tolerance, half height >= 0, local Y axis) and
  `ConvexHull` (up to `kMaxHullVertices = 32` vertices and
  `kMaxHullFaces = 64` outward triangular faces). Construct through
  `MakeSphere`, `MakeBox3`, `MakeCapsule` and `MakeConvexHull(std::span<const
  Vec3>)`; each returns `Shape3Result` with an explicit `Shape3Error`.
- `Shape3` is a value-type container (`Shape3Type` tag plus inline shape data).
  `IsValidShape3` validates geometry; `Shape3ErrorName` maps errors to text.
- `ComputeWorldAabb(shape, transform)` returns the tight world AABB;
  `SupportPoint(shape, [transform,] direction)` returns the farthest point in
  local or world space.
- `vectors/collision/mass_properties3d.hpp` provides
  `ComputeMassProperties(shape, density)` -> `MassProperties3Result` with mass,
  center of mass and local 3x3 inertia tensor about the center of mass.
  Non-positive or non-finite density is rejected with `InvalidDensity`.

## Collision queries and manifolds

**`vectors/collision/narrowphase3d.hpp`:**

- `Collide(shapeA, transformA, shapeB, transformB)` returns a
  `ContactManifold3` (at most `kMaxManifoldPoints3 = 4` points). The normal
  always points from A to B; penetration is non-negative in metres; contact
  points are in world space and feature ids are deterministic. Swapping A and B
  flips the normal while preserving depth, points and iteration diagnostics.
  Invalid shapes or non-finite transforms return an empty manifold.
- `CollideDetailed(...)` additionally reports `NarrowphasePath3`
  (`Analytic` fast paths or `GjkEpa`), GJK/EPA iteration counts and an
  `epaHitIterationCap` flag. Iteration caps are `kGjkMaxIterations = 32`,
  `kEpaMaxIterations = 160`, tolerance `kGjkEpaTolerance = 1e-5`.
- `vectors/collision/contact_manifold3d.hpp` defines `ContactPoint3`,
  `ContactManifold3`, `FeatureKind3` (`Vertex`/`Edge`/`Face`) and
  `PackFeature3`/`FeatureKind3Of`/`FeatureIndex3Of`.

**`vectors/collision/broadphase3.hpp`** provides the deterministic 3D
sweep-and-prune broadphase used by `World3` and available for custom pipelines.

## Bodies and world

**`vectors/dynamics/body_type.hpp`:**

```cpp
enum class BodyType : std::uint8_t { Static, Dynamic, Kinematic };
enum class MotionQuality : std::uint8_t { Discrete, Continuous };
```

`MotionQuality` is shared by 2D and 3D bodies. `Discrete` integrates without a
sweep and can tunnel at high speed. `Continuous` performs a translational swept
time-of-impact test so the earliest impact of a step is reached without passing
through; rotation is still integrated, and rotational tunneling is not covered
in v1.0. Continuous mode has no effect on static or sleeping bodies.

**`vectors/dynamics/body3.hpp`:**

- `Body3Def` describes a body: `type`, `Shape3`, `Transform3`, linear/angular
  velocity, positive `density` (kg/m^3), `Material`, linear/angular damping,
  `CollisionFilter`, `MotionQuality` (default `Discrete`) and `isSensor`.
- `Body3` is the live state owned by `World3`: `id`, type, shape, material,
  transform, velocities, damping, density, mass/inverse mass, center of mass,
  local `inertia`/`inverseInertia`, world `inverseInertiaWorld`, accumulated
  `force`/`torque`, filter, motion quality, sensor flag, `awake` and `active`.
  Inactive slots in `World3::Bodies()` must be skipped.
- `World3::AddBody` validates the definition and returns `Body3Result`
  (`Body3Error`: `None`, `InvalidShape`, `InvalidMaterial`, `InvalidDensity`,
  `InvalidDamping`, `InvalidTransform`, `InvalidVelocity`, `HandleExhausted`).
  Static/kinematic bodies report zero inverse mass and inertia; dynamic bodies
  start awake.

**`vectors/world/world3.hpp` — `World3`:**

- Construction/move: default-constructible, non-copyable, movable.
- Gravity: `SetGravity(Vec3)` (finite components only), `Gravity()`.
- Bodies: `AddBody`, `RemoveBody` (removes attached joints and cached contact
  data; wakes affected dynamic bodies), `ContainsBody`, `BodyCount`, `GetBody`.
  Pointers returned by `GetBody`/`GetJoint` are invalidated by `AddBody` or
  `AddJoint`.
- State setters (wake dynamic bodies where noted): `SetTransform`,
  `SetLinearVelocity`, `SetAngularVelocity`, `SetMaterial`, `SetFilter`,
  `SetSensor`, `SetMotionQuality`, `SetBodyAwake` (forces sleep zeroing
  velocities/forces; non-dynamic handles return false).
- Forces/impulses: `ApplyForce`, `ApplyTorque` accumulate until the end of the
  next `Step`; `ApplyLinearImpulse`, `ApplyAngularImpulse` and
  `ApplyImpulseAtPoint` apply instantaneous impulses in world space and wake
  sleeping bodies. Dynamic bodies only; invalid/stale handles return false.
- Joints: `AddBallSocketJoint`, `AddHingeJoint`, `AddSliderJoint`,
  `AddDistanceJoint`, `AddFixedJoint` return `Joint3Result` (`Joint3Error`:
  `None`, `InvalidBody`, `SameBody`, `InvalidParameter`, `HandleExhausted`);
  `RemoveJoint`, `ContainsJoint`, `JointCount`, `GetJoint`, `Joints()`.
  Creating or removing a joint wakes dynamic endpoints. Joint creation sets
  default warm-start data and `collideConnected = false` excludes contacts
  between the connected bodies.
- Step: `Step(fixedDt)` advances the simulation by a positive finite step and
  returns false without mutating the world for invalid `dt`.
- Queries: `Stats()`, `Bodies()`, `Contacts()` (non-sensor manifolds from the
  last successful `Step`), `ContactEvents()` (deterministic `Begin`/`End`
  events ordered by `(bodyA index, bodyB index)` with `bodyA index < bodyB
  index`; sensor contacts report events without response), `RayCast(origin,
  direction, maxDistance, outHit)` (nearest hit; ties favor the lower body
  slot; origin inside a shape hits at distance 0), `QueryAabb(region)` (active
  overlapping bodies in slot order; invalid regions return an empty list).
- Debug drawing: `DrawDebug(const DebugDraw3&, const DebugDrawOptions3& = {})`
  emits render-independent lines/points in deterministic order (bodies, then
  joints, then last-step contacts). `DebugDraw3` callbacks receive value types
  only and must not throw; the core never allocates for drawing.
- Contact contract: manifold normal always points from `bodyA` to `bodyB`
  (`bodyA` is the lower slot index in `World3` contacts); penetration is
  positive; contact points are in world space. `ContactView3` stores the two
  `BodyId`s and the `ContactManifold3`.

## 3D joints

**`vectors/constraints/joints3d.hpp`:**

- `BallSocketJoint3Def`: pins two local anchors at a shared world point.
- `HingeJoint3Def`: pins anchors and allows rotation about body A's local axis;
  angle is relative to the creation orientation, wraps to `[-pi, pi]`, and
  positive angles rotate body B counter-clockwise about the world hinge axis.
  Optional limits (`lowerAngle`/`upperAngle` rad) and motor (`motorSpeed`
  rad/s, `maxMotorTorque` N*m).
- `SliderJoint3Def`: translation along body A's local axis with relative
  rotation locked; optional translation limits (m) and motor (`motorSpeed`
  m/s, `maxMotorForce` N).
- `DistanceJoint3Def`: keeps local anchors at a fixed rigid `length` (m, must
  be finite and positive; smallest `kMinDistanceJoint3Length = 1e-4`).
- `FixedJoint3Def`: locks anchors together and removes relative rotation.
- All definitions carry `collideConnected` (default false). Axes must be
  non-zero with length at least `kMinJoint3AxisLength = 1e-6` and are
  normalized on creation. `Joint3View` exposes `id`, `type`, endpoints,
  `collideConnected` and world-space anchors.

## Solver and sleep contract

`World3::Step` integrates forces, rebuilds the 3D sweep-and-prune broadphase,
runs narrowphase with filtering/sensor/`collideConnected` exclusion, solves
awake islands with sequential impulses and warm starting (contacts and joints),
computes the global CCD fraction for moving continuous bodies, integrates
transforms, applies split-impulse contact position correction, updates island
sleep state and emits begin/end events. Contacts use two perpendicular tangent
axes and a Coulomb friction pyramid (each tangent impulse is clamped
independently to `mu * normalImpulse`); the normal impulse variants are tuned by
`kVelocityIterations3D = 40`, `kPositionIterations = 8`,
`kRestitutionVelocityThreshold = 1.0 m/s` and `kLinearSlop = 0.002 m`
(`vectors/world/world_common.hpp`). If every dynamic body sleeps and no
kinematic body exists, `Step` returns early without broadphase, narrowphase or
solver work. Dynamic islands sleep after `kTimeToSleep = 0.5 s` below
`kLinearSleepTolerance = 0.02 m/s` and `kAngularSleepTolerance = 0.05 rad/s`.

`WorldStats` exposes `bodyCount`, `awakeBodies`, `sleepingBodies`,
`broadphasePairs`, `narrowphasePairs`, `contactConstraints`,
`solvedContactConstraints` and `solverIterations`; collecting stats never
allocates.

## 3D CCD limitations (v1.0)

- Sweeps cover linear/translational motion of convex shapes (sphere, box,
  capsule, convex hull) against static, kinematic and dynamic targets,
  including rotated thin obstacles.
- Rotation is integrated by the clamped fraction, but **rotational tunneling is
  not detected**: a thin fast-spinning body's extremities may pass through an
  obstacle within one step. Full rotational CCD is listed as post-v1.0 work in
  `docs/ROADMAP.md`; see also [`ADR-008`](adr/0008-3d-continuous-collision.md).
- When any continuous impact is predicted, all moving bodies are advanced by
  the earliest impact fraction for that step; the actual contact impulse is
  resolved by the next step's normal narrowphase and solver.

## Version

`vectors/version.hpp` exposes `kVersionMajor`, `kVersionMinor`,
`kVersionPatch` and `VersionString()`. Version `1.0.0` is the first stable
release covering both 2D and 3D APIs.
