# Vectors 2D Public API

This document is the English reference for the stable 2D public API in
`include/vectors/`. All public headers carry English Doxygen comments; this
guide summarizes the contracts, units, lifetime rules and error handling that
users can rely on. The physics core depends only on the C++20 standard
library; file and render helpers live outside the core.

## Conventions

- **Units:** metres (`m`), kilograms (`kg`), seconds (`s`), radians (`rad`).
  Forces are newtons (`N`), torques are newton-metres (`N*m`).
- **Scalar type:** `using Real = float;` (`vectors/math/real.hpp`). Comparisons
  use named tolerances (`IsNearlyEqual`, `IsNearlyZero`), never `==`.
- **Space:** the 2D world is the XY plane, `+Y` up, `+Z` towards the viewer;
  positive angles and torques are counter-clockwise. Default gravity is
  `(0, -9.81) m/s^2`.
- **Time:** fixed positive finite step `World::Step(fixedDt)`; the core never
  reads wall-clock time. Anti-tunnelling uses translational CCD.
- **Determinism:** bodies, joints, pairs and events are processed in stable
  slot order; the hot path allocates no heap memory and uses no exceptions,
  RTTI or virtual calls.
- **Error handling:** setup APIs validate input and return explicit result
  types; `VECTORS_ASSERT` catches programming-contract violations in debug.

## Headers at a glance

| Header | Contents |
|---|---|
| `vectors/version.hpp` | Library semantic version constants. |
| `vectors/math/real.hpp` | `Real`, mathematical constants and tolerance helpers. |
| `vectors/math/vec2.hpp` | `Vec2` and 2D vector algebra. |
| `vectors/math/rot2.hpp` | `Rot2` rotation (cosine/sine pair). |
| `vectors/math/transform2.hpp` | `Transform2` rigid transform. |
| `vectors/math/aabb2.hpp` | `AABB2` axis-aligned bounds. |
| `vectors/core/handle.hpp`, `vectors/core/ids.hpp` | Generational handles and `BodyId`/`ShapeId`/`JointId`. |
| `vectors/collision/shapes.hpp` | `Shape`, `Circle`, `Box`, `ConvexPolygon`, makers and validation. |
| `vectors/collision/collision_filter.hpp` | Category/mask/group collision filtering. |
| `vectors/collision/contact_manifold.hpp` | `ContactPoint`, `ContactManifold` and feature ids. |
| `vectors/collision/mass_properties.hpp` | Analytic 2D mass, centroid and inertia. |
| `vectors/collision/narrowphase.hpp` | `Collide` for validated shape pairs. |
| `vectors/collision/broadphase.hpp` | Sweep-and-Prune `Broadphase` (ADR-002). |
| `vectors/dynamics/body.hpp` | `Body`, `BodyDef`, `BodyType`, `MotionQuality`, `BodyResult`. |
| `vectors/dynamics/material.hpp` | `Material` friction/restitution and mixing rules. |
| `vectors/constraints/joints.hpp` | Joint definitions, results and read-only views. |
| `vectors/world/world.hpp` | `World`, `WorldStats`, contacts, events, queries, snapshot and debug draw entry points. |
| `vectors/world/snapshot.hpp` | Snapshot version, error codes and load result. |
| `vectors/world/debug_draw.hpp` | Render-independent `DebugDraw` callback and options. |

## Math, handles and geometry

### `Real`, `Vec2`, `Rot2`, `Transform2`, `AABB2`

`Real` is `float`. Vector operations include dot/cross, length, normalisation,
rotation and component-wise arithmetic. `Rot2` stores a unit cosine/sine pair:
use `Rot2::FromAngle(angle)` for construction and `Rot2::FromCosSin(cos, sin)`
when restoring an exact serialized rotation (no trigonometric round-trip).
`Transform2` combines `Rot2` and a translation with `TransformPoint`,
`InverseTransformPoint` and composition. `AABB2` stores `min`/`max` corners and
supports `Overlaps`, expansion and merging.

### Handles

`BodyId`, `ShapeId` and `JointId` are strongly typed generational handles
(`Handle<Tag>`). A default-constructed handle is invalid. `FromParts(index,
generation)` builds one, `Index()`/`Generation()`/`Value()` inspect it.
`HandlePool<Tag>` recycles slots and bumps the generation so stale handles do
not resolve to newly added objects.

### Shapes

`Shape` is a validated tagged value containing a `Circle`, `Box` or
`ConvexPolygon` (inline storage, up to `kMaxPolygonVertices = 32` vertices).
Build shapes with `MakeCircle(radius)`, `MakeBox(halfWidth, halfHeight)` or
`MakePolygon(vertices)`; each returns a `ShapeResult` with an explicit
`ShapeError` (`None`, `NonFiniteValue`, `InvalidRadius`, `InvalidHalfExtents`,
`InvalidDensity`, `TooFewVertices`, `TooManyVertices`, `DegeneratePolygon`,
`NonConvexPolygon`). Clockwise polygons are reversed to counter-clockwise;
degenerate or non-convex input is rejected. `IsValidShape` checks an existing
shape, and `ComputeWorldAabb(shape, transform)` returns its world bounds.
`ComputeMassProperties(shape, density)` returns analytic mass, centroid and
polar inertia in `MassPropertiesResult` and rejects non-positive or non-finite
density.

## Collision pipeline

### Broadphase

`Broadphase` is a deterministic Sweep-and-Prune structure (ADR-002):

```cpp
vectors::Broadphase broadphase;
broadphase.Reserve(bodyCount);
broadphase.AddProxy(id, worldAabb);
broadphase.ComputePairs(pairs); // std::vector<PairKey>, sorted deterministic
broadphase.RemoveProxy(id);
broadphase.Clear();
```

`PairKey` orders the two proxy ids (`first < second`). `ComputePairs` clears
and fills the caller's `outPairs` with overlapping pairs in canonical
deterministic order (including touching boundaries), independent of proxy
insertion order. `UpdateProxy(id, aabb)`, `ProxyCount()`, `ContainsProxy(id)`
and `Clear()` inspect or update proxies; `Reserve(proxyCount)` reserves storage
and `ComputePairs` does not allocate its internal scratch buffer after
reservation.

### Narrowphase

`Collide(shapeA, transformA, shapeB, transformB)` returns a `ContactManifold`
with at most two contact points (3D will allow four). The manifold normal
always points from A to B; penetration depth is non-negative; contact points
are in world space; swapping A and B flips the normal and keeps depth and
feature ids deterministic. Shapes are validated inside the public `Collide`.
The world hot path uses internal trusted variants after validation.

### Filtering

`CollisionFilter` contains `categoryBits`, `maskBits` and `groupIndex`. Two
bodies collide only if category/mask bits match on both sides and the group
rule does not exclude them. Sensors generate begin/end events but no contact
constraints or impulses.

## Bodies, materials and the world

### `BodyDef` and `Body`

`BodyType` is `Static`, `Dynamic` or `Kinematic`. `MotionQuality` is
`Discrete` (default) or `Continuous`. `BodyDef` fields are `type`, `shape`,
`transform`, `linearVelocity`, `angularVelocity`, `density` (positive,
uniform area density in kg/m²), `material`, `linearDamping`, `angularDamping`,
`filter`, `isSensor` and `motionQuality`. `World::AddBody(def)` validates
shape, material, density, damping, transform and velocity; failure returns a
`BodyResult` with `BodyError` (`InvalidShape`, `InvalidMaterial`,
`InvalidDensity`, `InvalidDamping`, `InvalidTransform`, `InvalidVelocity`,
`HandleExhausted`) and does not mutate the world. Dynamic bodies start awake;
sleeping is driven by island thresholds (`kLinearSleepTolerance`,
`kAngularSleepTolerance`, `kTimeToSleep`).

Live `Body` values in `World::Bodies()` carry their `BodyId`, `shape`,
`transform`, velocities, accumulated `force`/`torque`, `material`, `filter`,
type, `awake`/`active` flags and motion quality. Inactive slots (removed bodies)
must be skipped. `GetBody(id)` returns `nullptr` for invalid/stale handles;
returned pointers are invalidated by `AddBody`.

### `Material`

`Material` stores `friction >= 0` and `restitution` in `[0, 1]`. Default mixing
is `max(a.restitution, b.restitution)` and `sqrt(a.friction * b.friction)`;
changing this requires an ADR.

### `World` lifecycle and forces

```cpp
vectors::World world;
world.SetGravity(vectors::Vec2{0.0F, -9.81F});
auto body = world.AddBody(def);
world.ApplyForce(body.id, vectors::Vec2{0.0F, 20.0F});
world.ApplyTorque(body.id, 1.0F);
world.ApplyLinearImpulse(body.id, vectors::Vec2{0.0F, 1.0F});
world.ApplyAngularImpulse(body.id, 0.2F);
world.ApplyImpulseAtPoint(body.id, impulse, worldPoint);
world.Step(1.0F / 60.0F);
```

Forces and torques accumulate until the end of the next `Step` and are then
cleared; persistent forces must be re-applied every step. Damping defaults to
zero and is separate from friction. `SetTransform`, `SetLinearVelocity`,
`SetAngularVelocity`, `SetMaterial`, `SetFilter`, `SetSensor`,
`SetMotionQuality` and `SetBodyAwake` validate handles, update the body and
wake dynamic bodies as documented. `RemoveBody(id)` removes the body, its
joints and cached pairs and returns false for unknown/stale handles.

`World::Step(fixedDt)` rejects non-positive or non-finite `dt` without
mutating the world. The step order is: integrate forces, translational CCD,
broadphase/narrowphase, island setup, sequential-impulse velocity solve with
warm starting and Coulomb friction, integrate transforms, split-impulse
position correction, sleep update, warm-start cache save and deterministic
contact event emission. If every dynamic body is asleep and no kinematic body
exists, the step exits early with zero solver work.

### Stats, contacts and events

`World::Stats()` returns `WorldStats` (no allocation):

- `bodyCount`, `awakeBodies`, `sleepingBodies`
- `broadphasePairs`, `narrowphasePairs`
- `contactConstraints`, `solvedContactConstraints`, `solverIterations`

`World::Contacts()` returns non-sensor `ContactView` manifolds from the most
recent successful step. `World::ContactEvents()` returns deterministic `Begin`
and `End` events ordered by `(bodyA slot, bodyB slot)`; `isSensor` marks
sensor overlaps. `World::Bodies()` and `World::Joints()` return stable slot
order spans.

### Joints

Definitions: `DistanceJointDef`, `RevoluteJointDef` (optional angular limit
and motor), `PrismaticJointDef` (axis, optional translation limit and motor) and
`WeldJointDef`. Common fields are `bodyA`, `bodyB`, local anchors and
`collideConnected` (default `false`, meaning connected bodies do not collide).
Add with `AddDistanceJoint`, `AddRevoluteJoint`, `AddPrismaticJoint` and
`AddWeldJoint`; each returns `JointResult` with `JointError` (`InvalidBody`,
`SameBody`, `InvalidParameter`, `HandleExhausted`) and leaves the world
unchanged on error. Joint creation wakes dynamic endpoint bodies.
`RemoveJoint(id)`, `ContainsJoint(id)`, `JointCount()`, `GetJoint(id)` and
`Joints()` inspect or remove joints; `JointView` exposes type, endpoints,
`collideConnected` and world-space anchors for debug drawing. Joint velocity
solving uses Baumgarte stabilization with `kJointBaumgarte` and correction
limits; warm starting reuses accumulated impulses.

### Queries

- `RayCast(origin, direction, maxDistance, outHit)` returns the nearest
  non-sensor hit in `RayCastHit{body, point, normal, distance}`; ties favour the
  lower body slot. Invalid input or no hit returns false without mutation.
- `QueryAabb(region)` returns active bodies whose world AABB overlaps `region`
  in slot order; invalid (non-finite or inverted) regions return empty.

## Snapshots and deterministic replay

`World::SaveSnapshot()` serializes the complete simulation state into a
versioned little-endian binary buffer: gravity, body slot table (generations,
free list, alive flags), every field of live bodies, sleep timers, joint slot
table and definitions, accumulated joint impulses, previous touching pairs and
warm-start cache entries. Transient contacts, events, constraints, broadphase
pairs and stats are excluded. The buffer carries the `VECTSNAP` magic, format
version (`kSnapshotFormatVersion = 1`), flags and a trailing FNV-1a checksum.

`World::LoadSnapshot(std::span<const std::uint8_t>)` returns
`SnapshotLoadResult{SnapshotError}` and never mutates the world on failure:

| `SnapshotError` | Meaning |
|---|---|
| `None` | Loaded successfully; stats, joint views and reservations were rebuilt. |
| `InvalidFormat` | Wrong magic, unsupported flags or trailing bytes. |
| `UnsupportedVersion` | Format version is not `kSnapshotFormatVersion`. |
| `TruncatedData` | Buffer ended before the declared structure was complete. |
| `InvalidData` | Checksum mismatch or structurally invalid field/slot reference. |

Loading a snapshot into any world replaces its state; resaving produces
bit-identical bytes, and stepping original and restored worlds in lock-step
yields the same `WorldStateHash`. `SnapshotErrorName(error)` returns a static
English description.

File I/O is intentionally outside the core: `tools/snapshot_io.hpp`
(link `Vectors::tools`) provides `SaveSnapshotFile(world, path)` and
`LoadSnapshotFile(world, path)` with `SnapshotIoError` (`OpenFailed`,
`ReadFailed`, `WriteFailed`, `FileTooLarge`, `InvalidSnapshot`), a 64 MiB size
limit and core `SnapshotError` forwarding.

## Debug drawing

`World::DrawDebug(const DebugDraw&, const DebugDrawOptions& = {}) const noexcept`
emits render-independent geometry through two callbacks in `DebugDraw`:
`line(userData, from, to, color)` and `point(userData, position, size, color)`.
Colors are packed `0xRRGGBBAA` values with defaults in
`kDebugColorShapeDynamic`, `kDebugColorShapeSleeping`, `kDebugColorShapeStatic`,
`kDebugColorShapeKinematic`, `kDebugColorAabb`, `kDebugColorContactPoint`,
`kDebugColorContactNormal`, `kDebugColorJoint`, `kDebugColorJointAnchor`,
`kDebugColorVelocity` and `kDebugColorCenterOfMass`.

Emission order is deterministic: bodies in slot order (shape outline, AABB,
velocity, center of mass), live joints in slot order (anchor line, anchor
crosses), then last-step contacts (point crosses and normals). `DebugDrawOptions`
selects `shapes`, `aabbs`, `contacts`, `contactNormals`, `velocities`, `joints`,
`centerOfMass` and `sleepState`, and sets `circleSegments` (clamped 3–256),
`contactNormalLength`, `velocityScale` and `markerSize` in metres/appropriate
units. Missing callbacks are no-ops; the core performs no rendering or
platform calls and allocates nothing itself.

## Versioning and stability

`vectors::kVersionMajor`, `kVersionMinor`, `kVersionPatch` and
`VersionString()` report the library version. The 2D API above is the stable
M2 surface; 3D types (`Vec3`, `Quat`, `Transform3`, 3D shapes) are introduced
only in Phase 7 and do not replace or rewrite the 2D algorithms.
