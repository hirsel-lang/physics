# `hirsel.ai/physics`

Pure-Hirsel, cross-architecture deterministic 3D physics engine (`SEM-2` `f32`, `Columns[T]` SoA, `Inline[T, N]`, `Simd[f32, 4]`, `bound bytes 0`) for general-purpose 3D simulation, destructible voxel worlds, characters, vehicles, and ballistics.

## Credits & Attribution

The rigid-body Soft Step solver, contact manifold/solver equations, joint constraints (`TireJoint`, `RevoluteJoint`, `WeldJoint`, `DistanceJoint`), and character plane solver (`b3SolvePlanes` / `b3ClipVector`) are ported directly to pure Hirsel from **Erin Catto's Box3D** (`erincatto/box3d`, commit `c49bcc6`, MIT License). See [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md) for Erin Catto's MIT copyright and permission notice.

Additional algorithmic mechanisms studied from:
- **JoltPhysics** (MIT License) — character stair progress guard, moving-platform inheritance, stance clearance, vehicle anti-roll bars, pitch/roll guard, tracked differential steering;
- **BepuPhysics2** (Apache-2.0 License) — 4-wide SoA bundle packing and branchless tangent cone clamping;
- **parry** (Apache-2.0 License) — canonical voxel shapes for box and hull contacts: exposed voxels merged by their solid-neighbour mask, one narrow phase per shape, and the membership and penetration filters on the shape's contacts;
- **ioq3** — clean-room ground/air movement and multi-plane slide mathematics (no code copied).

## Modules

- `math` — Box3D exact-order `f32` math primitives (`Mat3`, `SymMat2`, `SymMat3`, `Transform`, `Softness`, `b3MakeSoft`, `b3Perp`, `b3IntegrateRotation`, `b3QuatFromExponentialMap`, `b3Invert2/3`, `b3Solve2/3`, `b3SolvePointConstraint`), re-exporting `hirsel.ai/math3d` public geometry types (`Vec2`, `Vec3`, `Quat`, `Aabb`, `Capsule`, `Ray`).
- `shape` — `Sphere`, `Capsule`, `Box` (OBB), `SmallHull` half-edge polyhedra (`make_box_hull`, or `make_convex_hull` from a point cloud: at most 16 corners and 28 faces, coplanar faces merged, Box3D volume-integral mass and inertia; a larger or flat cloud is refused as `TooManyVertices` or `Degenerate`), and the pluggable `StaticWorld` query interface.
- `body` — `Columns[BodySim]`, `List[BodyState]`, `Columns[BodyMeta]` rigid-body storage with one or more solid shapes per body, forces/impulses, islands, and sleeping (each body sleeps once its whole island has rested for every member's `BodyDef.time_to_sleep`, default 0.5 s). A body's lifecycle (free, disabled, awake, sleeping, generation, island) is private; `physics` changes it only through `disable_body`, `enable_body`, `sleep_body`, `wake_body` and `recycle_body`, which keep the broad phase, contact cache and islands consistent. A recycled slot is reused by the next `create_body` with a bumped generation, and `is_current` tells a stale `BodyId` apart.
- `narrowphase` — Sphere/Capsule/Box/SmallHull narrowphase (hull-vs-sphere by exact closest feature, Box3D `b3CollideHullAndSphere`; hull- and box-vs-capsule by `b3CollideHullAndCapsule`, so a capsule lying or standing on a face keeps both ends), SAT + Sutherland-Hodgman + Box3D 4-point manifold reduction (`collide_hulls_unreduced` returns the clip before reduction), and Box3D's GJK distance (`b3ShapeDistance`, on core points with the radii kept apart) and root-finding time of impact (`b3TimeOfImpact`).
- `voxel_collide` — Shape, box and ray queries directly over `hirsel.ai/voxel`'s `32^3` L2→L1→L0 occupancy pyramids at a caller-chosen voxel size: direct chunk lookup in the voxel world, a cheap capsule reject ahead of the exact sphere and capsule narrow phase, canonical voxel shapes for boxes and hulls (each exposed voxel's box grown toward its solid neighbours, the distinct shapes collected in a bounded sorted table that rescans past its last key when full, one unreduced hull clip per shape, and its points kept only where they lie on a voxel of that shape and that voxel alone does not offer a shallower way out, as parry's guard does), a deep exit for a shape the face contacts cannot free (none at all, or the guard dropped points and pushing along the kept ones still leaves it in solid voxels): the shortest translation, along a voxel axis or one of the shape's face normals, that clears every voxel it penetrates, so a resting box's narrow phase count follows the shapes under it and not the patch size; `shape_overlaps_voxels`, a yes/no overlap test by the same rule (`first_overlapping_voxel` also returns the voxel and the narrow phases it ran) that stops at the first solid voxel holding the shape deeper than `LINEAR_SLOP` and never runs the deep exit; O(1) 6-neighbor internal-edge normal clamping (the separation taken along the clamped normal), coplanar 4-point manifold merging that keeps the deepest point, and Amanatides-Woo DDA raycasting. `with_static_world` hands out the `StaticWorld` queries the character, vehicle and projectile steps collide against.
- `contact` — Canonical `u64` contact ordering, open-addressing warm-start cache, and 8-wide SoA `ContactWide8` bundles. The solver kernels are `Simd[f32, 8]` loops over spans of bundles.
- `broadphase` keeps moving and fixed bounds in two `math3d.dynamic_bvh` trees. Physics owns enlargement, candidate lifetimes and filtering. Only pairs whose tight bounds overlap reach collision detection, in slot order.
- `joint` — Box3D `TireJoint`, `RevoluteJoint`, `WeldJoint`, `DistanceJoint` and `SphericalJoint`, warm-started from the last substep and the last tick. `enable_warm_starting` off starts each tick from zero. Spherical joints are solved by Box3D's constraint colors, eight joints at a time: no two joints of a color share a moving body. A `DistanceJoint` is rigid at `length` and ignores its limits unless `enable_spring` is set; then `hertz` above 0 springs it towards `length`, and `enable_limit` holds it between `min_length` and `max_length` (`hertz` 0 with limits is a rope). Bodies held by a revolute, weld, distance or spherical joint sleep as one island and wake when either moves. As in Box3D, changing or switching off a joint does not wake its bodies: call `wake_body`.
- `finalize` — New pose, inertia and bounds of the awake bodies at the end of a step, eight bodies at a time.
- `solver` — Box3D Soft Step substep pipeline (`IntegrateVelocities` → `WarmStart` → `Push` → `IntegratePositions` → `Relax` → `Restitution` → `Finalize` + TOI continuous sweep + island sleeping).
- `character` — Kinematic swept-capsule controller (`b3SolvePlanes`, 4-bump/5-plane slide, stairs with progress check, slope limit (contacts that block a slide down stand as ground, after Jolt `CharacterVirtual`: a V-groove, or a steep lip pinned against a wall or overhang), stance clearance, vaulting, moving-platform tracking, and coyote and jump-buffer jump windows that only the jump decision reads). `step_character` reads every movement tunable from its `CharacterConfig` (speeds, ground acceleration and friction, air control, jump speed, step-up, floor snap, slope limit, vault window, coyote and jump-buffer times; `CHARACTER_CONFIG_DEFAULT` holds the defaults); capsule geometry stays the `CHAR_*` constants that the hitboxes share.
- `vehicle` — Wheeled (`TireJoint` + anti-roll + pitch/roll guard), Tracked (8-ray skid-steer), and Helicopter (6-DOF rigid-body flight model with ground effect). Wheel and ground-effect rays see the voxel world and every other body, the vehicle's own excepted; a wheel standing on a dynamic body pushes it down with the equal and opposite impulse. A wheel stands on what its ray first hits within its travel, at the hit face's true normal, unless that face is steeper than 80 degrees from world up (a stair riser, a wall), which is no ground, as Jolt's `VehicleCollisionTesterRay` rejects it; over nothing or a wall it hangs at its suspension limit. Collective runs from 0 (`min_lift_ratio` × m·g, a descent) to 1 (`max_lift_ratio` × m·g); the defaults 0.45 and 1.55 put the hover at 0.5, and `hover_collective` returns it for any `HeliConfig`. `wheel_support` gives a client the support (body, point, normal, distance) a wheel stands on, exactly as the server's vehicle step computes it; it reads any caller-owned `BodyStore` and skips one `ignore` body (the step passes the vehicle's own), so a client needs no `World` and changes no body to ask. A vehicle whose chassis sleeps is not stepped: no force, no rays. Each grounded tire is an island edge between the chassis and the body under it, so they sleep together and a support that moves wakes the vehicle; `notify_voxel_edit` also wakes a sleeping vehicle whose wheel rays meet the edit.
- `ballistics` — Fixed-step gravity + quadratic drag, multi-segment DDA material penetration & ricochet, one `ProjectileHit` per shot per tick (shot, point, normal, voxel or body struck), and 64-tick `PoseRing` hitbox rewind queries over frames whose hitbox capacity the caller sets (`new_pose_frame`, `new_pose_ring`). A hitbox is a capsule, an OBB or a convex hull. Hulls live once each in a `HullTable` (`new_hull_table`), built before any frame names them and never changed; a hull hitbox (`make_hull_hitbox`) holds only its transform and hull id, so every ring slot is the size of an OBB hitbox (78 bytes) and rings that share hulls share one table. Every ring query takes the table, and `ray_vs_hitbox` tests a segment against any recorded hitbox.
- Body pairs keep the last full collision and refresh separations from the original anchors while the relative motion stays within Box3D’s recycling limits. Voxel manifolds are regenerated each step. Use `body.set_transform`, `physics.set_body_children`, `body.set_mass`, `body.set_body_meta` and `body.set_body_sim` for edits so that a changed body invalidates its cached pairs.
- `snapshot` — caller-owned `PhysicsSnapshot` slots for bit-exact replay and SHA-256 state hashing.
- `physics` — Pre-allocated `World` and fixed-tick orchestrator. A tick allocates nothing (`bound bytes 0`) while its contacts fit the storage the world already has. `contact_capacity` reserves that storage; a tick that needs more extends it and drops no contact, and the size never changes a result.

## Several solids on one body

Use `create_body` for one shape at the body origin. For a compound, set
`WorldConfig.child_shape_capacity` before creating the world. It reserves
slots across all child lists, including those on disabled bodies. The default
is zero. Reserve `contact_capacity` for the peak number of overlapping
**shape pairs** and voxel contacts. Creation and edits allocate nothing.
Stepping fits in the reserve while the pairs and contacts do. An overflow
grows contact storage, while exceeding the child slot limit fails.

```hirsel
let cube = physics.shape.make_box(physics.math.v3(0.5, 0.5, 0.5), physics.shape.default_material())
let mut tip = physics.math.TRANSFORM_IDENTITY
tip.p.x = 2.0
let parts: List[physics.shape.ChildShape] = [
    physics.shape.ChildShape(shape: cube, pose: physics.math.TRANSFORM_IDENTITY),
    physics.shape.ChildShape(shape: cube, pose: tip),
]
let def = physics.body.default_body_def(Dynamic, cube)
let id = physics.create_compound_body(mut world, def, parts)
tip.p.x = 3.0
physics.set_child_pose(mut world, id, 1, tip)
```

The nonempty list replaces `def.shape`. Each pose is relative to the body
origin and uses a unit quaternion. Each contact uses the touching child's
material. Children on the same body never collide. Their masses add by
density, including any overlapping volume. The engine rotates each inertia
and shifts it to the common centre. An explicit `def.mass` or `body.set_mass`
keeps mass, centre and inertia fixed across geometry changes.

Read a child with `compound.child(world.bodies, id.index, k)` for zero-based
`k` below `compound.count(world.bodies, id.index)`. Body hits from
`ballistics.raycast_bodies`, projectiles and wheel supports report this
ordinal as `child`. A lone identity child uses the ordinary body slot.
Its first local edit needs one free child slot.

`set_child_pose` keeps the body id, ordinal and pose. Use `set_child_poses`
with a list of `ChildMove(child, pose)` to refresh mass and bounds once.
These kinematic edits preserve angular velocity and the velocity at the
body origin. They add no impulse. Apply any actuator reaction separately.
Moved children lose their contact history and the other children keep
their warm starts. `set_body_children` replaces the entire list, reassigns
ordinals, discards the old contacts and wakes touching bodies.

## Stepping

`default_world_config(voxel_size_m)` sets the edge length of one voxel. Each tick reads the current voxel grid at that scale.

`step_world_with_voxels` runs a whole tick. To spread the character stage over cores, call `step_character_shard` for disjoint character ranges (each reads the world and writes only its own output list), then `merge_character_shard` for every range and `step_world_after_characters` for the rest of the tick. The result does not depend on how the ranges are split. After a tick, `World.projectile_hits[0 .. projectile_hit_count]` holds that tick's projectile hits in pool order.

Run the character-step bench in release mode with `hirsel run bench --frozen --release --grant Clock --grant Stdout`: 254 characters on a 256-chunk terraced map at 120 Hz, reporting the serial tick, the per-character cost and the 8-shard tick. It fails if a character ends inside the ground, a grounded one touches nothing, the characters barely moved, or the sharded world differs from the serial one.

`bench/crowd_bench.hirsel` times the whole tick with many characters, jointed bodies, hulls and vehicles on a voxel arena: build it with `hirsel build bench --release --entry local/physics_bench@0/crowd/main --grant Clock --grant Stdout -o crowd` and run `crowd CHARACTERS TICKS`. `crowd CHARACTERS TICKS SCENE`, with a scene from 0 to 7, prints digests of the full state instead, to compare two versions bit for bit. Scene 6 has many joints and scene 7 many hulls; add `time` after the scene to time it. Timed runs also time snapshot capture and restore.

## Rollback slots

Allocate each slot once, after sizing the world's contacts and joints. The caller chooses how many ticks to retain. With the library bound as `physics`, save and restore at tick boundaries.

```hirsel
let mut slot = physics.snapshot.new_snapshot_slot(world)
physics.snapshot.capture_into(mut slot, world)?
// Step the world or change its bodies.
physics.snapshot.restore_snapshot(mut world, slot)?
```

Both operations are `noalloc` and return `Result[(), physics.snapshot.SnapshotError]`. Capture replaces the previous tick in that slot. Restore leaves it available for another replay. An empty restore or malformed storage returns `InvalidSnapshot`. A fixed capacity mismatch or insufficient room returns `SnapshotCapacity`. On failure the previous capture or destination world stays intact.

The slot reserves the world's body, character, vehicle and projectile capacities, current contact and pair storage, resting supports and joint list capacities. If these grow beyond the slot, allocate a larger slot during setup. To replay in a second world, match its body, child shape, character, vehicle and projectile capacities and call `physics.snapshot.reserve_restore(mut other, slot)` once to provision its contact and joint storage. Ordinary stepping can still grow contact storage.

Capture keeps body generations and free-slot order, sleep and island state, contact manifolds and impulses, the current terrain warm starts, joint state and order, characters, vehicles, projectiles, hits and settings. Terrain stays with the caller. Record its revision beside the tick. Use `voxel.with_terrain_at` for historical collision queries. For a full replay step, supply the grid at that revision to `step_world_with_voxels`, then repeat edits, `notify_voxel_edit` calls and inputs in their original order.

## Fractional pose history

Pass Netcode's `base_tick`, `subtick_alpha` and `max_rewind_ticks` directly to `ballistics.rewind_ballistic_query_fractional`. Between ticks, the ring must contain both frames. Each active `(entity_id, zone)` must identify a single hitbox per frame. The query interpolates matching capsules, OBBs or hulls (a hull moves along the interpolated transform and keeps the lower frame's shape), rebuilds their bounds and uses lower-frame order for ties. Alpha zero and one select the exact lower and upper frame, respectively.

Catch-up uses `(1 - alpha) * dt` and the sampled poses for the first step of an interior sample. Hits during that step report the base tick. Later steps use their recorded poses and the original `dt` through the server tick, inclusive. Voxel contacts take precedence over a hitbox at the same fraction on a ballistic leg. Whole-tick callers can keep using `rewind_ballistic_query`.

A caller that integrates and raycasts its own projectile segments can pass the same policy fields to `ballistics.historical_segment_hit` with its segment endpoints and ignored entity. `Ok(Some(hit))` gives the closest hitbox, its row in the sampled frame and the pose it was tested at (interpolated for a fractional sample), and the fraction to compare with the world's raycast. `Ok(None)` means the sampled history contains no hit on that segment. `Error(())` means the sample is invalid or its history is unavailable; `ballistics.historical_sample_ready` answers that question alone, so a shot can be refused before it spends ammo. Neither query allocates.

## Verification Laws (`P0–P7`)

- `P0` (`p0_box3d_primitives`, `p0_box3d_*_scene`) — solver primitives equal live Box3D (`c49bcc6`, compiled with `-ffp-contract=off`) at 0 ULP, and nine 300-tick scenes, one test each, end where Box3D's do: the rolling sphere, box drop, tire-joint chassis and the distance, weld, revolute and spherical joint scenes within `1e-5 m`, the ramp slide within 2 mm along and 1 mm down, and the ten-box tower within `3e-5 m` for the bottom box and 4 mm for the rest. `p0_box3d_fast_impact_scene` lands spheres and boxes at up to 120 m/s on a wide floor within `1e-5 m` of Box3D, and `p0_box3d_sweeps` compares distance and time of impact for 72 random pairs of turning spheres, capsules and boxes. `p0_box3d_capsule_contacts` compares points, depths and normals of a box, as a box and as a hull, with 64 random capsules. Contact counts match in the tower and box drop, and the sleep step in the sphere, box drop, ramp and joint scenes. The joint scenes run Box3D at this solver's joint softness (30 Hz, damping ratio 10), not at its default (60 Hz, 2). The tower compares positions and contact count, with both engines using contact recycling.
- `P1` (`p1_resting_stack_energy_and_sleep`) — Resting 10-box stack + rubble pile energy decay, `< 5 mm` sinkage, sleep within 300 ticks, zero post-sleep jitter; a disabled and recycled body leaves no contact, cache entry or island behind, and its slot's next body steps bit-identically to a fresh world.
- `P2` (`p2_zero_tunneling_120ms_thin_wall`) — Zero tunneling up to 120 m/s straight and oblique into a 0.25 m voxel wall. Voxel walls are swept by a ray; `P0` covers the sweep against bodies.
- `P3` (`p3_zero_internal_edge_seam_snags`) — Zero ghost-seam vertical kicks across 100 consecutive 0.25 m voxel floor seams for character, box, and vehicle; a wheel ray that meets a stair riser is not grounded and applies no force.
- `P4` (`p4_character_stairs_slopes_and_moving_vehicle`) — 0.25 m / 0.50 m stairs at 60/120 Hz, 55° slope rejection, low-lintel crouch/stand block, moving vehicle tracking; the voxel query against a brute-force per-voxel oracle in 400 random scenes (bit-identical contacts and walked characters); one voxel layout at 0.25 m and 0.5 m voxels with hand-derived rest height, wall stop, contact depth and ray hit; the overlap query agrees with the contact set above, touching, sunk 1 m and straddling a one-voxel hole, and stops after 1 narrow phase; a capsule pinned in a steep crease (a steep lip against a wall, or against an overhang) walks and jumps out, while one on a single steep slope slides and cannot jump; a configured jump speed peaks at `v²/2g` within the 60 Hz step's overshoot.
- `P5` (`p5_ballistics_dda_penetration_and_rewind`) — Wood penetration with energy attenuation, concrete stop, 82° steel ricochet, 64-tick `PoseRing` rewind acceptance/rejection, a 200-hitbox frame recorded and rewound intact, hand-placed shots against a voxel wall and bodies that each report exactly their derived hit or none, and a 650 m/s round at 120 Hz whose drop and velocity match closed-form kinematics after one step and after 1 s, in the world stage and the rewind catch-up.
- `P6` (`p6_cross_arch_sha256_and_rollback_determinism`) — a pinned `SHA-256` of a mixed world after 120 ticks, bit-exact rollback and replay, and a byte-identical world with the character stage split into 1, 2 or 8 shards.
- Bit identity (`bit_identity.hirsel`) — nine scenarios digest every observable result of every tick (body, character and vehicle state, projectile hits, contact manifolds, sweeps, voxel queries) and match digests recorded from one revision, so a change meant to leave results alone is shown to. A failure names the scenario and the tick range where results first differ. The same digests hold on x86-64 Linux and arm64 macOS, and CI runs both.
- `P7` (`p7_zero_alloc_and_tick_budget`) — Strict `bound bytes 0` zero-allocation gate on a large-scale combined workload (254 characters, 40 vehicles, 256 rigid bodies, 2,500 projectiles, live voxel carves) with tick latency reporting.

The [Box3D stepping benchmark](bench/peer/README.md) runs matched rigid-body scenes and checks state before reporting timing ratios.
