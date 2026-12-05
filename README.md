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
- `body` — `Columns[BodySim]`, `Columns[BodyState]`, `Columns[BodyMeta]` SoA rigid-body storage, forces/impulses, islands, and sleeping. A body's lifecycle (free, disabled, awake, sleeping, generation, island) is private; `physics` changes it only through `disable_body`, `enable_body`, `sleep_body`, `wake_body` and `recycle_body`, which keep the broad phase, contact cache and islands consistent. A recycled slot is reused by the next `create_body` with a bumped generation, and `is_current` tells a stale `BodyId` apart.
- `narrowphase` — Sphere/Capsule/Box/SmallHull narrowphase (hull-vs-sphere by exact closest feature, Box3D `b3CollideHullAndSphere`), SAT + Sutherland-Hodgman + Box3D 4-point manifold reduction (`collide_hulls_unreduced` returns the clip before reduction), GJK distance, and Conservative Advancement TOI sweep.
- `voxel_collide` — Shape, box and ray queries directly over `hirsel.ai/voxel`'s `32^3` L2→L1→L0 occupancy pyramids at a caller-chosen voxel size: direct chunk lookup in the voxel world, a cheap capsule reject ahead of the exact sphere and capsule narrow phase, canonical voxel shapes for boxes and hulls (each exposed voxel's box grown toward its solid neighbours, the distinct shapes collected in a bounded sorted table that rescans past its last key when full, one unreduced hull clip per shape, and its points kept only where they lie on a voxel of that shape and the solid run behind it does not offer a shallower way out), an exit contact for a shape buried so deep that no voxel in its range is exposed (the shallowest axis-aligned way out to an all-air layer), so a resting box's narrow phase count follows the shapes under it and not the patch size, O(1) 6-neighbor internal-edge normal clamping, coplanar 4-point manifold merging that keeps the deepest point, and Amanatides-Woo DDA raycasting. `with_static_world` hands out the `StaticWorld` queries the character, vehicle and projectile steps collide against.
- `contact` — Canonical `u64` contact ordering, fixed-capacity open-addressing warm-start cache, and 4-wide SoA `ContactWide4` bundles with `Simd[f32, 4]` inner kernels.
- `joint` — Box3D `TireJoint`, `RevoluteJoint`, `WeldJoint`, and `DistanceJoint`.
- `solver` — Box3D Soft Step substep pipeline (`IntegrateVelocities` → `WarmStart` → `Push` → `IntegratePositions` → `Relax` → `Restitution` → `Finalize` + TOI continuous sweep + island sleeping).
- `character` — Kinematic swept-capsule controller (`b3SolvePlanes`, 4-bump/5-plane slide, 0.50 m stairs with progress check, slope limit (several steep contacts that block a slide down, a V-groove, stand as ground, after Jolt `CharacterVirtual`), stance clearance, vaulting, moving-platform tracking, and configurable coyote and jump-buffer jump windows that only the jump decision reads).
- `vehicle` — Wheeled (`TireJoint` + anti-roll + pitch/roll guard), Tracked (8-ray skid-steer), and Helicopter (6-DOF rigid-body flight model with ground effect). Wheel and ground-effect rays see the voxel world and every other body, the vehicle's own excepted; a wheel standing on a dynamic body pushes it down with the equal and opposite impulse. A wheel stands on whatever its ray hits within its travel, at the hit face's true normal however steep (a stair riser, a wall), as in Jolt's `VehicleConstraint`; over nothing it hangs at its suspension limit. Collective runs from 0 (`min_lift_ratio` × m·g, a descent) to 1 (`max_lift_ratio` × m·g); the defaults 0.45 and 1.55 put the hover at 0.5, and `hover_collective` returns it for any `HeliConfig`. `wheel_support` gives a client the support (body, point, normal, distance) a wheel stands on, exactly as the server's vehicle step computes it.
- `ballistics` — Fixed-step gravity + quadratic drag, multi-segment DDA material penetration & ricochet, one `ProjectileHit` per shot per tick (shot, point, normal, voxel or body struck), and 64-tick `PoseRing` hitbox rewind queries over frames whose hitbox capacity the caller sets (`new_pose_frame`, `new_pose_ring`). A hitbox is a capsule, an OBB or a convex hull (`make_hull_hitbox` with a `SmallHull`).
- `snapshot` — Rollback-exact flat `PhysicsSnapshot` and bit-identical cross-architecture `SHA-256` state hashing.
- `physics` — Pre-allocated `World` and zero-allocation fixed-tick orchestrator (`bound bytes 0`).

## Stepping

`default_world_config(voxel_size_m)` sets the edge length of one voxel. Each tick reads the current voxel grid at that scale.

`step_world_with_voxels` runs a whole tick. To spread the character stage over cores, call `step_character_shard` for disjoint character ranges (each reads the world and writes only its own output list), then `merge_character_shard` for every range and `step_world_after_characters` for the rest of the tick. The result does not depend on how the ranges are split. After a tick, `World.projectile_hits[0 .. projectile_hit_count]` holds that tick's projectile hits in pool order.

`bench/run.sh` runs the character-step bench in release mode: 254 characters on a 256-chunk terraced map at 120 Hz, reporting the serial tick, the per-character cost and the 8-shard tick.

## Fractional pose history

Pass Netcode's `base_tick`, `subtick_alpha` and `max_rewind_ticks` directly to `ballistics.rewind_ballistic_query_fractional`. Between ticks, the ring must contain both frames. Each active `(entity_id, zone)` must identify a single hitbox per frame. The query interpolates matching capsules, OBBs or hulls (a hull moves along the interpolated transform and keeps the lower frame's shape), rebuilds their bounds and uses lower-frame order for ties. Alpha zero and one select the exact lower and upper frame, respectively.

Catch-up uses `(1 - alpha) * dt` and the sampled poses for the first step of an interior sample. Hits during that step report the base tick. Later steps use their recorded poses and the original `dt` through the server tick, inclusive. Voxel contacts take precedence over a hitbox at the same fraction on a ballistic leg. Whole-tick callers can keep using `rewind_ballistic_query`.

A caller that integrates and raycasts its own projectile segments can pass the same policy fields to `ballistics.historical_segment_hit` with its segment endpoints and ignored entity. `Ok(Some(hit))` gives the closest hitbox and fraction to compare with the world's raycast. `Ok(None)` means the sampled history contains no hit on that segment. `Error(())` means the sample is invalid or its history is unavailable. Neither query allocates.

## Verification Laws (`P0–P7`)

- `P0` (`p0_box3d_differential_oracle`) — 0-ULP solver primitive parity and 300-tick scene parity (`<= 1e-5 m`, matching sleep step and contact count) against live Box3D (`c49bcc6`, compiled with `-ffp-contract=off`).
- `P1` (`p1_resting_stack_energy_and_sleep`) — Resting 10-box stack + rubble pile energy decay, `< 5 mm` sinkage, sleep within 300 ticks, zero post-sleep jitter; a disabled and recycled body leaves no contact, cache entry or island behind, and its slot's next body steps bit-identically to a fresh world.
- `P2` (`p2_zero_tunneling_120ms_thin_wall`) — Zero tunneling up to 120 m/s straight and oblique into a 0.25 m voxel wall.
- `P3` (`p3_zero_internal_edge_seam_snags`) — Zero ghost-seam vertical kicks across 100 consecutive 0.25 m voxel floor seams for character, box, and vehicle; a wheel ray that meets a stair riser is not grounded and applies no force.
- `P4` (`p4_character_stairs_slopes_and_moving_vehicle`) — 0.25 m / 0.50 m stairs at 60/120 Hz, 55° slope rejection, low-lintel crouch/stand block, moving vehicle tracking; the voxel query against a brute-force per-voxel oracle in 400 random scenes (bit-identical contacts and walked characters); one voxel layout at 0.25 m and 0.5 m voxels with hand-derived rest height, wall stop, contact depth and ray hit.
- `P5` (`p5_ballistics_dda_penetration_and_rewind`) — Wood penetration with energy attenuation, concrete stop, 82° steel ricochet, 64-tick `PoseRing` rewind acceptance/rejection, a 200-hitbox frame recorded and rewound intact, hand-placed shots against a voxel wall and bodies that each report exactly their derived hit or none, and a 650 m/s round at 120 Hz whose drop and velocity match closed-form kinematics after one step and after 1 s, in the world stage and the rewind catch-up.
- `P6` (`p6_cross_arch_sha256_and_rollback_determinism`) — Pinned cross-architecture `SHA-256` (x86_64 Linux & aarch64 Darwin, Cranelift & LLVM) bit-exact rollback-and-replay identity, and a byte-identical world with the character stage split into 1, 2 or 8 shards.
- `P7` (`p7_zero_alloc_and_tick_budget`) — Strict `bound bytes 0` zero-allocation gate on a large-scale combined workload (254 characters, 40 vehicles, 256 rigid bodies, 2,500 projectiles, live voxel carves) with tick latency reporting.
