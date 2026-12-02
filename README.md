# `hirsel.ai/physics`

Pure-Hirsel, cross-architecture deterministic 3D physics engine (`SEM-2` `f32`, `Columns[T]` SoA, `Inline[T, N]`, `Simd[f32, 4]`, `bound bytes 0`) for general-purpose 3D simulation, destructible voxel worlds, characters, vehicles, and ballistics.

## Credits & Attribution

The rigid-body Soft Step solver, contact manifold/solver equations, joint constraints (`TireJoint`, `RevoluteJoint`, `WeldJoint`, `DistanceJoint`), and character plane solver (`b3SolvePlanes` / `b3ClipVector`) are ported directly to pure Hirsel from **Erin Catto's Box3D** (`erincatto/box3d`, commit `c49bcc6`, MIT License). See [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md) for Erin Catto's MIT copyright and permission notice.

Additional algorithmic mechanisms studied from:
- **JoltPhysics** (MIT License) — character stair progress guard, moving-platform inheritance, stance clearance, vehicle anti-roll bars, pitch/roll guard, tracked differential steering;
- **BepuPhysics2** (Apache-2.0 License) — 4-wide SoA bundle packing and branchless tangent cone clamping;
- **ioq3** — clean-room ground/air movement and multi-plane slide mathematics (no code copied).

## Modules

- `math` — Box3D exact-order `f32` math primitives (`Mat3`, `SymMat2`, `SymMat3`, `Transform`, `Softness`, `b3MakeSoft`, `b3Perp`, `b3IntegrateRotation`, `b3QuatFromExponentialMap`, `b3Invert2/3`, `b3Solve2/3`, `b3SolvePointConstraint`), re-exporting `hirsel.ai/math3d` public geometry types (`Vec2`, `Vec3`, `Quat`, `Aabb`, `Capsule`, `Ray`).
- `shape` — `Sphere`, `Capsule`, `Box` (OBB), `SmallHull` half-edge polyhedra, and the pluggable `StaticWorld` query interface.
- `body` — `Columns[BodySim]`, `Columns[BodyState]`, `Columns[BodyMeta]` SoA rigid-body storage, forces/impulses, islands, and sleeping.
- `narrowphase` — Sphere/Capsule/Box/SmallHull narrowphase, SAT + Sutherland-Hodgman + Box3D 4-point manifold reduction, GJK distance, and Conservative Advancement TOI sweep.
- `voxel_collide` — `VoxelWorldCollider` directly over `hirsel.ai/voxel`'s `32^3` L2→L1→L0 occupancy pyramids, O(1) 6-neighbor internal-edge normal clamping, coplanar 4-point manifold merging, and Amanatides-Woo DDA raycasting.
- `contact` — Canonical `u64` contact ordering, fixed-capacity open-addressing warm-start cache, and 4-wide SoA `ContactWide4` bundles with `Simd[f32, 4]` inner kernels.
- `joint` — Box3D `TireJoint`, `RevoluteJoint`, `WeldJoint`, and `DistanceJoint`.
- `solver` — Box3D Soft Step substep pipeline (`IntegrateVelocities` → `WarmStart` → `Push` → `IntegratePositions` → `Relax` → `Restitution` → `Finalize` + TOI continuous sweep + island sleeping).
- `character` — Kinematic swept-capsule controller (`b3SolvePlanes`, 4-bump/5-plane slide, 0.50 m stairs with progress check, slope limit, stance clearance, vaulting, moving-platform tracking).
- `vehicle` — Wheeled (`TireJoint` + anti-roll + pitch/roll guard), Tracked (8-ray skid-steer), and Helicopter (6-DOF rigid-body flight model with ground effect).
- `ballistics` — Fixed-step gravity + quadratic drag, multi-segment DDA material penetration & ricochet, and 64-tick `PoseRing` hitbox rewind queries.
- `snapshot` — Rollback-exact flat `PhysicsSnapshot` and bit-identical cross-architecture `SHA-256` state hashing.
- `physics` — Pre-allocated `World` and zero-allocation fixed-tick orchestrator (`bound bytes 0`).

## Verification Laws (`P0–P7`)

- `P0` (`p0_box3d_differential_oracle`) — 0-ULP solver primitive parity and 300-tick scene parity (`<= 1e-5 m`, matching sleep step and contact count) against live Box3D (`c49bcc6`, compiled with `-ffp-contract=off`).
- `P1` (`p1_resting_stack_energy_and_sleep`) — Resting 10-box stack + rubble pile energy decay, `< 5 mm` sinkage, sleep within 300 ticks, zero post-sleep jitter.
- `P2` (`p2_zero_tunneling_120ms_thin_wall`) — Zero tunneling up to 120 m/s straight and oblique into a 0.25 m voxel wall.
- `P3` (`p3_zero_internal_edge_seam_snags`) — Zero ghost-seam vertical kicks across 100 consecutive 0.25 m voxel floor seams for character, box, and vehicle.
- `P4` (`p4_character_stairs_slopes_and_moving_vehicle`) — 0.25 m / 0.50 m stairs at 60/120 Hz, 55° slope rejection, low-lintel crouch/stand block, moving vehicle tracking.
- `P5` (`p5_ballistics_dda_penetration_and_rewind`) — Wood penetration with energy attenuation, concrete stop, 82° steel ricochet, and 64-tick `PoseRing` rewind acceptance/rejection.
- `P6` (`p6_cross_arch_sha256_and_rollback_determinism`) — Pinned cross-architecture `SHA-256` (x86_64 Linux & aarch64 Darwin, Cranelift & LLVM) and bit-exact rollback-and-replay identity.
- `P7` (`p7_zero_alloc_and_tick_budget`) — Strict `bound bytes 0` zero-allocation gate on a large-scale combined workload (254 characters, 40 vehicles, 256 rigid bodies, 2,500 projectiles, live voxel carves) with tick latency reporting.
