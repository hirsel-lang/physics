# Box3D stepping benchmark

Run from the root of a clean physics checkout on x86-64 Linux. Use a Hirsel kit with its sibling `revision` file, GNU Make, Git, GCC or Clang, GNU binutils, coreutils and a CPU with AVX2. The normal Hirsel package store or network access to the locked dependencies is needed. The Box3D checkout is read in place.

```console
git clone https://github.com/erincatto/box3d.git ../box3d
git -C ../box3d checkout --detach c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3
make -j4 -f bench/peer/Makefile BOX3D=../box3d HIRSEL=hirsel OUT=box3d.json
```

Set `CPU=3` to choose an allowed logical CPU (default first allowed) and `ROUNDS=5` for five timed worlds per engine (range 2–31). Each round rotates the first engine. The workers inherit one CPU and step on one thread. Setup and warm-up have separate clocks. The measured intervals are two uninterrupted halves, each containing only calls to the step function. Grouped Linux user-mode cycles and instructions cover those same intervals plus the pipe handshake at each boundary. Unavailable or multiplexed counters are null. A separate untimed replay counts active touching manifolds each step and samples the original Box3D profile. Its nested fields overlap.

The C build uses the pinned tree's sources directly with validation and assertions off. The scalar build uses `BOX3D_DISABLE_SIMD` (four scalar slots per group). The SIMD build uses upstream SSE2 with width forced to four or the upstream AVX2 runtime dispatch. Each worker verifies its world's selected width. Hirsel uses a release build. The receipt counts scalar and packed single-precision arithmetic instructions in the image. Width one requires scalar arithmetic and zero packed operations. A null width calls for inspection of the hot paths. The software math field lists linked recipe sqrt32 and floor32 definitions.

## Work and comparison

[scenes.c](scenes.c) constructs each scene once. Both adapters read the same little-endian records from [scene.h](scene.h), including every initial pose (identity rotation), linear velocity, size, hull vertex and spherical joint anchor. Shapes have uniform dynamic density and zero rolling resistance. Both sides use a static box floor where needed. A sphere's size is its radius, a capsule uses radius and half the endpoint distance, and a box uses half extents. Joint anchors are opposite in the two local frames with identity rotation, no angular limits and connected collisions off. Contact and joint softness match. Each scene records the common settings. Hirsel reserves one slot per body and 2,048 contacts for up to 512 bodies, or 8,192 contacts for the larger scenes.

- `pyramid` scales Box3D's CreateLargePyramid to a base of 12. `convex` uses CreateConvexPile's grid with two layers and 12-vertex hexagonal prisms within the 16-vertex hull limit.
- `drop` drops five layers of spheres into a box enclosure. `sparse` moves 512 separated spheres. `flyby` sweeps fast spheres past staggered static obstacles, and `sweep` drops small spheres onto a wide floor at 60 m/s.
- `pendulums` suspends independent spheres on spherical joints with warm starting off. `mixed` combines pendulums, resting boxes and bouncing spheres with warm starting on, and `capsules` adds an upright capsule to each group. `joint_grid` is a reduced CreateJointGrid that omits static-to-static joints and leaves unconnected collisions enabled.
- `machines` slides twelve rigid machines on one floor. Each has 121 unit cubes on an 11 × 11 grid. The four corners stand one metre below the deck. A three-centimetre gap between neighbours overlaps their speculative bounds, so child searches see both nearby machines and ground contact. Both adapters expand the same `MACHINE` record in row-major order. The ordinary position, contact and point checks apply.
- `pressed` slides two of these machines side by side down a corridor, pressed against each other and against its walls. The floor and the walls are `TERRAIN` records, voxels of one metre in Hirsel and static boxes in Box3D. Friction at the terrain is the same on both sides. A third of a second into the slide, 21 pairs of cubes touch between the machines and 30 touch the terrain.
- `sleep` lets 225 spheres settle while four roll. Touching and point counts compare active constraints. Box3D also retains dormant manifolds, reported separately. Hirsel discards them.

### Large scenes

These use the same adapters and settings as the small scenes. The dimensions scale the constructors in Box3D’s `shared/benchmarks.c`.

| Scene | Bodies | Construction |
|---|---:|---|
| `large_pyramid` | 1,177 | CreateLargePyramid with 48 boxes across the base. |
| `many_pyramids` | 1,376 | CreateManyPyramids with five rows and five columns of ten-wide pyramids on one floor. |
| `convex_pile` | 1,025 | CreateConvexPile with 16 layers of the same 8 × 8 grid of hexagonal prisms as `convex`. |
| `large_grid` | 1,024 | CreateJointGrid with 32 rows, 32 columns and 1,953 joints, with the same omissions as `joint_grid`. |
| `large_world` | 3,748 | CreateLargeWorld with 48 × 48 ten-metre floor tiles. Drop 38 × 38 spheres together over the inner tiles during warm-up. Four have initial horizontal velocity. |

### Checks

The replay and every timed round must repeat each engine's own FNV-1a digests over counts and body mass, pose, velocities and wake state at the end of warm-up, halfway and at the end. Body and joint counts, active touching contacts and points, and individual wake states must match at those checkpoints. Compare mass to 0.001% and Euclidean position to 1 cm. In `pressed` the contacts share their load in many equal ways, and friction differs with the order of the solve, so positions may differ by 10 cm over the seven metres of the slide. Contacts and points must still match. The active contact sum over all timed steps may differ by 1%. Both sleeping scenes must have exactly four awake bodies. The piles in `drop` and `convex_pile` use aggregate checks in place of individual positions and exact contacts. Contacts, points and the contact sum must agree within 10%, pile top within 15 cm and translational kinetic energy within 500 J plus 30% of the larger value. In `drop` all dynamic centers must stay inside ±2.75 m horizontally and 0.4–6 m vertically. In `convex_pile` the outermost initial centers are 5 m from the origin. Allow two prism widths of lateral travel (±7 m), at most 10 cm of floor penetration (0.4 m minimum height) and no center above the initial 16 m stack. Nonfinite body state fails.

Set `SCENE=name` for a single scene. Any failed comparison returns nonzero and suppresses all ratios for that scene.

## JSON schema 1

The root records revisions, kit and image hashes, compiler, flags, arithmetic, modes, CPU, load, round count, tolerances and `scenes[]`. Each scene records settings, comparison type, `equivalent` and `engines.{hirsel,scalar,sse2,avx2}`. Each engine has `ns_per_step`, `cycles_per_step`, `instructions_per_step`, `setup_ns` and `warmup_ns` summaries with median, min, max and raw rounds, plus `contacts_per_step`, `checkpoints`, `repeatable` and `equivalent`. C entries include `profile_ns_per_step` and, on success, `hirsel_over_c` (ratio of medians).
