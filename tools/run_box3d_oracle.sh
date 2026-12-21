#!/usr/bin/env bash
set -euo pipefail

mode="${1:---check}"
box3d_dir="${2:-/tmp/ref-box3d}"
repo_root="$(cd "$(dirname "$0")/.." && pwd)"
build_dir="${TMPDIR:-/tmp}/box3d-oracle-build"
mkdir -p "$build_dir"

cc="${CC:-cc}"
srcs=(
    "$box3d_dir"/src/aabb.c
    "$box3d_dir"/src/arena_allocator.c
    "$box3d_dir"/src/bitset.c
    "$box3d_dir"/src/block_allocator.c
    "$box3d_dir"/src/body.c
    "$box3d_dir"/src/broad_phase.c
    "$box3d_dir"/src/capsule.c
    "$box3d_dir"/src/compound.c
    "$box3d_dir"/src/constraint_graph.c
    "$box3d_dir"/src/contact.c
    "$box3d_dir"/src/contact_solver.c
    "$box3d_dir"/src/convex_manifold.c
    "$box3d_dir"/src/core.c
    "$box3d_dir"/src/distance.c
    "$box3d_dir"/src/distance_joint.c
    "$box3d_dir"/src/dynamic_tree.c
    "$box3d_dir"/src/height_field.c
    "$box3d_dir"/src/hull.c
    "$box3d_dir"/src/id_pool.c
    "$box3d_dir"/src/island.c
    "$box3d_dir"/src/joint.c
    "$box3d_dir"/src/manifold.c
    "$box3d_dir"/src/math_functions.c
    "$box3d_dir"/src/mesh.c
    "$box3d_dir"/src/mesh_contact.c
    "$box3d_dir"/src/motion_lock_joint.c
    "$box3d_dir"/src/motor_joint.c
    "$box3d_dir"/src/mover.c
    "$box3d_dir"/src/mover_joint.c
    "$box3d_dir"/src/name_cache.c
    "$box3d_dir"/src/parallel_for.c
    "$box3d_dir"/src/parallel_joint.c
    "$box3d_dir"/src/physics_world.c
    "$box3d_dir"/src/pogo_joint.c
    "$box3d_dir"/src/prismatic_joint.c
    "$box3d_dir"/src/recording.c
    "$box3d_dir"/src/replay.c
    "$box3d_dir"/src/revolute_joint.c
    "$box3d_dir"/src/scheduler.c
    "$box3d_dir"/src/sensor.c
    "$box3d_dir"/src/shape.c
    "$box3d_dir"/src/simd.c
    "$box3d_dir"/src/solver.c
    "$box3d_dir"/src/solver_set.c
    "$box3d_dir"/src/sphere.c
    "$box3d_dir"/src/spherical_joint.c
    "$box3d_dir"/src/table.c
    "$box3d_dir"/src/timer.c
    "$box3d_dir"/src/tire_joint.c
    "$box3d_dir"/src/triangle_manifold.c
    "$box3d_dir"/src/types.c
    "$box3d_dir"/src/weld_joint.c
    "$box3d_dir"/src/wheel_joint.c
    "$box3d_dir"/src/wide4.c
    "$box3d_dir"/src/world_snapshot.c
    "$repo_root"/tools/box3d_oracle.c
)

"$cc" -O2 -std=c17 -ffp-contract=off -DBOX3D_DISABLE_SIMD \
    -I"$box3d_dir/include" -I"$box3d_dir/src" \
    "${srcs[@]}" -lm -lpthread -o "$build_dir/box3d_oracle"

hirsel_bin="${HIRSEL_BIN:-hirsel}"
if [[ "$mode" == "--write" ]]; then
    "$build_dir/box3d_oracle" "$repo_root/box3d_corpus.hirsel"
    if command -v "$hirsel_bin" >/dev/null 2>&1; then
        (cd "$repo_root" && "$hirsel_bin" fmt box3d_corpus.hirsel >/dev/null)
    fi
else
    "$build_dir/box3d_oracle" "$build_dir/box3d_corpus.hirsel"
    if command -v "$hirsel_bin" >/dev/null 2>&1; then
        (cd "$build_dir" && "$hirsel_bin" fmt box3d_corpus.hirsel >/dev/null)
    fi
    diff -u "$repo_root/box3d_corpus.hirsel" "$build_dir/box3d_corpus.hirsel"
    echo "box3d_corpus.hirsel matches live Box3D@c49bcc6 (-ffp-contract=off)."
fi
rm -rf "$build_dir"
