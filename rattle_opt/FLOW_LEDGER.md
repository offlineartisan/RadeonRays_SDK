# Flow Ledger — `GPUOpen-LibrariesAndSDKs/RadeonRays_SDK`

## 1. Repository & Rules Audit
- **Upstream:** `GPUOpen-LibrariesAndSDKs/RadeonRays_SDK` (`master` @ `c8890b9 Fix typedefs for C (#221)`)
- **License:** MIT (`LICENSE`, Copyright (c) 2021 AMD; target file headers MIT, Copyright (c) 2020 AMD). Effective license: `MIT` (permissive).
- **AI policy:** None present in repo (`README.md`, `CI_WORKFLOW.md`, no `CONTRIBUTING.md`, no `.github/`).
- **Issue-first / CLA / DCO:** None required.
- **Open PRs:** #229, #216, #210, #204, #196, #190 — zero touch `bvh_analyzer/`.
- **Formatter:** `.clang-format` at root (`Google`, 120 cols, 4-space indent, `BreakBeforeBraces: Custom`, `PointerAlignment: Left`, `AlignConsecutiveDeclarations: true`, `AlignConsecutiveAssignments: true`).

## 2. Target & Latent Upstream Bugs Found
- **Primary optimization target:** `bvh::BvhIntersect<FACTOR>::operator()` in `bvh_analyzer/bvh.h:230-319`
- **Shipped callers:** `bvh::Bvh<FACTOR>::CheckQuality` (`bvh_analyzer/bvh.h:91-92`) <- `bvh_analyzer/main.cpp:87`.
- **Latent bugs discovered (kept OUT of this single-topic perf PR per `BACKPORT.md` §3):**
  1. `bvh_analyzer/float3.h:165-167`: unqualified `abs(dirx)` resolves to C `::abs(int)`, truncating every normalized ray direction component with `|d| < 1` to `0`, clamping `invd` to `±100000` (verified on Sponza ray 0: `rcp((0.7048, -0.3980, -0.5872))` produced `(100000, -100000, -100000)` instead of `(1.4188, -2.5127, -1.7029)`).
  2. `bvh_analyzer/triangle.h:59`: checks `temp > ray.max_t` instead of `temp > t`, letting a farther triangle overwrite a closer hit when visited later.
  3. `bvh_analyzer/bvh.h:276-293`: `std::priority_queue<..., std::greater<...>>` min-heap pushed smallest-first onto a LIFO stack visits **farthest-first**. Flipping push order WITHOUT fixing `triangle.h:59` exposes bug #2: on Sponza BVH2 (14,084 hit rays), wrong closest hits jump from `67` to `571` (`1,008` on BVH4).

## 3. Portable Rattle Proofs (`rattle_opt/`)
- **Crates:** `//base:radeonrays_sdk_base`, `//opt:radeonrays_sdk_opt`, `//:radeonrays_sdk_bridge`, `//:libradeonrays_sdk_rattle.so`
- **Flags:** `#![targets("x86_64-linux")]`, `#![total]`, `proved = True`, **0 axioms**, **0 `unsafe`** bodies, **0 `dsp_core` duplicates** (`dup_scan.py --min 2 --extra rattle_opt`).
- **Reused from `@rattle_dsp_proofs//dsp_core`:** `add32`, `mul32`, `load_f32x8`, `store_f32x8`, `store_u32x8`, `Rattle.dsp_core.specs.Geom.{robust_min_spec, robust_max_spec}`, `Rattle.dsp_core.specs.Lanes.{lane_f32, clane_f32}`, `Rattle.dsp_core.specs.Lemmas.{Canon, SimdLanes, IntSimdLanes}`.
- **Proved properties:**
  - Regime B (0 ULP at `-ffp-contract=off`): `aabb_intersect_slab_f32_batch_opt` (AVX2 `f32x8`) matches `aabb_intersect_slab_f32_batch_base` / `aabb.h:72-81` (`a * b + c` unfused per `float3.h:142`) and hit flag `t0 <= t1`.
  - Regime A (exact integer/ordering): `bvh_order2_opt` matches `bvh_order2_base` and upstream `std::priority_queue<..., std::greater<...>>` min-heap-to-LIFO push order (including equal-distance tie preservation).
  - Regime A (bounds safety): `bvh_stack_push2_bounded` preserves existing stack entries `[0..sp)` and writes `[sp..sp+count)` iff `sp + count <= stack.len()`, otherwise returning `(sp, 1)` leaving `stack` unchanged.
- **Test verdict:**
  - `@rattle_dsp_proofs//dsp_core:dsp_core_test` PASSED (0.0s)
  - `//base:radeonrays_sdk_base_test` PASSED (0.0s)
  - `//opt:radeonrays_sdk_opt_test` PASSED (0.0s)
  - `//:radeonrays_sdk_bridge` & `//:libradeonrays_sdk_rattle.so` built cleanly (133 KB)
- **Codegen audit (`objdump -d bazel-bin/libradeonrays_sdk_rattle.so`):**
  - `radeonrays_sdk_opt::aabb_intersect_slab_f32_batch_opt`: **162 `ymm` AVX2 instructions, 0 `ud2` traps**
  - `rr_bvh_order2_opt`, `rr_bvh_stack_push2_bounded`: **0 `ud2` traps**
- **Rattle planted-bug check:**
  - Changed `let swap = both & (d1 < d0);` to `d1 <= d0` in `opt/src/lib.rt` -> `bazel test //opt:radeonrays_sdk_opt_test` FAILED TO BUILD (`bvh_order2_opt-returns-goal`). Restored -> PASSED.
- **Direct C++ FFI parity (`harness/test_rattle_ffi.cpp`, `-O3 -fno-fast-math -ffp-contract=off`):**
  - `PASS: slab_checks=4012 order_checks=144 stack_push_bounded=ok` (0 diffs vs `Aabb::Intersect` and `std::priority_queue`).
  - Rattle slab batch microbenchmark (`n=4096`, L2-resident): `base=4.22 us`, `avx2_opt=4.30 us` (`0.98x` — both auto-vectorized / memory-bound at `o3=True`).

## 4. Clean Native C++ Backport & Verification
*(Updated after Step 3 native backport & benchmark run)*
