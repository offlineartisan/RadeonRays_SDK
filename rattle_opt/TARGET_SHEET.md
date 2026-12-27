# Target Sheet — `GPUOpen-LibrariesAndSDKs/RadeonRays_SDK`

## Integration & Policy Rules
- **Upstream repository:** `GPUOpen-LibrariesAndSDKs/RadeonRays_SDK`
- **Base branch:** `master` (HEAD `c8890b9 Fix typedefs for C (#221)`)
- **Root license:** MIT (`LICENSE`, Copyright (c) 2021 Advanced Micro Devices, Inc.)
- **Target file licenses:** MIT (`bvh_analyzer/bvh.h`, `bvh_analyzer/aabb.h`, `bvh_analyzer/float3.h`, `bvh_analyzer/triangle.h`, Copyright (c) 2020 Advanced Micro Devices, Inc.)
- **Effective license:** MIT (permissive; `rattle-opt` may be published after sanitization)
- **AI policy:** None found in repo (`README.md`, `CI_WORKFLOW.md`, no `CONTRIBUTING.md`, no `AGENTS.md`, no `.github/`).
- **Issue-first rule:** None.
- **CLA / DCO:** None required.
- **PR template:** None (no `.github/PULL_REQUEST_TEMPLATE.md`).
- **Formatter:** `.clang-format` at repo root (`BasedOnStyle: Google`, `ColumnLimit: 120`, `IndentWidth: 4`, `BreakBeforeBraces: Custom`, `PointerAlignment: Left`, `AlignConsecutiveDeclarations: true`, `AlignConsecutiveAssignments: true`). `clang-format` 23.1.5 installed.
- **Open PRs:** #229, #216, #210, #204, #196, #190 — **0** touch `bvh_analyzer/`.

## Target Functions & Callers
- **Primary target:** `bvh::BvhIntersect<FACTOR>::operator()` in `bvh_analyzer/bvh.h:230-319`
- **Shipped callers:** `bvh::Bvh<FACTOR>::CheckQuality` (`bvh_analyzer/bvh.h:91-92`) <- `main()` (`bvh_analyzer/main.cpp:87`)
- **Build target:** `bvh_analyzer` (`bvh_analyzer/CMakeLists.txt`, `add_subdirectory(bvh_analyzer)` in root `CMakeLists.txt:74`), zero external deps (optional OpenMP). Main Vulkan/DX12 library in `src/core/` requires `spdlog` (not installed here).
- **Related latent bugs discovered (NOT mixed into the perf PR):**
  1. `bvh_analyzer/float3.h:165-167`: unqualified `abs(dirx)` calls C `::abs(int)` (truncating every unit-length ray direction component `|d| < 1` to `0`, turning `invd` into `±100000`).
  2. `bvh_analyzer/triangle.h:59`: checks `temp > ray.max_t` instead of `temp > t`, letting farther triangles overwrite closer hits when visited later.
  3. `bvh_analyzer/bvh.h:276-293`: `std::priority_queue<..., std::greater<...>>` min-heap popped smallest-first onto a LIFO stack visits **farthest-first** instead of front-to-back. Changing pop order without fixing `triangle.h:59` dramatically increases wrong closest-hit overwrites (measured: 67 -> 571 wrong hits out of 14,084 on Sponza BVH2).

## Scope Decision (Single Topic — `BACKPORT.md` §3)
- Keep this PR strictly focused on **eliminating per-ray `std::stack` and per-node `std::priority_queue<..., std::vector<...>>` heap allocations** in `bvh::BvhIntersect<FACTOR>::operator()` (`bvh_analyzer/bvh.h`) using:
  - Fixed stack array `StackEntry fixed_stack[kFixedStackCapacity]` (`kFixedStackCapacity = 64`) with a dynamic `std::vector<StackEntry> overflow_stack` fallback for arbitrarily deep trees / large branching factors (never overflows).
  - Stack-allocated `SortedEntry tested[FACTOR]` + insertion sort preserving the **exact upstream LIFO push/pop order** (0 hit diffs, 0 `TraversalStats` diffs, zero exposure of the `triangle.h:59` overwrite bug).
  - Guard `node.children_count` loop remains faithful to upstream (note: assumes valid BVH where `children_count <= FACTOR`; `IsValid()` / `Transform2` enforce this; check `std::min` / bounds if needed).
- Document the three latent bugs (`float3.h` `abs`, `triangle.h` `temp > ray.max_t`, `bvh.h` LIFO inversion) honestly as out-of-scope observations without mixing fixes into the perf PR.

## Execution Targets & Verification Coverage
- **Host:** AMD Ryzen 9 7900X3D 12-Core Processor, x86-64 Linux, GCC 16.2.1 (`g++ -O3 -std=c++17`), Clang-Format 23.1.5, Bazel 8.4.2, Rattle built at `rattle/build/rattle`.
- **FP contraction:** `bvh_analyzer/float3.h:142` defines `fma(v1, v2, v3) = v1 * v2 + v3` (unfused multiply-add); test both default `-O3` and `-O3 -ffp-contract=off`.
- **Contract regime:**
  - **Regime A:** Exact fixed-stack / overflow-fallback push-pop semantics & bounded insertion sort (`0` diff on length, elements, and order).
  - **Regime B:** Exact IEEE-754 `Aabb::Intersect` slab math (`mul32` + `add32` + `vmin`/`vmax` + `fminf`/`fmaxf`, `0 ULP` at `-ffp-contract=off`).
- **Sanitizers & stack audit:** ASan + UBSan on native tests + `-fstack-usage` on `bvh_analyzer/main.cpp`.
- **Not tested:** Vulkan/DX12 GPU backends (`src/core/`), Windows/macOS, ARM64.

## Stack Budget
- `kFixedStackCapacity = 64` × `sizeof(StackEntry)` (8 bytes) = 512 bytes.
- `tested[FACTOR]` × `sizeof(SortedEntry)` (12–16 bytes) = 24–32 bytes for `FACTOR=2`, 48–64 bytes for `FACTOR=4`, 96–128 bytes for `FACTOR=8`.
- `overflow_stack` header = 24 bytes (zero heap allocations when depth/stack stays within 64 entries).
- Total extra stack frame per `BvhIntersect::operator()` call: ~600 bytes (tiny, safe even for small thread stacks).
