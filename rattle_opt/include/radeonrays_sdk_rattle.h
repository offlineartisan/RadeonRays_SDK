/* SPDX-License-Identifier: MIT */
#ifndef RADEONRAYS_SDK_RATTLE_H
#define RADEONRAYS_SDK_RATTLE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Batch IEEE-754 AABB slab intersection matching bvh_analyzer/aabb.h:72-81
 * with unfused fma(a, b, c) = a * b + c (bvh_analyzer/float3.h:142).
 *
 * Preconditions:
 *   - All input and output slices have identical length `n`.
 *   - Output slices do not alias each other or any input slice.
 */
void rr_aabb_intersect_slab_f32_base(
    const float* pmin_x_ptr, size_t pmin_x_len,
    const float* pmin_y_ptr, size_t pmin_y_len,
    const float* pmin_z_ptr, size_t pmin_z_len,
    const float* pmax_x_ptr, size_t pmax_x_len,
    const float* pmax_y_ptr, size_t pmax_y_len,
    const float* pmax_z_ptr, size_t pmax_z_len,
    float idx, float idy, float idz,
    float iox, float ioy, float ioz,
    float min_t, float max_t,
    float* t0_out_ptr, size_t t0_out_len,
    float* t1_out_ptr, size_t t1_out_len,
    uint32_t* hit_out_ptr, size_t hit_out_len);

void rr_aabb_intersect_slab_f32_opt(
    const float* pmin_x_ptr, size_t pmin_x_len,
    const float* pmin_y_ptr, size_t pmin_y_len,
    const float* pmin_z_ptr, size_t pmin_z_len,
    const float* pmax_x_ptr, size_t pmax_x_len,
    const float* pmax_y_ptr, size_t pmax_y_len,
    const float* pmax_z_ptr, size_t pmax_z_len,
    float idx, float idy, float idz,
    float iox, float ioy, float ioz,
    float min_t, float max_t,
    float* t0_out_ptr, size_t t0_out_len,
    float* t1_out_ptr, size_t t1_out_len,
    uint32_t* hit_out_ptr, size_t hit_out_len);

/*
 * Exact 2-child BVH2 LIFO push ordering (preserves upstream min-heap-to-LIFO pop order).
 * Writes [count, first_entry, second_entry] to `out` (requires `out_len == 3`).
 */
void rr_bvh_order2_base(
    uint32_t hit0, uint32_t d0, uint32_t e0,
    uint32_t hit1, uint32_t d1, uint32_t e1,
    uint32_t* out_ptr, size_t out_len);

void rr_bvh_order2_opt(
    uint32_t hit0, uint32_t d0, uint32_t e0,
    uint32_t hit1, uint32_t d1, uint32_t e1,
    uint32_t* out_ptr, size_t out_len);

/*
 * Bounded fixed-stack push of 0..2 entries onto `stack[0..stack_len)`.
 * Writes [new_sp, overflow] to `status` (requires `status_len == 2`, `sp <= stack_len`, `count <= 2`).
 */
void rr_bvh_stack_push2_bounded(
    uint32_t* stack_ptr, size_t stack_len,
    size_t sp, size_t count,
    uint32_t e0, uint32_t e1,
    uint32_t* status_ptr, size_t status_len);

#ifdef __cplusplus
}
#endif

#endif /* RADEONRAYS_SDK_RATTLE_H */
