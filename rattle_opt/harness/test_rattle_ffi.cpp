// SPDX-License-Identifier: MIT
// Direct C++ FFI parity harness: calls proved libradeonrays_sdk_rattle.so kernels
// alongside bvh_analyzer's real Aabb::Intersect and BvhIntersect<2> logic.
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <vector>

#include "aabb.h"
#include "radeonrays_sdk_rattle.h"

namespace
{
using namespace bvh;

bool BitsEq(float a, float b)
{
    uint32_t ua = 0, ub = 0;
    std::memcpy(&ua, &a, sizeof(ua));
    std::memcpy(&ub, &b, sizeof(ub));
    if (std::isnan(a) && std::isnan(b)) return true;
    return ua == ub;
}

uint32_t XorShift32(uint32_t& s)
{
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
}

float RandRange(uint32_t& s, float lo, float hi)
{
    float u = (XorShift32(s) & 0x00FFFFFFu) / float(0x01000000u);
    return lo + (hi - lo) * u;
}

}  // namespace

int main()
{
    constexpr size_t kN = 1003;  // Odd length exercising 8-lane SIMD main loop + 3-element scalar tail
    std::vector<float> min_x(kN), min_y(kN), min_z(kN);
    std::vector<float> max_x(kN), max_y(kN), max_z(kN);

    uint32_t rng = 0x12345678u;
    for (size_t i = 0; i < kN; ++i)
    {
        float ax = RandRange(rng, -50.f, 50.f);
        float ay = RandRange(rng, -50.f, 50.f);
        float az = RandRange(rng, -50.f, 50.f);
        min_x[i] = ax;
        min_y[i] = ay;
        min_z[i] = az;
        max_x[i] = ax + RandRange(rng, 0.f, 20.f);
        max_y[i] = ay + RandRange(rng, 0.f, 20.f);
        max_z[i] = az + RandRange(rng, 0.f, 20.f);
    }

    // Edge cases: point box, degenerate box, negative-zero, behind ray, exact boundary
    min_x[0] = max_x[0] = 2.f;
    min_y[0] = max_y[0] = 0.f;
    min_z[0] = max_z[0] = 0.f;
    min_x[1] = -0.0f;
    max_x[1] = 0.0f;
    min_x[2] = -100.f;
    max_x[2] = -50.f;
    min_x[3] = 1e6f;
    max_x[3] = 1e6f + 1.f;

    struct RayCase { float3 o, d; float min_t, max_t; const char* name; };
    RayCase cases[] = {
        {float3(0, 0, 0), float3(1, 0.25f, -0.5f), 0.001f, 1000.f, "pos_diag"},
        {float3(10, -5, 3), float3(-0.7f, 0.3f, -0.6f), 0.0f, 500.f, "neg_diag"},
        {float3(-20, 0, 0), float3(1.0f, 1e-6f, -1e-6f), 0.0f, 200.f, "near_axis"},
        {float3(0, 0, 0), float3(0, 0, 1.0f), 0.0f, 100.f, "z_axis"},
    };

    std::vector<float> t0_base(kN), t1_base(kN), t0_opt(kN), t1_opt(kN);
    std::vector<uint32_t> h_base(kN), h_opt(kN);

    size_t total_slab_checks = 0;
    for (const auto& rc : cases)
    {
        // Use std::abs-safe reciprocal matching real normalized ray directions
        const float ooeps = 1e-5f;
        float3 invd(
            1.f / (std::abs(rc.d.x) > ooeps ? rc.d.x : std::copysign(ooeps, rc.d.x)),
            1.f / (std::abs(rc.d.y) > ooeps ? rc.d.y : std::copysign(ooeps, rc.d.y)),
            1.f / (std::abs(rc.d.z) > ooeps ? rc.d.z : std::copysign(ooeps, rc.d.z)));
        float3 ox = -rc.o * invd;

        rr_aabb_intersect_slab_f32_base(
            min_x.data(), kN, min_y.data(), kN, min_z.data(), kN,
            max_x.data(), kN, max_y.data(), kN, max_z.data(), kN,
            invd.x, invd.y, invd.z, ox.x, ox.y, ox.z, rc.min_t, rc.max_t,
            t0_base.data(), kN, t1_base.data(), kN, h_base.data(), kN);
        rr_aabb_intersect_slab_f32_opt(
            min_x.data(), kN, min_y.data(), kN, min_z.data(), kN,
            max_x.data(), kN, max_y.data(), kN, max_z.data(), kN,
            invd.x, invd.y, invd.z, ox.x, ox.y, ox.z, rc.min_t, rc.max_t,
            t0_opt.data(), kN, t1_opt.data(), kN, h_opt.data(), kN);

        for (size_t i = 0; i < kN; ++i)
        {
            Aabb box(float3(min_x[i], min_y[i], min_z[i]), float3(max_x[i], max_y[i], max_z[i]));
            float2 d = box.Intersect(invd, ox, rc.min_t, rc.max_t);
            uint32_t href = (d.x <= d.y) ? 1u : 0u;
            if (!BitsEq(t0_base[i], t0_opt[i]) || !BitsEq(t1_base[i], t1_opt[i]) || h_base[i] != h_opt[i])
            {
                std::cerr << "FAIL base vs opt mismatch at " << rc.name << "[" << i << "]\n";
                return 1;
            }
            if (!BitsEq(d.x, t0_opt[i]) || !BitsEq(d.y, t1_opt[i]) || href != h_opt[i])
            {
                std::cerr << "FAIL cpp vs rattle_opt mismatch at " << rc.name << "[" << i << "]"
                          << " cpp=(" << d.x << "," << d.y << "," << href << ")"
                          << " opt=(" << t0_opt[i] << "," << t1_opt[i] << "," << h_opt[i] << ")\n";
                return 1;
            }
            ++total_slab_checks;
        }
    }

    // Verify rr_bvh_order2_base / opt against upstream std::priority_queue<..., std::greater<...>>
    size_t order_checks = 0;
    for (uint32_t h0 = 0; h0 <= 1; ++h0)
        for (uint32_t h1 = 0; h1 <= 1; ++h1)
            for (uint32_t d0 = 0; d0 <= 5; ++d0)
                for (uint32_t d1 = 0; d1 <= 5; ++d1)
                {
                    uint32_t ob[3] = {0, 0, 0}, oo[3] = {0, 0, 0};
                    rr_bvh_order2_base(h0, d0, 100u, h1, d1, 200u, ob, 3);
                    rr_bvh_order2_opt(h0, d0, 100u, h1, d1, 200u, oo, 3);
                    using Entry = std::pair<uint32_t, uint32_t>;
                    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
                    if (h0) pq.push({d0, 100u});
                    if (h1) pq.push({d1, 200u});
                    uint32_t ref[3] = {(uint32_t)pq.size(), 0, 0};
                    if (!pq.empty()) { ref[1] = pq.top().second; pq.pop(); }
                    if (!pq.empty()) { ref[2] = pq.top().second; pq.pop(); }
                    if (ob[0] != oo[0] || ob[1] != oo[1] || ob[2] != oo[2] ||
                        oo[0] != ref[0] || oo[1] != ref[1] || oo[2] != ref[2])
                    {
                        std::cerr << "FAIL order2 mismatch h0=" << h0 << " h1=" << h1
                                  << " d0=" << d0 << " d1=" << d1 << "\n";
                        return 1;
                    }
                    ++order_checks;
                }

    // Verify rr_bvh_stack_push2_bounded
    uint32_t st[4] = {10, 20, 30, 40};
    uint32_t status[2] = {0, 0};
    rr_bvh_stack_push2_bounded(st, 4, 2, 2, 77, 88, status, 2);
    assert(status[0] == 4 && status[1] == 0);
    assert(st[0] == 10 && st[1] == 20 && st[2] == 77 && st[3] == 88);
    rr_bvh_stack_push2_bounded(st, 4, 3, 2, 99, 100, status, 2);
    assert(status[0] == 3 && status[1] == 1);
    assert(st[3] == 88);  // untouched on overflow

    // Quick pinned slab kernel microbenchmark: upstream scalar vs Rattle base vs Rattle AVX2 opt
    constexpr size_t kBN = 4096;
    std::vector<float> bx0(kBN), by0(kBN), bz0(kBN), bx1(kBN), by1(kBN), bz1(kBN);
    std::vector<float> ot0(kBN), ot1(kBN);
    std::vector<uint32_t> oh(kBN);
    for (size_t i = 0; i < kBN; ++i)
    {
        bx0[i] = RandRange(rng, -50.f, 50.f);
        by0[i] = RandRange(rng, -50.f, 50.f);
        bz0[i] = RandRange(rng, -50.f, 50.f);
        bx1[i] = bx0[i] + RandRange(rng, 0.5f, 10.f);
        by1[i] = by0[i] + RandRange(rng, 0.5f, 10.f);
        bz1[i] = bz0[i] + RandRange(rng, 0.5f, 10.f);
    }
    volatile uint32_t sink = 0;
    auto bench = [&](auto&& fn) {
        for (int w = 0; w < 20; ++w) fn();
        std::vector<double> us;
        for (int r = 0; r < 50; ++r)
        {
            auto t0 = std::chrono::steady_clock::now();
            fn();
            auto t1 = std::chrono::steady_clock::now();
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        return us[us.size() / 2];
    };
    float3 invd(1.2f, -1.5f, 0.9f), ox(3.f, -2.f, 1.f);
    double m_base = bench([&]() {
        rr_aabb_intersect_slab_f32_base(
            bx0.data(), kBN, by0.data(), kBN, bz0.data(), kBN,
            bx1.data(), kBN, by1.data(), kBN, bz1.data(), kBN,
            invd.x, invd.y, invd.z, ox.x, ox.y, ox.z, 0.001f, 1000.f,
            ot0.data(), kBN, ot1.data(), kBN, oh.data(), kBN);
        sink += oh[kBN - 1];
    });
    double m_opt = bench([&]() {
        rr_aabb_intersect_slab_f32_opt(
            bx0.data(), kBN, by0.data(), kBN, bz0.data(), kBN,
            bx1.data(), kBN, by1.data(), kBN, bz1.data(), kBN,
            invd.x, invd.y, invd.z, ox.x, ox.y, ox.z, 0.001f, 1000.f,
            ot0.data(), kBN, ot1.data(), kBN, oh.data(), kBN);
        sink += oh[kBN - 1];
    });

    std::cout << "PASS: slab_checks=" << total_slab_checks
              << " order_checks=" << order_checks
              << " stack_push_bounded=ok\n";
    std::cout << std::fixed << std::setprecision(2)
              << "Rattle FFI slab batch (n=" << kBN << "): base=" << m_base << " us, avx2_opt="
              << m_opt << " us (" << (m_base / m_opt) << "x)\n";
    return 0;
}
