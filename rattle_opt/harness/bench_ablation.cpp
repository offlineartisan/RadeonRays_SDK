// SPDX-License-Identifier: MIT
// Standalone baseline + ablation harness for bvh::BvhIntersect<FACTOR>::operator()
// Loads real OBJ triangles from resources/sponza.obj (or synthetic fallback), builds a
// top-down median-split BVH2 / BVH4 matching bvh::Bvh<FACTOR> layout, and compares:
//   1. Unmodified upstream BvhIntersect<FACTOR> (std::stack + std::priority_queue)
//   2. Allocation-free fixed stack + overflow fallback + insertion sort (same LIFO pop order)
//   3. Allocation-free + true front-to-back push order (without triangle.h fix -> measures bug!)
//   4. Allocation-free + true front-to-back push order (with temp > t check in triangle intersection)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <sstream>
#include <stack>
#include <string>
#include <vector>

#include "bvh.h"

namespace
{
using namespace bvh;

struct RawTri
{
    float3 v0, v1, v2;
    float3 centroid;
    Aabb   box;
    uint32_t id;
};

std::vector<RawTri> LoadObjTriangles(const char* path)
{
    std::ifstream in(path);
    if (!in.is_open())
    {
        std::cerr << "Failed to open OBJ: " << path << "\n";
        std::exit(1);
    }
    std::vector<float3> verts;
    std::vector<RawTri> tris;
    std::string         line;
    while (std::getline(in, line))
    {
        if (line.size() < 2) continue;
        if (line[0] == 'v' && line[1] == ' ')
        {
            std::istringstream iss(line.c_str() + 2);
            float              x, y, z;
            if (iss >> x >> y >> z) verts.emplace_back(x, y, z);
        } else if (line[0] == 'f' && line[1] == ' ')
        {
            std::istringstream iss(line.c_str() + 2);
            std::vector<int>   idx;
            std::string        tok;
            while (iss >> tok)
            {
                int vi = std::atoi(tok.c_str());
                if (vi < 0) vi = (int)verts.size() + 1 + vi;
                if (vi > 0 && (size_t)vi <= verts.size()) idx.push_back(vi - 1);
            }
            for (size_t i = 1; i + 1 < idx.size(); ++i)
            {
                RawTri tr;
                tr.v0       = verts[idx[0]];
                tr.v1       = verts[idx[i]];
                tr.v2       = verts[idx[i + 1]];
                tr.box      = Aabb().Grow(tr.v0).Grow(tr.v1).Grow(tr.v2);
                tr.centroid = (tr.v0 + tr.v1 + tr.v2) * (1.f / 3.f);
                tr.id       = (uint32_t)tris.size();
                tris.push_back(tr);
            }
        }
    }
    return tris;
}

template <uint32_t FACTOR>
struct TempNode
{
    std::vector<uint32_t> child_addr;
    std::vector<Aabb>     child_aabb;
    std::vector<bool>     child_is_prim;
    uint32_t              parent = kInvalidID;
};

template <uint32_t FACTOR>
void BuildBvhRec(std::vector<RawTri>& tris,
                 std::vector<uint32_t>& order,
                 uint32_t begin,
                 uint32_t end,
                 uint32_t parent,
                 std::vector<TempNode<FACTOR>>& nodes,
                 std::vector<Triangle>& prims,
                 uint32_t& out_addr,
                 bool& out_is_prim,
                 Aabb& out_aabb)
{
    uint32_t count = end - begin;
    if (count == 1)
    {
        const RawTri& tr = tris[order[begin]];
        out_addr         = (uint32_t)prims.size();
        out_is_prim      = true;
        out_aabb         = tr.box;
        prims.emplace_back(tr.v0, tr.v1, tr.v2, tr.id);
        return;
    }

    uint32_t node_idx = (uint32_t)nodes.size();
    nodes.emplace_back();
    nodes[node_idx].parent = parent;
    out_addr               = node_idx;
    out_is_prim            = false;

    // Partition range [begin, end) into up to FACTOR buckets via recursive midpoint/median split
    struct Range { uint32_t b, e; };
    std::vector<Range> ranges = {{begin, end}};
    while (ranges.size() < FACTOR)
    {
        int best = -1;
        uint32_t best_len = 1;
        for (size_t i = 0; i < ranges.size(); ++i)
        {
            uint32_t len = ranges[i].e - ranges[i].b;
            if (len > best_len)
            {
                best_len = len;
                best     = (int)i;
            }
        }
        if (best < 0) break;
        Range rg = ranges[best];
        Aabb cbox;
        for (uint32_t i = rg.b; i < rg.e; ++i) cbox.Grow(tris[order[i]].centroid);
        float3 ext  = cbox.Extents();
        int    axis = (ext.x >= ext.y && ext.x >= ext.z) ? 0 : (ext.y >= ext.z ? 1 : 2);
        uint32_t mid = rg.b + (rg.e - rg.b) / 2;
        std::nth_element(order.begin() + rg.b,
                         order.begin() + mid,
                         order.begin() + rg.e,
                         [&](uint32_t a, uint32_t b) {
                             return tris[a].centroid[axis] < tris[b].centroid[axis];
                         });
        ranges[best] = {rg.b, mid};
        ranges.insert(ranges.begin() + best + 1, {mid, rg.e});
    }

    Aabb total;
    for (auto& rg : ranges)
    {
        uint32_t caddr;
        bool     cis_prim;
        Aabb     caabb;
        BuildBvhRec<FACTOR>(tris, order, rg.b, rg.e, node_idx, nodes, prims, caddr, cis_prim, caabb);
        nodes[node_idx].child_addr.push_back(caddr);
        nodes[node_idx].child_aabb.push_back(caabb);
        nodes[node_idx].child_is_prim.push_back(cis_prim);
        total.Grow(caabb);
    }
    out_aabb = total;
}

template <uint32_t FACTOR>
Bvh<FACTOR> BuildBvh(std::vector<RawTri> tris)
{
    std::vector<uint32_t> order(tris.size());
    std::iota(order.begin(), order.end(), 0u);
    std::vector<TempNode<FACTOR>> tmp_nodes;
    std::vector<Triangle>         prims;
    uint32_t                      root_addr;
    bool                          root_is_prim;
    Aabb                          root_box;
    BuildBvhRec<FACTOR>(tris, order, 0, (uint32_t)tris.size(), kInvalidID, tmp_nodes, prims, root_addr, root_is_prim, root_box);

    Bvh<FACTOR> out(tmp_nodes.size(), prims.size());
    out.TransformBvh(
        [&](void const*, void const*, BvhNode<FACTOR>* dst_nodes, Triangle* dst_prims, size_t, size_t) {
            for (size_t i = 0; i < tmp_nodes.size(); ++i)
            {
                dst_nodes[i].children_count = (uint32_t)tmp_nodes[i].child_addr.size();
                dst_nodes[i].parent         = tmp_nodes[i].parent;
                dst_nodes[i].flag           = 0;
                for (uint32_t c = 0; c < dst_nodes[i].children_count; ++c)
                {
                    dst_nodes[i].children_addr[c]    = tmp_nodes[i].child_addr[c];
                    dst_nodes[i].children_aabb[c]    = tmp_nodes[i].child_aabb[c];
                    dst_nodes[i].children_is_prim[c] = tmp_nodes[i].child_is_prim[c];
                }
            }
            for (size_t i = 0; i < prims.size(); ++i) dst_prims[i] = prims[i];
        },
        nullptr,
        nullptr);
    return out;
}

template <uint32_t FACTOR>
uint32_t ComputeMaxDepth(const Bvh<FACTOR>& bvh, uint32_t addr = 0u, uint32_t d = 1u)
{
    const auto& node = bvh.Nodes()[addr];
    uint32_t    best = d;
    for (uint32_t i = 0; i < node.children_count; ++i)
    {
        if (!node.children_is_prim[i])
            best = std::max(best, ComputeMaxDepth(bvh, node.children_addr[i], d + 1u));
    }
    return best;
}

// Variant A: allocation-free fixed stack + insertion sort, SAME pop order as upstream (push ascending -> pop descending)
template <uint32_t FACTOR, bool FRONT_TO_BACK, bool FIX_TRI_T>
struct BvhIntersectOpt
{
    BvhIntersectOpt(const Bvh<FACTOR>& bvh, QueryType type) : bvh_(bvh), type_(type) {}

    static bool TriIntersectFixed(const Triangle& tri, const Ray& ray, float2& uv, float& t)
    {
        float3 dir    = float3(ray.direction[0], ray.direction[1], ray.direction[2]);
        float3 origin = float3(ray.origin[0], ray.origin[1], ray.origin[2]);
        float3 e1     = tri.v1 - tri.v0;
        float3 e2     = tri.v2 - tri.v0;
        float3 s1     = cross(dir, e2);
        float  denom  = dot(s1, e1);
        if (denom == 0.f) return false;
        float  invd = 1.0f / denom;
        float3 d    = origin - tri.v0;
        float  b1   = dot(d, s1) * invd;
        float3 s2   = cross(d, e1);
        float  b2   = dot(dir, s2) * invd;
        float  temp = dot(e2, s2) * invd;
        if ((b1 < 0.f) || (b1 > 1.f) || (b2 < 0.f) || (b1 + b2 > 1.f) || (temp < ray.min_t) || (temp > t))
            return false;
        uv.x = b1;
        uv.y = b2;
        t    = temp;
        return true;
    }

    Hit operator()(const Ray& r) const
    {
        Hit isect;
        float3 origin = {r.origin[0], r.origin[1], r.origin[2]};
        float3 dir    = {r.direction[0], r.direction[1], r.direction[2]};
        stats_.Reset();

        auto const& nodes     = bvh_.Nodes();
        auto const& triangles = bvh_.Primitives();

        float3 invd   = rcp(dir);
        float3 oxinvd = -origin * invd;

        using StackEntry = std::pair<uint32_t, bool>;
        constexpr size_t kFixedStackCapacity = 64u;
        StackEntry       fixed_stack[kFixedStackCapacity];
        size_t           fixed_size = 0u;
        std::vector<StackEntry> overflow_stack;

        fixed_stack[fixed_size++] = {bvh_.Root(), false};
        float t                   = r.max_t;

        while (fixed_size > 0u || !overflow_stack.empty())
        {
            StackEntry node_index;
            if (!overflow_stack.empty())
            {
                node_index = overflow_stack.back();
                overflow_stack.pop_back();
            } else
            {
                node_index = fixed_stack[--fixed_size];
            }

            if (!node_index.second)
            {
                const BvhNode<FACTOR>& node = nodes[node_index.first];
                stats_.num_internal_node_tests += 1;
                stats_.num_aabb_tests += node.children_count;

                struct SortedEntry
                {
                    float      dist;
                    StackEntry entry;
                };
                SortedEntry tested[FACTOR];
                uint32_t    tested_count = 0u;

                for (uint32_t i = 0; i < node.children_count; i++)
                {
                    const Aabb& aabb = node.children_aabb[i];
                    float2      dist = aabb.Intersect(invd, oxinvd, r.min_t, t);
                    if (dist.x <= dist.y)
                    {
                        SortedEntry cur{dist.x, StackEntry{node.children_addr[i], node.children_is_prim[i]}};
                        uint32_t    j = tested_count++;
                        if constexpr (FRONT_TO_BACK)
                        {
                            // Push farthest first so nearest is popped first
                            while (j > 0u && tested[j - 1u].dist < cur.dist)
                            {
                                tested[j] = tested[j - 1u];
                                --j;
                            }
                        } else
                        {
                            // Preserve upstream pop order (push nearest first, pop farthest first)
                            while (j > 0u && tested[j - 1u].dist > cur.dist)
                            {
                                tested[j] = tested[j - 1u];
                                --j;
                            }
                        }
                        tested[j] = cur;
                    }
                }

                if (overflow_stack.empty() && fixed_size + tested_count <= kFixedStackCapacity)
                {
                    for (uint32_t i = 0; i < tested_count; ++i)
                    {
                        fixed_stack[fixed_size++] = tested[i].entry;
                    }
                } else
                {
                    for (uint32_t i = 0; i < tested_count; ++i)
                    {
                        if (overflow_stack.empty() && fixed_size < kFixedStackCapacity)
                        {
                            fixed_stack[fixed_size++] = tested[i].entry;
                        } else
                        {
                            overflow_stack.push_back(tested[i].entry);
                        }
                    }
                }
            } else
            {
                const Triangle& triangle = triangles[node_index.first];
                stats_.num_leaf_node_tests += 1;
                stats_.num_triangle_tests += 1;
                float2 uv;
                bool   hit = FIX_TRI_T ? TriIntersectFixed(triangle, r, uv, t) : triangle.Intersect(r, uv, t);
                if (hit)
                {
                    isect.inst_id = 0u;
                    isect.prim_id = triangle.prim_id;
                    isect.uv[0]   = uv.x;
                    isect.uv[1]   = uv.y;
                    if (type_ == QueryType::kAnyHit) break;
                }
            }
        }
        return isect;
    }

    const TraversalStats& stats() const { return stats_; }

private:
    const Bvh<FACTOR>&     bvh_;
    QueryType              type_;
    mutable TraversalStats stats_;
};

bool SameHit(const Hit& a, const Hit& b)
{
    if (a.inst_id != b.inst_id || a.prim_id != b.prim_id) return false;
    if (a.inst_id == kInvalidID) return true;
    return a.uv[0] == b.uv[0] && a.uv[1] == b.uv[1];
}

std::vector<Ray> MakeSponzaRays(const std::vector<RawTri>& tris, uint32_t w, uint32_t h)
{
    Aabb scene;
    for (const auto& tr : tris) scene.Grow(tr.box);
    float3 center = scene.Center();
    float3 ext    = scene.Extents();
    std::cout << "Scene bbox: " << scene << " extents=" << ext.x << "," << ext.y << "," << ext.z << "\n";
    float3 orig(center.x - ext.x * 0.35f, center.y - ext.y * 0.1f, center.z);
    float3 fwd(1.f, 0.05f, 0.02f);
    fwd.normalize();
    float3 world_up(0.f, 1.f, 0.f);
    float3 right = cross(fwd, world_up);
    right.normalize();
    float3 up = cross(right, fwd);
    up.normalize();

    std::vector<Ray> rays;
    rays.reserve((size_t)w * h);
    for (uint32_t y = 0; y < h; ++y)
    {
        float v = (2.f * (y + 0.5f) / h - 1.f) * 0.65f;
        for (uint32_t x = 0; x < w; ++x)
        {
            float  u = (2.f * (x + 0.5f) / w - 1.f) * 0.9f;
            float3 d = fwd + right * u + up * v;
            d.normalize();
            Ray r;
            r.origin[0]    = orig.x;
            r.origin[1]    = orig.y;
            r.origin[2]    = orig.z;
            r.min_t        = 1e-3f;
            r.direction[0] = d.x;
            r.direction[1] = d.y;
            r.direction[2] = d.z;
            r.max_t        = ext.x * 4.f;
            rays.push_back(r);
        }
    }
    return rays;
}

template <typename Fn>
double BenchMedianMs(Fn&& fn, int warmup, int rounds, volatile uint64_t& sink)
{
    for (int i = 0; i < warmup; ++i) sink += fn();
    std::vector<double> ms;
    ms.reserve(rounds);
    for (int i = 0; i < rounds; ++i)
    {
        auto t0 = std::chrono::steady_clock::now();
        sink += fn();
        auto t1 = std::chrono::steady_clock::now();
        ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    std::sort(ms.begin(), ms.end());
    return ms[ms.size() / 2];
}

template <uint32_t FACTOR>
void RunSuite(const std::vector<RawTri>& tris, const std::vector<Ray>& rays, const char* label)
{
    auto bvh = BuildBvh<FACTOR>(tris);
    std::cout << "\n=== " << label << " (FACTOR=" << FACTOR << ", nodes=" << bvh.Nodes().size()
              << ", tris=" << bvh.Primitives().size() << ", max_depth=" << ComputeMaxDepth(bvh)
              << ", rays=" << rays.size() << ") ===\n";

    std::vector<Hit>            h_base(rays.size()), h_same(rays.size()), h_ftb_bug(rays.size()), h_ftb_fix(rays.size());
    TraversalStats              s_base, s_same, s_ftb_bug, s_ftb_fix;

    auto run_base = [&]() -> uint64_t {
        TraversalStats tot;
        uint64_t       chk = 0;
        for (size_t i = 0; i < rays.size(); ++i)
        {
            BvhIntersect<FACTOR> isect(bvh, QueryType::kClosestHit);
            h_base[i] = isect(rays[i]);
            tot.Add(isect.stats());
            chk += h_base[i].prim_id;
        }
        s_base = tot;
        return chk;
    };
    auto run_same = [&]() -> uint64_t {
        TraversalStats tot;
        uint64_t       chk = 0;
        for (size_t i = 0; i < rays.size(); ++i)
        {
            BvhIntersectOpt<FACTOR, false, false> isect(bvh, QueryType::kClosestHit);
            h_same[i] = isect(rays[i]);
            tot.Add(isect.stats());
            chk += h_same[i].prim_id;
        }
        s_same = tot;
        return chk;
    };
    auto run_ftb_bug = [&]() -> uint64_t {
        TraversalStats tot;
        uint64_t       chk = 0;
        for (size_t i = 0; i < rays.size(); ++i)
        {
            BvhIntersectOpt<FACTOR, true, false> isect(bvh, QueryType::kClosestHit);
            h_ftb_bug[i] = isect(rays[i]);
            tot.Add(isect.stats());
            chk += h_ftb_bug[i].prim_id;
        }
        s_ftb_bug = tot;
        return chk;
    };
    auto run_ftb_fix = [&]() -> uint64_t {
        TraversalStats tot;
        uint64_t       chk = 0;
        for (size_t i = 0; i < rays.size(); ++i)
        {
            BvhIntersectOpt<FACTOR, true, true> isect(bvh, QueryType::kClosestHit);
            h_ftb_fix[i] = isect(rays[i]);
            tot.Add(isect.stats());
            chk += h_ftb_fix[i].prim_id;
        }
        s_ftb_fix = tot;
        return chk;
    };

    volatile uint64_t sink = 0;
    run_base();
    run_same();
    run_ftb_bug();
    run_ftb_fix();

    size_t diff_same = 0, diff_ftb_bug = 0, diff_ftb_fix = 0;
    size_t hit_count = 0;
    for (size_t i = 0; i < rays.size(); ++i)
    {
        if (h_base[i].inst_id != kInvalidID) ++hit_count;
        if (!SameHit(h_base[i], h_same[i])) ++diff_same;
        if (!SameHit(h_base[i], h_ftb_bug[i])) ++diff_ftb_bug;
        if (!SameHit(h_base[i], h_ftb_fix[i])) ++diff_ftb_fix;
    }

    std::cout << "Hit rays: " << hit_count << "/" << rays.size() << "\n";
    std::cout << "Diffs vs upstream: same_order=" << diff_same
              << " ftb_no_tri_fix=" << diff_ftb_bug
              << " ftb_with_tri_fix=" << diff_ftb_fix << "\n";
    std::cout << "Avg node tests: upstream=" << (s_base.num_internal_node_tests / rays.size())
              << " same=" << (s_same.num_internal_node_tests / rays.size())
              << " ftb_no_tri_fix=" << (s_ftb_bug.num_internal_node_tests / rays.size())
              << " ftb_with_tri_fix=" << (s_ftb_fix.num_internal_node_tests / rays.size()) << "\n";
    std::cout << "Avg tri  tests: upstream=" << (s_base.num_triangle_tests / rays.size())
              << " same=" << (s_same.num_triangle_tests / rays.size())
              << " ftb_no_tri_fix=" << (s_ftb_bug.num_triangle_tests / rays.size())
              << " ftb_with_tri_fix=" << (s_ftb_fix.num_triangle_tests / rays.size()) << "\n";

    // Also measure closest-hit truth against ftb_with_tri_fix
    size_t base_wrong_vs_fix = 0, ftb_bug_wrong_vs_fix = 0;
    for (size_t i = 0; i < rays.size(); ++i)
    {
        if (!SameHit(h_base[i], h_ftb_fix[i])) ++base_wrong_vs_fix;
        if (!SameHit(h_ftb_bug[i], h_ftb_fix[i])) ++ftb_bug_wrong_vs_fix;
    }
    std::cout << "Hits differing from true closest (ftb+tri_fix): upstream=" << base_wrong_vs_fix
              << " ftb_no_tri_fix=" << ftb_bug_wrong_vs_fix << "\n";

    double t_base    = BenchMedianMs(run_base, 3, 21, sink);
    double t_same    = BenchMedianMs(run_same, 3, 21, sink);
    double t_ftb_fix = BenchMedianMs(run_ftb_fix, 3, 21, sink);
    std::cout << std::fixed << std::setprecision(3)
              << "Median ms (21 rounds): upstream=" << t_base
              << "  alloc_free_same_order=" << t_same << " (" << (t_base / t_same) << "x)"
              << "  alloc_free_ftb_fix=" << t_ftb_fix << " (" << (t_base / t_ftb_fix) << "x)\n";
}
}  // namespace

int main()
{
    auto tris = LoadObjTriangles("resources/sponza.obj");
    auto rays = MakeSponzaRays(tris, 160, 90);
    std::cout << "Loaded sponza.obj triangles: " << tris.size() << ", rays: " << rays.size() << "\n";
    RunSuite<2u>(tris, rays, "Sponza BVH2");
    RunSuite<4u>(tris, rays, "Sponza BVH4");
    return 0;
}
