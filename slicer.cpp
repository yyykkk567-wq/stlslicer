#include "slicer.h"
#include "mesh_repair.h"
#include "mesh_utils.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <QDebug>
#include <QFile>
#include <QTextStream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

constexpr int kMaxStepsCap = 4096;

enum class ClosestFeature : uint8_t {
    Face = 0,
    Edge01,
    Edge12,
    Edge20,
    Vert0,
    Vert1,
    Vert2
};

// 点到三角形最近点（返回距离平方、最近点 qOut，以及命中的几何特征类型以查伪法向）
static float pointTriangleClosest2(const QVector3D& p,
                                   const Triangle& tri,
                                   QVector3D& qOut,
                                   ClosestFeature& featOut)
{
    const QVector3D a = tri.v0, b = tri.v1, c = tri.v2;
    const QVector3D ab = b - a, ac = c - a, ap = p - a;

    const float d1 = QVector3D::dotProduct(ab, ap);
    const float d2 = QVector3D::dotProduct(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) {
        qOut = a;
        featOut = ClosestFeature::Vert0;
        return (p - a).lengthSquared();
    }

    const QVector3D bp = p - b;
    const float d3 = QVector3D::dotProduct(ab, bp);
    const float d4 = QVector3D::dotProduct(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) {
        qOut = b;
        featOut = ClosestFeature::Vert1;
        return (p - b).lengthSquared();
    }

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        qOut = a + v * ab;
        featOut = ClosestFeature::Edge01;
        return (p - qOut).lengthSquared();
    }

    const QVector3D cp = p - c;
    const float d5 = QVector3D::dotProduct(ab, cp);
    const float d6 = QVector3D::dotProduct(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) {
        qOut = c;
        featOut = ClosestFeature::Vert2;
        return (p - c).lengthSquared();
    }

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        qOut = a + w * ac;
        featOut = ClosestFeature::Edge20;
        return (p - qOut).lengthSquared();
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const QVector3D bc = c - b;
        const float denom = (d4 - d3) + (d5 - d6);
        const float w = (denom > 0.0f) ? ((d4 - d3) / denom) : 0.0f;
        qOut = b + w * bc;
        featOut = ClosestFeature::Edge12;
        return (p - qOut).lengthSquared();
    }

    const float denom = va + vb + vc;
    if (denom <= 0.0f) {
        qOut = a;
        featOut = ClosestFeature::Vert0;
        return (p - a).lengthSquared();
    }
    const float invDenom = 1.0f / denom;
    const float v = vb * invDenom;
    const float w = vc * invDenom;
    qOut = a + ab * v + ac * w;
    featOut = ClosestFeature::Face;
    return (p - qOut).lengthSquared();
}

// ============================================================================
// 扁平 CSR 压缩存储 Uniform Grid + 角度加权伪法向（Angle-Weighted Pseudonormals）
// ============================================================================
struct GridVKey {
    int64_t ix, iy, iz;
    bool operator==(const GridVKey& o) const { return ix == o.ix && iy == o.iy && iz == o.iz; }
};
struct GridVKeyHash {
    size_t operator()(const GridVKey& k) const {
        size_t h = 1469598103934665603ULL;
        h ^= static_cast<size_t>(k.ix); h *= 1099511628211ULL;
        h ^= static_cast<size_t>(k.iy); h *= 1099511628211ULL;
        h ^= static_cast<size_t>(k.iz); h *= 1099511628211ULL;
        return h;
    }
};
struct GridEKey {
    int a, b;
    bool operator==(const GridEKey& o) const { return a == o.a && b == o.b; }
};
struct GridEKeyHash {
    size_t operator()(const GridEKey& k) const {
        return (static_cast<size_t>(k.a) << 32) ^ (static_cast<size_t>(k.b) * 0x9e3779b97f4a7c15ULL);
    }
};

struct UniformGrid {
    QVector3D rawMin{0, 0, 0}, rawMax{0, 0, 0};
    QVector3D bmin{0, 0, 0}, bmax{0, 0, 0};
    float cell = 1.0f;
    float invCell = 1.0f;
    int nx = 1, ny = 1, nz = 1;

    std::vector<uint32_t> cellStart;
    std::vector<int>      cellTris;

    std::vector<QVector3D> faceNormals;
    std::vector<QVector3D> edgeNormals;
    std::vector<QVector3D> vertNormals;
    std::vector<int>       triVertIdx;
    std::vector<int>       triEdgeIdx;

    inline int flatIndex(int x, int y, int z) const {
        return (z * ny + y) * nx + x;
    }

    QVector3D featureNormal(int tid, ClosestFeature feat) const {
        switch (feat) {
            case ClosestFeature::Face:   return faceNormals[tid];
            case ClosestFeature::Edge01: return edgeNormals[triEdgeIdx[tid * 3 + 0]];
            case ClosestFeature::Edge12: return edgeNormals[triEdgeIdx[tid * 3 + 1]];
            case ClosestFeature::Edge20: return edgeNormals[triEdgeIdx[tid * 3 + 2]];
            case ClosestFeature::Vert0:  return vertNormals[triVertIdx[tid * 3 + 0]];
            case ClosestFeature::Vert1:  return vertNormals[triVertIdx[tid * 3 + 1]];
            case ClosestFeature::Vert2:  return vertNormals[triVertIdx[tid * 3 + 2]];
        }
        return faceNormals[tid];
    }
};

struct QueryScratch {
    std::vector<uint32_t> triStamp;
    uint32_t curStamp = 1;

    explicit QueryScratch(size_t triCount = 0) : triStamp(triCount, 0), curStamp(1) {}

    inline void nextQuery() {
        ++curStamp;
        if (curStamp == 0) {
            std::fill(triStamp.begin(), triStamp.end(), 0);
            curStamp = 1;
        }
    }
};

static UniformGrid buildUniformGrid(const std::vector<Triangle>& mesh,
                                    float desiredCell,
                                    float pad,
                                    const SliceProgress* progress)
{
    UniformGrid G;
    const int total = static_cast<int>(mesh.size());
    if (total == 0) return G;

    computeBBox(mesh, G.rawMin, G.rawMax);
    G.bmin = G.rawMin - QVector3D(pad, pad, pad);
    G.bmax = G.rawMax + QVector3D(pad, pad, pad);
    const QVector3D size = G.bmax - G.bmin;
    const float diag = size.length();

    const float volEst = std::max(size.x(), 1e-3f) * std::max(size.y(), 1e-3f) * std::max(size.z(), 1e-3f);
    const float densityCell = std::cbrt(volEst / std::max(1.0f, float(total) * 2.0f));
    float cell = std::max({ diag / 128.0f, std::min(densityCell, 4.0f * std::max(desiredCell, 0.2f)), 1e-4f });

    G.cell = cell;
    G.nx = std::max(1, int(std::ceil(size.x() / G.cell)));
    G.ny = std::max(1, int(std::ceil(size.y() / G.cell)));
    G.nz = std::max(1, int(std::ceil(size.z() / G.cell)));

    constexpr int64_t kMaxCells = 128LL * 128LL * 128LL;
    while (int64_t(G.nx) * G.ny * G.nz > kMaxCells) {
        G.nx = std::max(1, (G.nx + 1) / 2);
        G.ny = std::max(1, (G.ny + 1) / 2);
        G.nz = std::max(1, (G.nz + 1) / 2);
        G.cell *= 2.0f;
    }
    G.invCell = 1.0f / G.cell;

    // 1. 预计算角度加权伪法向
    G.faceNormals.resize(total);
    G.triVertIdx.resize(total * 3);
    G.triEdgeIdx.resize(total * 3);

    std::unordered_map<GridVKey, int, GridVKeyHash> vmap;
    vmap.reserve(total);
    std::unordered_map<GridEKey, int, GridEKeyHash> emap;
    emap.reserve(total * 2);

    const double invWeld = 1e6;
    auto getVertId = [&](const QVector3D& v) -> int {
        GridVKey k{
            static_cast<int64_t>(std::llround(double(v.x()) * invWeld)),
            static_cast<int64_t>(std::llround(double(v.y()) * invWeld)),
            static_cast<int64_t>(std::llround(double(v.z()) * invWeld))
        };
        auto it = vmap.find(k);
        if (it != vmap.end()) return it->second;
        int id = static_cast<int>(G.vertNormals.size());
        vmap.emplace(k, id);
        G.vertNormals.push_back(QVector3D(0, 0, 0));
        return id;
    };
    auto getEdgeId = [&](int a, int b) -> int {
        GridEKey k{ std::min(a, b), std::max(a, b) };
        auto it = emap.find(k);
        if (it != emap.end()) return it->second;
        int id = static_cast<int>(G.edgeNormals.size());
        emap.emplace(k, id);
        G.edgeNormals.push_back(QVector3D(0, 0, 0));
        return id;
    };

    auto interiorAngle = [](const QVector3D& u, const QVector3D& v) -> float {
        const float lu = u.length(), lv = v.length();
        if (lu <= 1e-12f || lv <= 1e-12f) return 0.0f;
        const float c = std::clamp(QVector3D::dotProduct(u, v) / (lu * lv), -1.0f, 1.0f);
        return std::acos(c);
    };

    for (int tid = 0; tid < total; ++tid) {
        const Triangle& t = mesh[tid];
        QVector3D fn = QVector3D::crossProduct(t.v1 - t.v0, t.v2 - t.v0);
        const float len = fn.length();
        if (len > 1e-12f && std::isfinite(len)) fn /= len;
        else fn = QVector3D(0, 0, 0);
        G.faceNormals[tid] = fn;

        const int v0 = getVertId(t.v0);
        const int v1 = getVertId(t.v1);
        const int v2 = getVertId(t.v2);
        G.triVertIdx[tid * 3 + 0] = v0;
        G.triVertIdx[tid * 3 + 1] = v1;
        G.triVertIdx[tid * 3 + 2] = v2;

        const float a0 = interiorAngle(t.v1 - t.v0, t.v2 - t.v0);
        const float a1 = interiorAngle(t.v2 - t.v1, t.v0 - t.v1);
        const float a2 = interiorAngle(t.v0 - t.v2, t.v1 - t.v2);
        G.vertNormals[v0] += fn * a0;
        G.vertNormals[v1] += fn * a1;
        G.vertNormals[v2] += fn * a2;

        const int e01 = getEdgeId(v0, v1);
        const int e12 = getEdgeId(v1, v2);
        const int e20 = getEdgeId(v2, v0);
        G.triEdgeIdx[tid * 3 + 0] = e01;
        G.triEdgeIdx[tid * 3 + 1] = e12;
        G.triEdgeIdx[tid * 3 + 2] = e20;
        G.edgeNormals[e01] += fn;
        G.edgeNormals[e12] += fn;
        G.edgeNormals[e20] += fn;
    }
    for (auto& vn : G.vertNormals) {
        const float l = vn.length();
        if (l > 1e-12f) vn /= l;
    }
    for (auto& en : G.edgeNormals) {
        const float l = en.length();
        if (l > 1e-12f) en /= l;
    }

    // 2. 两遍构建扁平 CSR UniformGrid
    const size_t nCells = static_cast<size_t>(G.nx) * G.ny * G.nz;
    std::vector<uint32_t> counts(nCells, 0);

    auto toIdx = [&](float x, float y, float z, int& ix, int& iy, int& iz) {
        ix = std::clamp(int(std::floor((x - G.bmin.x()) * G.invCell)), 0, G.nx - 1);
        iy = std::clamp(int(std::floor((y - G.bmin.y()) * G.invCell)), 0, G.ny - 1);
        iz = std::clamp(int(std::floor((z - G.bmin.z()) * G.invCell)), 0, G.nz - 1);
    };

    if (progress && progress->report) progress->report(0, total, "grid");
    const float eps = 1e-6f;

    struct TriRange { int ix0, iy0, iz0, ix1, iy1, iz1; };
    std::vector<TriRange> ranges(total);

    for (int tid = 0; tid < total; ++tid) {
        if (progress && progress->isCancelled && progress->isCancelled()) return G;
        const Triangle& t = mesh[tid];
        const float mnx = std::min({t.v0.x(), t.v1.x(), t.v2.x()}) - eps;
        const float mny = std::min({t.v0.y(), t.v1.y(), t.v2.y()}) - eps;
        const float mnz = std::min({t.v0.z(), t.v1.z(), t.v2.z()}) - eps;
        const float mxx = std::max({t.v0.x(), t.v1.x(), t.v2.x()}) + eps;
        const float mxy = std::max({t.v0.y(), t.v1.y(), t.v2.y()}) + eps;
        const float mxz = std::max({t.v0.z(), t.v1.z(), t.v2.z()}) + eps;

        TriRange r;
        toIdx(mnx, mny, mnz, r.ix0, r.iy0, r.iz0);
        toIdx(mxx, mxy, mxz, r.ix1, r.iy1, r.iz1);
        ranges[tid] = r;

        for (int iz = r.iz0; iz <= r.iz1; ++iz)
            for (int iy = r.iy0; iy <= r.iy1; ++iy)
                for (int ix = r.ix0; ix <= r.ix1; ++ix)
                    counts[G.flatIndex(ix, iy, iz)]++;

        if ((tid & 2047) == 0 && progress && progress->report) progress->report(tid / 2, total, "grid");
    }

    G.cellStart.resize(nCells + 1, 0);
    for (size_t c = 0; c < nCells; ++c) {
        G.cellStart[c + 1] = G.cellStart[c] + counts[c];
    }
    G.cellTris.resize(G.cellStart[nCells]);
    std::vector<uint32_t> writePos = G.cellStart;

    for (int tid = 0; tid < total; ++tid) {
        const TriRange& r = ranges[tid];
        for (int iz = r.iz0; iz <= r.iz1; ++iz)
            for (int iy = r.iy0; iy <= r.iy1; ++iy)
                for (int ix = r.ix0; ix <= r.ix1; ++ix) {
                    const int cid = G.flatIndex(ix, iy, iz);
                    G.cellTris[writePos[cid]++] = tid;
                }
        if ((tid & 2047) == 0 && progress && progress->report) progress->report(total / 2 + tid / 2, total, "grid");
    }

    if (progress && progress->report) progress->report(total, total, "grid");
    return G;
}

// 计算点到目标网格的有符号距离：<= 0 表示在实体内部或贴表面，> 0 表示在实体外部
static float signedDistanceToMesh(const QVector3D& p,
                                  const std::vector<Triangle>& mesh,
                                  const UniformGrid& G,
                                  float surfaceEps,
                                  float aabbRejectMargin,
                                  QueryScratch& scratch)
{
    // 若点远离包围盒超过 aabbRejectMargin，直接 O(1) 返回正的包围盒距离
    const float dxBox = std::max({ G.rawMin.x() - p.x(), 0.0f, p.x() - G.rawMax.x() });
    const float dyBox = std::max({ G.rawMin.y() - p.y(), 0.0f, p.y() - G.rawMax.y() });
    const float dzBox = std::max({ G.rawMin.z() - p.z(), 0.0f, p.z() - G.rawMax.z() });
    const float boxDist2 = dxBox * dxBox + dyBox * dyBox + dzBox * dzBox;
    if (boxDist2 > aabbRejectMargin * aabbRejectMargin) {
        return std::sqrt(boxDist2);
    }

    const int cx = std::clamp(int(std::floor((p.x() - G.bmin.x()) * G.invCell)), 0, G.nx - 1);
    const int cy = std::clamp(int(std::floor((p.y() - G.bmin.y()) * G.invCell)), 0, G.ny - 1);
    const int cz = std::clamp(int(std::floor((p.z() - G.bmin.z()) * G.invCell)), 0, G.nz - 1);

    scratch.nextQuery();
    const uint32_t stamp = scratch.curStamp;

    float best = std::numeric_limits<float>::infinity();
    QVector3D qBest = p;
    int tidBest = -1;
    ClosestFeature featBest = ClosestFeature::Face;

    const int maxR = std::max({
        std::max(cx, G.nx - 1 - cx),
        std::max(cy, G.ny - 1 - cy),
        std::max(cz, G.nz - 1 - cz)
    });

    auto testCell = [&](int ix, int iy, int iz) {
        const int cid = G.flatIndex(ix, iy, iz);
        const uint32_t beg = G.cellStart[cid];
        const uint32_t end = G.cellStart[cid + 1];
        for (uint32_t k = beg; k < end; ++k) {
            const int tid = G.cellTris[k];
            if (scratch.triStamp[tid] == stamp) continue;
            scratch.triStamp[tid] = stamp;

            QVector3D q;
            ClosestFeature feat = ClosestFeature::Face;
            const float d2 = pointTriangleClosest2(p, mesh[tid], q, feat);
            if (d2 < best) {
                best = d2;
                qBest = q;
                tidBest = tid;
                featBest = feat;
            }
        }
    };

    for (int r = 0; r <= maxR; ++r) {
        if (r >= 2 && std::isfinite(best)) {
            const float shellMinDist = float(r - 1) * G.cell;
            if (shellMinDist * shellMinDist >= best) break;
        }

        const int ix0 = std::max(0, cx - r), ix1 = std::min(G.nx - 1, cx + r);
        const int iy0 = std::max(0, cy - r), iy1 = std::min(G.ny - 1, cy + r);
        const int iz0 = std::max(0, cz - r), iz1 = std::min(G.nz - 1, cz + r);

        if (r == 0) {
            testCell(cx, cy, cz);
        } else {
            for (int iz = iz0; iz <= iz1; ++iz) {
                const bool zShell = (iz == cz - r || iz == cz + r);
                for (int iy = iy0; iy <= iy1; ++iy) {
                    const bool yShell = (iy == cy - r || iy == cy + r);
                    if (zShell || yShell) {
                        for (int ix = ix0; ix <= ix1; ++ix) {
                            testCell(ix, iy, iz);
                        }
                    } else {
                        if (cx - r >= 0)   testCell(cx - r, iy, iz);
                        if (cx + r < G.nx) testCell(cx + r, iy, iz);
                    }
                }
            }
        }
    }

    if (tidBest < 0 || !std::isfinite(best)) return 1e6f;

    QVector3D n = G.featureNormal(tidBest, featBest);
    if (n.lengthSquared() < 1e-12f) n = G.faceNormals[tidBest];

    const float dist = std::sqrt(best);
    const float proj = QVector3D::dotProduct(p - qBest, n);
    // proj <= surfaceEps → 实体内部或贴表面（返回负/零符号距离）；否则返回正距离
    return (proj <= surfaceEps) ? (-dist - surfaceEps) : (dist - surfaceEps);
}

// ============================================================================
// 无 T-Junction 协调网格细分（Uniform + Red-Green）+ Marching Triangles 精确裁剪
// ============================================================================
struct IndexedBlade {
    std::vector<QVector3D>         verts;
    std::vector<std::array<int,3>> tris;
};

static IndexedBlade buildIndexedBlade(const std::vector<Triangle>& toolTris)
{
    IndexedBlade B;
    std::unordered_map<GridVKey, int, GridVKeyHash> vmap;
    vmap.reserve(toolTris.size());
    B.tris.reserve(toolTris.size());

    const double invWeld = 1e5; // 10 μm 刀片顶点焊接
    auto getV = [&](const QVector3D& v) -> int {
        GridVKey k{
            static_cast<int64_t>(std::llround(double(v.x()) * invWeld)),
            static_cast<int64_t>(std::llround(double(v.y()) * invWeld)),
            static_cast<int64_t>(std::llround(double(v.z()) * invWeld))
        };
        auto it = vmap.find(k);
        if (it != vmap.end()) return it->second;
        int id = static_cast<int>(B.verts.size());
        vmap.emplace(k, id);
        B.verts.push_back(v);
        return id;
    };

    for (const auto& t : toolTris) {
        int a = getV(t.v0), b = getV(t.v1), c = getV(t.v2);
        if (a != b && b != c && c != a) {
            B.tris.push_back({a, b, c});
        }
    }
    return B;
}

static float bladeMaxEdge(const IndexedBlade& B)
{
    float mx = 0.0f;
    for (const auto& t : B.tris) {
        const QVector3D& a = B.verts[t[0]];
        const QVector3D& b = B.verts[t[1]];
        const QVector3D& c = B.verts[t[2]];
        mx = std::max({mx, (b - a).length(), (c - b).length(), (a - c).length()});
    }
    return mx;
}

// 协调 Red-Green 细化：对标记的三角形做 1→4 细分，并对共享了细分边的相邻三角形做 1→2 / 1→3 协调剖分
// 严格保证输出网格 ZERO T-junctions！
static void refineBladeConforming(IndexedBlade& B, const std::vector<uint8_t>& markTri)
{
    std::unordered_map<GridEKey, int, GridEKeyHash> edgeMid;
    edgeMid.reserve(B.tris.size());

    auto ensureMid = [&](int a, int b) -> int {
        GridEKey k{ std::min(a, b), std::max(a, b) };
        auto it = edgeMid.find(k);
        if (it != edgeMid.end()) return it->second;
        int id = static_cast<int>(B.verts.size());
        B.verts.push_back(0.5f * (B.verts[a] + B.verts[b]));
        edgeMid.emplace(k, id);
        return id;
    };

    bool anyMarked = false;
    for (size_t ti = 0; ti < B.tris.size(); ++ti) {
        if (!markTri[ti]) continue;
        anyMarked = true;
        const auto& t = B.tris[ti];
        ensureMid(t[0], t[1]);
        ensureMid(t[1], t[2]);
        ensureMid(t[2], t[0]);
    }
    if (!anyMarked) return;

    auto findMid = [&](int a, int b) -> int {
        auto it = edgeMid.find(GridEKey{ std::min(a, b), std::max(a, b) });
        return (it != edgeMid.end()) ? it->second : -1;
    };

    std::vector<std::array<int, 3>> nextTris;
    nextTris.reserve(B.tris.size() * 2);

    for (const auto& t : B.tris) {
        const int v0 = t[0], v1 = t[1], v2 = t[2];
        const int m01 = findMid(v0, v1);
        const int m12 = findMid(v1, v2);
        const int m20 = findMid(v2, v0);
        const int cnt = (m01 >= 0) + (m12 >= 0) + (m20 >= 0);

        if (cnt == 0) {
            nextTris.push_back(t);
        } else if (cnt == 3) {
            // Red 1→4
            nextTris.push_back({v0,  m01, m20});
            nextTris.push_back({m01, v1,  m12});
            nextTris.push_back({m20, m12, v2});
            nextTris.push_back({m01, m12, m20});
        } else if (cnt == 1) {
            // Green 1→2
            if (m01 >= 0) {
                nextTris.push_back({v0,  m01, v2});
                nextTris.push_back({m01, v1,  v2});
            } else if (m12 >= 0) {
                nextTris.push_back({v1,  m12, v0});
                nextTris.push_back({m12, v2,  v0});
            } else {
                nextTris.push_back({v2,  m20, v1});
                nextTris.push_back({m20, v0,  v1});
            }
        } else {
            // Green 1→3（两条边被细分，选较短对角线剖分四边形）
            int a, b, c, mab, mca;
            if (m12 < 0)      { a = v0; b = v1; c = v2; mab = m01; mca = m20; }
            else if (m20 < 0) { a = v1; b = v2; c = v0; mab = m12; mca = m01; }
            else              { a = v2; b = v0; c = v1; mab = m20; mca = m12; }

            nextTris.push_back({a, mab, mca});
            const float d1 = (B.verts[mab] - B.verts[c]).lengthSquared();
            const float d2 = (B.verts[mca] - B.verts[b]).lengthSquared();
            if (d1 <= d2) {
                nextTris.push_back({mab, b, c});
                nextTris.push_back({mab, c, mca});
            } else {
                nextTris.push_back({mab, b, mca});
                nextTris.push_back({mca, b, c});
            }
        }
    }

    B.tris.swap(nextTris);
}

// 预细分过粗的刀片（如 108 面片的 dao_backup.STL），保证小孔不会被大三角形直接跳过
static IndexedBlade prepareConformingBaseBlade(const std::vector<Triangle>& toolTris,
                                               float targetBaseEdge,
                                               int maxUniformPasses)
{
    IndexedBlade B = buildIndexedBlade(toolTris);
    // 保护上限，防止极端参数导致内存暴涨
    constexpr size_t kMaxBaseTris = 90000;
    for (int p = 0; p < maxUniformPasses; ++p) {
        if (B.tris.size() >= kMaxBaseTris) break;
        std::vector<uint8_t> mark(B.tris.size(), 0);
        size_t markedCnt = 0;
        for (size_t i = 0; i < B.tris.size(); ++i) {
            const auto& t = B.tris[i];
            const float e0 = (B.verts[t[1]] - B.verts[t[0]]).length();
            const float e1 = (B.verts[t[2]] - B.verts[t[1]]).length();
            const float e2 = (B.verts[t[0]] - B.verts[t[2]]).length();
            if (std::max({e0, e1, e2}) > targetBaseEdge) {
                mark[i] = 1;
                ++markedCnt;
            }
        }
        if (markedCnt == 0) break;
        refineBladeConforming(B, mark);
    }
    return B;
}

// 基于顶点有符号距离场的 Marching Triangles 精确等值面裁剪（ϕ <= 0）
// 共享边交点查表复用 → 保证裁剪结果无裂缝、无 T-junction、外环与孔轮廓天然闭合！
static std::vector<Triangle> clipBladeMarchingTriangles(const IndexedBlade& baseBlade,
                                                        const QVector3D& layerShift,
                                                        const std::vector<Triangle>& target,
                                                        const UniformGrid& grid,
                                                        float surfaceEps,
                                                        float fineEdgeLimit,
                                                        int boundaryRefinePasses,
                                                        QueryScratch& scratch)
{
    IndexedBlade B = baseBlade;
    for (auto& v : B.verts) v += layerShift;

    const float rejectMargin = std::max(bladeMaxEdge(B) * 1.5f, 2.0f);

    std::vector<float> sdf(B.verts.size(), 0.0f);
    for (size_t i = 0; i < B.verts.size(); ++i) {
        sdf[i] = signedDistanceToMesh(B.verts[i], target, grid, surfaceEps, rejectMargin, scratch);
    }

    // 在跨越零等值面的边界三角形上做协调 Red-Green 局部加密（细化孔边缘，同时保持 0 T-junction）
    constexpr size_t kMaxLayerTris = 260000;
    for (int pass = 0; pass < boundaryRefinePasses; ++pass) {
        if (B.tris.size() >= kMaxLayerTris) break;
        std::vector<uint8_t> mark(B.tris.size(), 0);
        size_t markedCnt = 0;

        for (size_t ti = 0; ti < B.tris.size(); ++ti) {
            const auto& t = B.tris[ti];
            const float f0 = sdf[t[0]], f1 = sdf[t[1]], f2 = sdf[t[2]];
            const int inCnt = (f0 <= 0.0f) + (f1 <= 0.0f) + (f2 <= 0.0f);
            const float eMax = std::max({
                (B.verts[t[1]] - B.verts[t[0]]).length(),
                (B.verts[t[2]] - B.verts[t[1]]).length(),
                (B.verts[t[0]] - B.verts[t[2]]).length()
            });
            if (eMax <= fineEdgeLimit) continue;

            // 仅对真正跨越零等值面的边界三角形做协调 Red-Green 局部加密，
            // 避免把薄壳内部所有实心区域也一起加密导致面片数暴涨
            if (inCnt > 0 && inCnt < 3) {
                mark[ti] = 1;
                ++markedCnt;
            }
        }
        if (markedCnt == 0) break;

        const size_t oldVerts = B.verts.size();
        refineBladeConforming(B, mark);
        sdf.resize(B.verts.size());
        for (size_t vi = oldVerts; vi < B.verts.size(); ++vi) {
            sdf[vi] = signedDistanceToMesh(B.verts[vi], target, grid, surfaceEps, rejectMargin, scratch);
        }
    }

    // Marching Triangles 精确零等值面裁剪（共享边交点缓存，比特级一致）
    std::unordered_map<GridEKey, QVector3D, GridEKeyHash> isoPt;
    isoPt.reserve(B.tris.size() / 4 + 64);

    auto edgeZeroPoint = [&](int a, int b) -> QVector3D {
        const int lo = std::min(a, b);
        const int hi = std::max(a, b);
        GridEKey k{lo, hi};
        auto it = isoPt.find(k);
        if (it != isoPt.end()) return it->second;

        const float fa = sdf[lo];
        const float fb = sdf[hi];
        const float denom = fb - fa;
        float t = (std::fabs(denom) > 1e-12f) ? (-fa / denom) : 0.5f;
        t = std::clamp(t, 0.01f, 0.99f); // 防止极端贴点退化成零面积三角形
        QVector3D p = B.verts[lo] + (B.verts[hi] - B.verts[lo]) * t;
        isoPt.emplace(k, p);
        return p;
    };

    std::vector<Triangle> out;
    out.reserve(B.tris.size());

    for (const auto& t : B.tris) {
        const int idx[3] = { t[0], t[1], t[2] };
        const bool in[3] = { sdf[idx[0]] <= 0.0f, sdf[idx[1]] <= 0.0f, sdf[idx[2]] <= 0.0f };
        const int inCnt = int(in[0]) + int(in[1]) + int(in[2]);

        if (inCnt == 3) {
            out.push_back(Triangle{ B.verts[idx[0]], B.verts[idx[1]], B.verts[idx[2]] });
        } else if (inCnt == 1) {
            // 旋转顺序使 a 在内，b、c 在外（保持原绕序）
            int rot = in[0] ? 0 : (in[1] ? 1 : 2);
            const int a = idx[rot];
            const int b = idx[(rot + 1) % 3];
            const int c = idx[(rot + 2) % 3];
            const QVector3D pab = edgeZeroPoint(a, b);
            const QVector3D pac = edgeZeroPoint(a, c);
            out.push_back(Triangle{ B.verts[a], pab, pac });
        } else if (inCnt == 2) {
            // 旋转顺序使 c 在外，a、b 在内（保持原绕序）
            int rotOut = (!in[0]) ? 0 : ((!in[1]) ? 1 : 2);
            const int c = idx[rotOut];
            const int a = idx[(rotOut + 1) % 3];
            const int b = idx[(rotOut + 2) % 3];
            const QVector3D pca = edgeZeroPoint(c, a);
            const QVector3D pcb = edgeZeroPoint(c, b);
            out.push_back(Triangle{ B.verts[a], B.verts[b], pcb });
            out.push_back(Triangle{ B.verts[a], pcb, pca });
        }
    }

    return out;
}

static bool isSliver(const Triangle& t, float areaMin, float aspectMax)
{
    const float A = float(triArea(t));
    if (!std::isfinite(A) || A < areaMin) return true;
    if (aspectMax >= 1e8f) return false;
    const float e0 = (t.v1 - t.v0).length();
    const float e1 = (t.v2 - t.v1).length();
    const float e2 = (t.v0 - t.v2).length();
    const float eMax = std::max({e0, e1, e2});
    const float h0 = (e0 > 0.0f) ? 2.0f * A / e0 : 0.0f;
    const float h1 = (e1 > 0.0f) ? 2.0f * A / e1 : 0.0f;
    const float h2 = (e2 > 0.0f) ? 2.0f * A / e2 : 0.0f;
    const float hMin = std::min({h0, h1, h2});
    const float aspect = (hMin > 0.0f) ? (eMax / hMin) : std::numeric_limits<float>::infinity();
    return aspect > aspectMax;
}

static void filterSlivers(std::vector<Triangle>& tris, float areaMin, float aspectMax)
{
    std::vector<Triangle> out;
    out.reserve(tris.size());
    for (const auto& t : tris) {
        if (!isSliver(t, areaMin, aspectMax)) out.push_back(t);
    }
    tris.swap(out);
}

static bool pointInPoly2D(double px, double py, const std::vector<std::pair<double, double>>& poly)
{
    bool inside = false;
    const size_t m = poly.size();
    for (size_t i = 0, j = m - 1; i < m; j = i++) {
        const double xi = poly[i].first, yi = poly[i].second;
        const double xj = poly[j].first, yj = poly[j].second;
        if (((yi > py) != (yj > py)) &&
            (px < (xj - xi) * (py - yi) / (yj - yi + 1e-30) + xi)) {
            inside = !inside;
        }
    }
    return inside;
}

} // namespace

// ============================================================================
// 公共接口实现
// ============================================================================
std::vector<Triangle> extractTopSurfaceTriangles(
    const std::vector<Triangle>& targetModel,
    const QVector3D& upDirUnit,
    double normalAngleDeg,
    double topBandHeight)
{
    std::vector<Triangle> out;
    if (targetModel.empty()) return out;

    QVector3D up = upDirUnit;
    const float ul = up.length();
    if (ul <= 1e-12f) up = QVector3D(0, 0, 1);
    else up /= ul;

    double smin = 0.0, smax = 0.0;
    computeProjRange(targetModel, up, smin, smax);

    normalAngleDeg = std::clamp(normalAngleDeg, 0.0, 89.9);
    if (topBandHeight <= 0.0) topBandHeight = 0.05;

    const double cosThr = std::cos(normalAngleDeg * M_PI / 180.0);
    const double sBandMin = smax - topBandHeight;

    out.reserve(targetModel.size() / 3);
    for (const auto& t : targetModel) {
        const QVector3D n = triUnitNormal(t);
        if (n.lengthSquared() <= 1e-12f) continue;
        if (double(QVector3D::dotProduct(n, up)) < cosThr) continue;

        const double s0 = double(QVector3D::dotProduct(t.v0, up));
        const double s1 = double(QVector3D::dotProduct(t.v1, up));
        const double s2 = double(QVector3D::dotProduct(t.v2, up));
        if (s0 < sBandMin || s1 < sBandMin || s2 < sBandMin) continue;

        out.push_back(t);
    }
    return out;
}

std::vector<SliceContour> extractLayerContours(
    const std::vector<Triangle>& layerTris,
    const QVector3D& sliceDirUnit,
    double weldTol)
{
    std::vector<SliceContour> contours;
    if (layerTris.empty()) return contours;

    QVector3D n = sliceDirUnit;
    if (n.lengthSquared() < 1e-12f) n = QVector3D(0, 0, 1);
    else n.normalize();

    QVector3D u = QVector3D::crossProduct(n, QVector3D(0, 1, 0));
    if (u.lengthSquared() < 1e-9f) u = QVector3D::crossProduct(n, QVector3D(1, 0, 0));
    u.normalize();
    const QVector3D v = QVector3D::crossProduct(n, u).normalized();

    auto loops = detectBoundaryLoops(layerTris, weldTol);
    if (loops.empty()) return contours;

    struct Poly2DInfo {
        std::vector<std::pair<double, double>> pts;
        double minX = 1e30, maxX = -1e30, minY = 1e30, maxY = -1e30;
    };
    std::vector<Poly2DInfo> poly2ds;
    contours.reserve(loops.size());
    poly2ds.reserve(loops.size());

    for (auto& L : loops) {
        if (!L.isClosed || L.vertices.size() < 3) continue;

        SliceContour sc;
        sc.points = std::move(L.vertices);
        sc.centroid = L.center;
        sc.perimeter = L.perimeter;
        sc.isClosed = true;

        Poly2DInfo p2;
        p2.pts.reserve(sc.points.size());
        for (const auto& pt : sc.points) {
            const double x = double(QVector3D::dotProduct(pt, u));
            const double y = double(QVector3D::dotProduct(pt, v));
            p2.pts.emplace_back(x, y);
            p2.minX = std::min(p2.minX, x); p2.maxX = std::max(p2.maxX, x);
            p2.minY = std::min(p2.minY, y); p2.maxY = std::max(p2.maxY, y);
        }

        double A2 = 0.0;
        const size_t m = p2.pts.size();
        for (size_t i = 0; i < m; ++i) {
            const auto& a = p2.pts[i];
            const auto& b = p2.pts[(i + 1) % m];
            A2 += a.first * b.second - b.first * a.second;
        }
        sc.signedArea = 0.5 * A2;
        const double absA = std::fabs(sc.signedArea);
        const double perim2 = std::max(sc.perimeter * sc.perimeter, 1e-12);
        const double circularity = (4.0 * M_PI * absA) / perim2;
        if (absA < 1e-3 || circularity < 2e-3) continue;
        sc.eqDiameter = 2.0 * std::sqrt(absA / M_PI);

        contours.push_back(std::move(sc));
        poly2ds.push_back(std::move(p2));
    }

    const size_t nC = contours.size();
    for (size_t i = 0; i < nC; ++i) {
        const double px = poly2ds[i].pts[0].first;
        const double py = poly2ds[i].pts[0].second;
        int depth = 0;
        for (size_t j = 0; j < nC; ++j) {
            if (i == j) continue;
            if (std::fabs(contours[j].signedArea) <= std::fabs(contours[i].signedArea)) continue;
            const auto& pj = poly2ds[j];
            if (px < pj.minX || px > pj.maxX || py < pj.minY || py > pj.maxY) continue;
            if (pointInPoly2D(px, py, pj.pts)) ++depth;
        }
        contours[i].depth = depth;
        contours[i].isHole = (depth % 2 == 1);
    }

    std::sort(contours.begin(), contours.end(),
              [](const SliceContour& A, const SliceContour& B) {
                  return std::fabs(A.signedArea) > std::fabs(B.signedArea);
              });
    return contours;
}

bool exportLayerContoursCsv(
    const QString& summaryCsvPath,
    const QString& pointsCsvPath,
    const std::vector<SliceLayer>& layers)
{
    QFile fSum(summaryCsvPath);
    if (!fSum.open(QIODevice::WriteOnly | QIODevice::Text)) return false;
    QTextStream sSum(&fSum);
    sSum << "layerIndex,z_mm,contourId,type,depth,verts,area_mm2,perimeter_mm,eqDiameter_mm,cx,cy,cz\n";

    QFile fPts(pointsCsvPath);
    const bool writePts = !pointsCsvPath.isEmpty() && fPts.open(QIODevice::WriteOnly | QIODevice::Text);
    QTextStream sPts(&fPts);
    if (writePts) {
        sPts << "layerIndex,z_mm,contourId,type,ptIndex,x,y,z\n";
    }

    for (size_t li = 0; li < layers.size(); ++li) {
        const SliceLayer& L = layers[li];
        for (size_t ci = 0; ci < L.contours.size(); ++ci) {
            const SliceContour& C = L.contours[ci];
            const char* ty = C.isHole ? "hole" : "outer";
            sSum << li << ','
                 << QString::number(L.z, 'f', 4) << ','
                 << ci << ','
                 << ty << ','
                 << C.depth << ','
                 << C.points.size() << ','
                 << QString::number(std::fabs(C.signedArea), 'f', 4) << ','
                 << QString::number(C.perimeter, 'f', 4) << ','
                 << QString::number(C.eqDiameter, 'f', 4) << ','
                 << QString::number(C.centroid.x(), 'f', 4) << ','
                 << QString::number(C.centroid.y(), 'f', 4) << ','
                 << QString::number(C.centroid.z(), 'f', 4) << '\n';

            if (writePts) {
                for (size_t pi = 0; pi < C.points.size(); ++pi) {
                    const QVector3D& p = C.points[pi];
                    sPts << li << ','
                         << QString::number(L.z, 'f', 4) << ','
                         << ci << ','
                         << ty << ','
                         << pi << ','
                         << QString::number(p.x(), 'f', 4) << ','
                         << QString::number(p.y(), 'f', 4) << ','
                         << QString::number(p.z(), 'f', 4) << '\n';
                }
            }
        }
    }
    return true;
}

static std::vector<SliceLayer> runSliceCore(
    const std::vector<Triangle>& toolSurface,
    const std::vector<Triangle>& targetModel,
    const QVector3D& dirUnit,
    double layerStep,
    int steps,
    double ds0,
    double tolerance,
    const SliceProgress* progress,
    const SliceOptions& options)
{
    std::vector<SliceLayer> layers;
    if (toolSurface.empty() || targetModel.empty() || steps <= 0) return layers;

    if (progress && progress->report) progress->report(0, steps, "layers");

    const float pad = std::max(float(tolerance), 0.1f);
    UniformGrid grid = buildUniformGrid(targetModel, std::max(float(tolerance), 0.1f), pad, progress);
    if (progress && progress->isCancelled && progress->isCancelled()) return layers;

    const float surfaceEps = float(std::max(options.surfaceEps, 1e-6));
    const int   depth      = std::clamp(options.maxSubdivDepth, 1, 9);

    // 精确模式：对过粗刀片先做无 T-junction 协调预细化，确保不漏掉任何小孔，再用边界 Red-Green + Marching Triangles 精确裁剪
    IndexedBlade baseBlade;
    float fineEdgeLimit = std::max(0.15f, float(tolerance) * 1.5f);
    int   boundaryPasses = 1;
    if (!options.fastMode) {
        // 根据细分深度决定基础协调网格密度与边界加密轮数
        // depth=4 → base~2.4mm + 1 pass; depth=5 → base~1.8mm + 1 pass; depth=6+ → base~1.4mm + 2 passes
        const float targetBaseEdge = std::max(1.2f, fineEdgeLimit * 4.0f);
        const int   maxUniformPasses = std::min(depth, 5);
        boundaryPasses = (depth >= 6) ? 2 : 1;
        baseBlade = prepareConformingBaseBlade(toolSurface, targetBaseEdge, maxUniformPasses);
        qDebug() << "[slicer] conforming base blade:" << toolSurface.size()
                 << "->" << baseBlade.tris.size() << "tris,"
                 << baseBlade.verts.size() << "verts, maxEdge=" << bladeMaxEdge(baseBlade);
    }

    // 多核并发逐层切片（动态任务窃取：各层只读共享 grid/baseBlade，每线程独占 QueryScratch）
    layers.resize(steps);
    const unsigned int hw = std::thread::hardware_concurrency();
    const int reqThreads = (options.numThreads > 0) ? options.numThreads : (hw > 0 ? int(hw) : 4);
    const int numWorkers = std::max(1, std::min<int>(steps, reqThreads));

    std::atomic<int> nextLayer{0};
    std::atomic<int> completedCount{0};
    std::mutex progressMutex;

    auto workerFn = [&]() {
        QueryScratch scratch(targetModel.size());
        while (true) {
            if (progress && progress->isCancelled && progress->isCancelled()) break;
            const int i = nextLayer.fetch_add(1, std::memory_order_relaxed);
            if (i >= steps) break;

            // 标准半层中面采样：第 i 层取 z_i = (i + 0.5) * layerStep，
            // 避免首层和末层死贴顶/底表面而受粗刀片曲面弦高误差擦边影响
            const double layerDepth = (double(i) + 0.5) * layerStep;
            const double ds = ds0 - layerDepth;
            const QVector3D shift = dirUnit * float(ds);

            std::vector<Triangle> clipped;
            if (options.fastMode) {
                clipped.reserve(toolSurface.size());
                for (auto tri : toolSurface) {
                    tri.v0 += shift;
                    tri.v1 += shift;
                    tri.v2 += shift;
                    const QVector3D c = (tri.v0 + tri.v1 + tri.v2) / 3.0f;
                    const float sd = signedDistanceToMesh(c, targetModel, grid, surfaceEps, surfaceEps, scratch);
                    if (sd <= 0.0f) clipped.push_back(tri);
                }
            } else {
                clipped = clipBladeMarchingTriangles(
                    baseBlade, shift, targetModel, grid,
                    surfaceEps, fineEdgeLimit, boundaryPasses, scratch);
            }

            filterSlivers(clipped, float(options.sliverAreaMin), float(options.sliverAspectMax));

            SliceLayer L;
            L.z = layerDepth;
            L.triangles = std::move(clipped);
            if (options.extractContours && !L.triangles.empty()) {
                L.contours = extractLayerContours(L.triangles, dirUnit, 1e-4);
            }
            layers[i] = std::move(L);

            const int done = completedCount.fetch_add(1, std::memory_order_relaxed) + 1;
            if (progress && progress->report) {
                std::lock_guard<std::mutex> lk(progressMutex);
                progress->report(done, steps, "layers");
            }
        }
    };

    if (numWorkers == 1) {
        workerFn();
    } else {
        std::vector<std::thread> pool;
        pool.reserve(numWorkers);
        for (int w = 0; w < numWorkers; ++w) pool.emplace_back(workerFn);
        for (auto& th : pool) th.join();
    }

    return layers;
}

// 计算刀具曲面在目标模型横向投影重叠区域内的顶部对齐位移 ds0，
// 避免外扩刀片在马鞍面/凹面边缘翘起拉高全局 smaxTool 而导致起始高度偏移
static double computeOverlapTopShift(const std::vector<Triangle>& toolSurface,
                                     const std::vector<Triangle>& targetModel,
                                     const QVector3D& dirUnit)
{
    double sminT = 0.0, smaxT = 0.0;
    computeProjRange(targetModel, dirUnit, sminT, smaxT);

    QVector3D u = QVector3D::crossProduct(dirUnit, QVector3D(0, 1, 0));
    if (u.lengthSquared() < 1e-9f) u = QVector3D::crossProduct(dirUnit, QVector3D(1, 0, 0));
    u.normalize();
    const QVector3D v = QVector3D::crossProduct(dirUnit, u).normalized();

    double uMin =  1e30, uMax = -1e30, vMin =  1e30, vMax = -1e30;
    for (const auto& t : targetModel) {
        for (const QVector3D& p : {t.v0, t.v1, t.v2}) {
            const double pu = double(QVector3D::dotProduct(p, u));
            const double pv = double(QVector3D::dotProduct(p, v));
            uMin = std::min(uMin, pu); uMax = std::max(uMax, pu);
            vMin = std::min(vMin, pv); vMax = std::max(vMax, pv);
        }
    }

    const double pad = 1e-2;
    double smaxToolOverlap = -std::numeric_limits<double>::infinity();
    for (const auto& t : toolSurface) {
        for (const QVector3D& p : {t.v0, t.v1, t.v2}) {
            const double pu = double(QVector3D::dotProduct(p, u));
            const double pv = double(QVector3D::dotProduct(p, v));
            if (pu >= uMin - pad && pu <= uMax + pad && pv >= vMin - pad && pv <= vMax + pad) {
                smaxToolOverlap = std::max(smaxToolOverlap, double(QVector3D::dotProduct(p, dirUnit)));
            }
        }
    }

    if (!std::isfinite(smaxToolOverlap)) {
        double sminTool = 0.0, smaxTool = 0.0;
        computeProjRange(toolSurface, dirUnit, sminTool, smaxTool);
        smaxToolOverlap = smaxTool;
    }
    return smaxT - smaxToolOverlap;
}

AutoBladeResult generateAutoConformingBlade(
    const std::vector<Triangle>& alignedTargetModel,
    int gridResolution,
    double normalMinZ)
{
    AutoBladeResult res;
    if (alignedTargetModel.empty()) return res;

    QVector3D bmin, bmax;
    computeBBox(alignedTargetModel, bmin, bmax);
    const double spanX = double(bmax.x() - bmin.x());
    const double spanY = double(bmax.y() - bmin.y());
    if (spanX < 1e-4 || spanY < 1e-4) return res;

    const int maxRes = std::clamp(gridResolution, 16, 128);
    int nx = maxRes, ny = maxRes;
    if (spanX >= spanY) {
        ny = std::max(16, int(std::lround(maxRes * (spanY / spanX))));
    } else {
        nx = std::max(16, int(std::lround(maxRes * (spanX / spanY))));
    }

    const int cols = nx + 1;
    const int rows = ny + 1;
    const int nNodes = cols * rows;
    const double dx = spanX / double(nx);
    const double dy = spanY / double(ny);

    auto idx = [&](int i, int j) { return j * cols + i; };

    std::vector<double>  zTop(nNodes, -1e30);
    std::vector<double>  zBot(nNodes,  1e30);
    std::vector<uint8_t> topValid(nNodes, 0);
    std::vector<uint8_t> botValid(nNodes, 0);

    // 1. 精确 2D 重心坐标光栅化：提取上下包络高度场
    auto rasterize = [&](bool ignoreNormalSign) {
        std::fill(zTop.begin(), zTop.end(), -1e30);
        std::fill(zBot.begin(), zBot.end(),  1e30);
        std::fill(topValid.begin(), topValid.end(), 0);
        std::fill(botValid.begin(), botValid.end(), 0);

        for (const auto& t : alignedTargetModel) {
            const QVector3D fn = triUnitNormal(t);
            const bool isTop = ignoreNormalSign ? (std::fabs(fn.z()) >= normalMinZ) : (double(fn.z()) >= normalMinZ);
            const bool isBot = ignoreNormalSign ? (std::fabs(fn.z()) >= normalMinZ) : (double(fn.z()) <= -normalMinZ);
            if (!isTop && !isBot) continue;

            const double x0 = t.v0.x(), y0 = t.v0.y(), z0 = t.v0.z();
            const double x1 = t.v1.x(), y1 = t.v1.y(), z1 = t.v1.z();
            const double x2 = t.v2.x(), y2 = t.v2.y(), z2 = t.v2.z();

            const double denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
            if (std::fabs(denom) < 1e-12) continue;
            const double invDen = 1.0 / denom;

            const int i0 = std::clamp(int(std::floor((std::min({x0, x1, x2}) - bmin.x()) / dx)), 0, nx);
            const int i1 = std::clamp(int(std::ceil ((std::max({x0, x1, x2}) - bmin.x()) / dx)), 0, nx);
            const int j0 = std::clamp(int(std::floor((std::min({y0, y1, y2}) - bmin.y()) / dy)), 0, ny);
            const int j1 = std::clamp(int(std::ceil ((std::max({y0, y1, y2}) - bmin.y()) / dy)), 0, ny);

            for (int j = j0; j <= j1; ++j) {
                const double py = bmin.y() + j * dy;
                for (int i = i0; i <= i1; ++i) {
                    const double px = bmin.x() + i * dx;
                    const double w0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) * invDen;
                    const double w1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) * invDen;
                    const double w2 = 1.0 - w0 - w1;
                    if (w0 >= -1e-5 && w1 >= -1e-5 && w2 >= -1e-5) {
                        const double pz = w0 * z0 + w1 * z1 + w2 * z2;
                        const int k = idx(i, j);
                        if (isTop) {
                            if (!topValid[k] || pz > zTop[k]) zTop[k] = pz;
                            topValid[k] = 1;
                        }
                        if (isBot) {
                            if (!botValid[k] || pz < zBot[k]) zBot[k] = pz;
                            botValid[k] = 1;
                        }
                    }
                }
            }
        }
    };

    rasterize(false);
    int validCount = 0;
    for (uint8_t v : topValid) validCount += v;
    // 若模型法向未修复导致上表面有效点过少，退回按 |nz| >= normalMinZ 提取上下包络
    if (validCount < nNodes / 10) {
        rasterize(true);
        validCount = 0;
        for (uint8_t v : topValid) validCount += v;
    }
    if (validCount < 4) return res;

    // 2. 自动估计壳体中位壁厚与最大壁厚（95分位）
    std::vector<double> thickSamples;
    thickSamples.reserve(nNodes);
    for (int k = 0; k < nNodes; ++k) {
        if (topValid[k] && botValid[k]) {
            const double th = zTop[k] - zBot[k];
            if (th > 1e-3 && std::isfinite(th)) thickSamples.push_back(th);
        }
    }
    if (!thickSamples.empty()) {
        std::sort(thickSamples.begin(), thickSamples.end());
        res.estimatedMedianThickness = thickSamples[thickSamples.size() / 2];
        res.estimatedMaxThickness    = thickSamples[std::min(thickSamples.size() - 1,
                                                             size_t(thickSamples.size() * 0.95))];
    } else {
        res.estimatedMedianThickness = 1.8;
        res.estimatedMaxThickness    = 1.8;
    }

    // 3. 多源 BFS 最近邻初始化空洞格点，随后执行 调和(ΔZ=0) + 双调和(Δ²Z=0) 保曲率补洞
    std::vector<double> Z = zTop;
    std::vector<int> bfsQueue;
    bfsQueue.reserve(nNodes);
    std::vector<uint8_t> initVisited = topValid;
    for (int k = 0; k < nNodes; ++k) {
        if (topValid[k]) bfsQueue.push_back(k);
    }
    res.inpaintedCells = nNodes - validCount;

    static const int d4x[4] = {-1, 1, 0, 0};
    static const int d4y[4] = {0, 0, -1, 1};
    for (size_t head = 0; head < bfsQueue.size(); ++head) {
        const int cur = bfsQueue[head];
        const int ci = cur % cols;
        const int cj = cur / cols;
        for (int d = 0; d < 4; ++d) {
            const int ni = ci + d4x[d], nj = cj + d4y[d];
            if (ni < 0 || ni > nx || nj < 0 || nj > ny) continue;
            const int nk = idx(ni, nj);
            if (!initVisited[nk]) {
                initVisited[nk] = 1;
                Z[nk] = Z[cur];
                bfsQueue.push_back(nk);
            }
        }
    }

    // 阶段 A：SOR 调和松弛（ΔZ = 0），快速桥接所有微孔与外围空缺
    const double omega = 1.55;
    for (int iter = 0; iter < 80; ++iter) {
        for (int j = 0; j <= ny; ++j) {
            for (int i = 0; i <= nx; ++i) {
                const int k = idx(i, j);
                if (topValid[k]) continue;
                double sum = 0.0;
                int cnt = 0;
                if (i > 0)  { sum += Z[idx(i - 1, j)]; ++cnt; }
                if (i < nx) { sum += Z[idx(i + 1, j)]; ++cnt; }
                if (j > 0)  { sum += Z[idx(i, j - 1)]; ++cnt; }
                if (j < ny) { sum += Z[idx(i, j + 1)]; ++cnt; }
                if (cnt > 0) {
                    const double avg = sum / double(cnt);
                    Z[k] = (1.0 - omega) * Z[k] + omega * avg;
                }
            }
        }
    }

    // 阶段 B：无矩阵共轭梯度（Matrix-Free CG）双调和极小化（min 0.5 * ||Δ_h Z||^2，固定 topValid 节点）
    // 对任意二次曲面（球冠、双曲马鞍面、圆柱壳），孔内精确再现真实曲率而无调和塌陷
    {
        const double hAvg = 0.5 * (dx + dy);
        const double wx = (dx > 1e-9) ? (hAvg * hAvg) / (dx * dx) : 1.0;
        const double wy = (dy > 1e-9) ? (hAvg * hAvg) / (dy * dy) : 1.0;
        const double wb = 0.25;     // 边界 3 阶差分权重，保证外边界与角点满秩且不破坏二次多项式
        const double reg = 1e-10;   // 极小正则项，防止无约束退化网格出现奇异

        std::vector<int> unknownIdx;
        unknownIdx.reserve(res.inpaintedCells);
        for (int k = 0; k < nNodes; ++k) {
            if (!topValid[k]) unknownIdx.push_back(k);
        }

        if (!unknownIdx.empty()) {
            std::vector<double> lap(nNodes, 0.0);
            std::vector<double> rhs(nNodes, 0.0);
            std::vector<double> rVec(nNodes, 0.0);
            std::vector<double> pVec(nNodes, 0.0);
            std::vector<double> ApVec(nNodes, 0.0);

            // 计算 A * v = (D^T D + reg * I_unk) * v（clampKnown=true 时将 topValid 视为 0 扰动，计算线性算子 A*p）
            auto applyD = [&](const std::vector<double>& v, std::vector<double>& outInterior) {
                for (int j = 1; j < ny; ++j) {
                    const int rowOff = j * cols;
                    for (int i = 1; i < nx; ++i) {
                        const int k = rowOff + i;
                        outInterior[k] = wx * (v[k - 1] - 2.0 * v[k] + v[k + 1])
                                       + wy * (v[k - cols] - 2.0 * v[k] + v[k + cols]);
                    }
                }
            };

            auto applyDT = [&](const std::vector<double>& lVal, const std::vector<double>& vSrc,
                               std::vector<double>& outGrad, bool zeroKnown) {
                std::fill(outGrad.begin(), outGrad.end(), 0.0);
                const double wCenter = -2.0 * (wx + wy);
                for (int j = 1; j < ny; ++j) {
                    const int rowOff = j * cols;
                    for (int i = 1; i < nx; ++i) {
                        const int k = rowOff + i;
                        const double lv = lVal[k];
                        outGrad[k - 1]    += wx * lv;
                        outGrad[k + 1]    += wx * lv;
                        outGrad[k - cols] += wy * lv;
                        outGrad[k + cols] += wy * lv;
                        outGrad[k]        += wCenter * lv;
                    }
                }
                // 外网格边界（含 4 角点）3 阶/1 阶光滑正则，确保二次曲面无边角卷翘
                auto addBdy3 = [&](int k0, int k1, int k2, int k3) {
                    const double d3 = vSrc[k0] - 3.0 * vSrc[k1] + 3.0 * vSrc[k2] - vSrc[k3];
                    const double g = wb * wb * d3;
                    outGrad[k0] += g;
                    outGrad[k1] -= 3.0 * g;
                    outGrad[k2] += 3.0 * g;
                    outGrad[k3] -= g;
                };
                if (nx >= 3) {
                    for (int j = 0; j <= ny; ++j) {
                        if (!topValid[idx(0, j)])  addBdy3(idx(0, j), idx(1, j), idx(2, j), idx(3, j));
                        if (!topValid[idx(nx, j)]) addBdy3(idx(nx, j), idx(nx - 1, j), idx(nx - 2, j), idx(nx - 3, j));
                    }
                }
                if (ny >= 3) {
                    for (int i = 0; i <= nx; ++i) {
                        if (!topValid[idx(i, 0)])  addBdy3(idx(i, 0), idx(i, 1), idx(i, 2), idx(i, 3));
                        if (!topValid[idx(i, ny)]) addBdy3(idx(i, ny), idx(i, ny - 1), idx(i, ny - 2), idx(i, ny - 3));
                    }
                }
                for (int k : unknownIdx) {
                    outGrad[k] += reg * vSrc[k];
                }
                if (zeroKnown) {
                    for (int k = 0; k < nNodes; ++k) {
                        if (topValid[k]) outGrad[k] = 0.0;
                    }
                }
            };

            // 初始梯度 grad = D^T D Z，取负方向作为 CG 初值 r_0 = -grad（求解 Z + delta）
            applyD(Z, lap);
            applyDT(lap, Z, rhs, true);

            double rr = 0.0;
            for (int k : unknownIdx) {
                rVec[k] = -rhs[k];
                pVec[k] = rVec[k];
                rr += rVec[k] * rVec[k];
            }

            const double rr0 = rr;
            const int maxCgIters = std::min(600, std::max(300, (nx + ny) * 4));
            if (rr0 > 1e-20) {
                for (int iter = 0; iter < maxCgIters; ++iter) {
                    applyD(pVec, lap);
                    applyDT(lap, pVec, ApVec, true);

                    double pAp = 0.0;
                    for (int k : unknownIdx) {
                        pAp += pVec[k] * ApVec[k];
                    }
                    if (pAp <= 1e-30) break;

                    const double alpha = rr / pAp;
                    double rrNext = 0.0;
                    for (int k : unknownIdx) {
                        Z[k]    += alpha * pVec[k];
                        rVec[k] -= alpha * ApVec[k];
                        rrNext  += rVec[k] * rVec[k];
                    }
                    if (rrNext <= 1e-16 * std::max(1.0, rr0)) break;

                    const double beta = rrNext / rr;
                    for (int k : unknownIdx) {
                        pVec[k] = rVec[k] + beta * pVec[k];
                    }
                    rr = rrNext;
                }
            }
        }
    }

    // 4. 生成规则协调无孔三角网格（交替对角线提升各向同性）
    res.bladeTriangles.reserve(size_t(nx) * size_t(ny) * 2);
    double zMinB = 1e30, zMaxB = -1e30;
    auto pt = [&](int i, int j) {
        const double z = Z[idx(i, j)];
        zMinB = std::min(zMinB, z);
        zMaxB = std::max(zMaxB, z);
        return QVector3D(float(bmin.x() + i * dx), float(bmin.y() + j * dy), float(z));
    };

    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const QVector3D p00 = pt(i,     j);
            const QVector3D p10 = pt(i + 1, j);
            const QVector3D p11 = pt(i + 1, j + 1);
            const QVector3D p01 = pt(i,     j + 1);
            if (((i + j) & 1) == 0) {
                res.bladeTriangles.push_back(Triangle{p00, p10, p11});
                res.bladeTriangles.push_back(Triangle{p00, p11, p01});
            } else {
                res.bladeTriangles.push_back(Triangle{p00, p10, p01});
                res.bladeTriangles.push_back(Triangle{p10, p11, p01});
            }
        }
    }

    res.gridNx = nx;
    res.gridNy = ny;
    res.surfaceZSpan = (zMaxB > zMinB) ? (zMaxB - zMinB) : 0.0;
    res.success = !res.bladeTriangles.empty();
    return res;
}

std::vector<SliceLayer> sliceToolSurfaceAgainstTargetAlongZ(
    const std::vector<Triangle>& toolSurface,
    const std::vector<Triangle>& targetModel,
    double layerHeight,
    double tolerance,
    int /*refineIters*/,
    const SliceProgress* progress,
    const SliceOptions& options)
{
    if (toolSurface.empty() || targetModel.empty() || layerHeight <= 0.0 || tolerance < 0.0) return {};

    const QVector3D nz(0, 0, 1);
    double sminT = 0.0, smaxT = 0.0;
    computeProjRange(targetModel, nz, sminT, smaxT);

    const double ds0 = computeOverlapTopShift(toolSurface, targetModel, nz);
    int steps = std::max(1, int(std::ceil((smaxT - sminT) / layerHeight - 1e-6)));
    steps = std::min(steps, kMaxStepsCap);

    return runSliceCore(toolSurface, targetModel, nz, layerHeight, steps, ds0, tolerance, progress, options);
}

std::vector<SliceLayer> sliceThinPlateAlongDirection(
    const std::vector<Triangle>& toolSurface,
    const std::vector<Triangle>& targetModel,
    const QVector3D& directionUnit,
    double layerStep,
    double thickness,
    double tolerance,
    const SliceProgress* progress,
    const SliceOptions& options)
{
    if (toolSurface.empty() || targetModel.empty() || layerStep <= 0.0 || thickness <= 0.0 || tolerance < 0.0) {
        return {};
    }

    QVector3D n = directionUnit;
    const float nl = n.length();
    if (nl <= 1e-12f) n = QVector3D(0, 0, 1);
    else n /= nl;

    const double ds0 = computeOverlapTopShift(toolSurface, targetModel, n);

    int steps = std::max(1, int(std::ceil(thickness / layerStep - 1e-6)));
    steps = std::min(steps, kMaxStepsCap);

    qDebug() << "[thin-plate] thickness=" << thickness
             << " step=" << layerStep
             << " steps=" << steps
             << " ds0=" << ds0
             << " mode=" << (options.fastMode ? "fast" : "marching-conforming");

    return runSliceCore(toolSurface, targetModel, n, layerStep, steps, ds0, tolerance, progress, options);
}
