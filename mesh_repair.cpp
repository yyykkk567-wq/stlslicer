#include "mesh_repair.h"
#include "mesh_utils.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>

namespace {

struct VKey {
    int64_t ix, iy, iz;
    bool operator==(const VKey& o) const {
        return ix == o.ix && iy == o.iy && iz == o.iz;
    }
};

struct VKeyHash {
    size_t operator()(const VKey& k) const {
        size_t h = 1469598103934665603ULL;
        auto mix = [&](int64_t v) {
            h ^= static_cast<size_t>(v);
            h *= 1099511628211ULL;
        };
        mix(k.ix);
        mix(k.iy);
        mix(k.iz);
        return h;
    }
};

struct EdgeKey {
    int i0, i1; // 约定 i0 < i1
    bool operator==(const EdgeKey& o) const { return i0 == o.i0 && i1 == o.i1; }
};

struct EdgeKeyHash {
    size_t operator()(const EdgeKey& k) const {
        return (static_cast<size_t>(k.i0) << 32) ^ static_cast<size_t>(k.i1) * 0x9e3779b97f4a7c15ULL;
    }
};

struct EdgeUse {
    int triIdx;
    int from; // 三角形内有向边起点
    int to;   // 三角形内有向边终点
};

struct IndexedMesh {
    std::vector<QVector3D> verts;
    std::vector<int> triVerts; // 每三角形 3 个顶点索引
};

static IndexedMesh buildIndexedMesh(const std::vector<Triangle>& tris, double tolerance)
{
    IndexedMesh im;
    const double invTol = 1.0 / std::max(tolerance, 1e-12);
    std::unordered_map<VKey, int, VKeyHash> vmap;
    vmap.reserve(tris.size());
    im.verts.reserve(tris.size() / 2 + 16);
    im.triVerts.reserve(tris.size() * 3);

    auto getOrAdd = [&](const QVector3D& v) -> int {
        if (!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z())) {
            int idx = static_cast<int>(im.verts.size());
            im.verts.push_back(QVector3D(0, 0, 0));
            return idx;
        }
        VKey key{
            static_cast<int64_t>(std::llround(double(v.x()) * invTol)),
            static_cast<int64_t>(std::llround(double(v.y()) * invTol)),
            static_cast<int64_t>(std::llround(double(v.z()) * invTol))
        };
        auto it = vmap.find(key);
        if (it != vmap.end()) return it->second;
        int idx = static_cast<int>(im.verts.size());
        vmap.emplace(key, idx);
        im.verts.push_back(v);
        return idx;
    };

    for (const auto& t : tris) {
        im.triVerts.push_back(getOrAdd(t.v0));
        im.triVerts.push_back(getOrAdd(t.v1));
        im.triVerts.push_back(getOrAdd(t.v2));
    }
    return im;
}

static std::unordered_map<EdgeKey, std::vector<EdgeUse>, EdgeKeyHash>
buildEdgeMap(const IndexedMesh& im, size_t triCount)
{
    std::unordered_map<EdgeKey, std::vector<EdgeUse>, EdgeKeyHash> edgeMap;
    edgeMap.reserve(triCount * 2);

    for (size_t ti = 0; ti < triCount; ++ti) {
        const int v[3] = { im.triVerts[ti * 3], im.triVerts[ti * 3 + 1], im.triVerts[ti * 3 + 2] };
        if (v[0] == v[1] || v[1] == v[2] || v[2] == v[0]) continue; // 退化三角形
        for (int e = 0; e < 3; ++e) {
            const int a = v[e];
            const int b = v[(e + 1) % 3];
            EdgeKey k{ std::min(a, b), std::max(a, b) };
            edgeMap[k].push_back(EdgeUse{ static_cast<int>(ti), a, b });
        }
    }
    return edgeMap;
}

} // namespace

// ============================================================================
// 1. 顶点焊接（空间哈希）
// ============================================================================
int weldVertices(std::vector<Triangle>& tris, double tolerance)
{
    if (tris.empty()) return 0;

    const double invTol = 1.0 / std::max(tolerance, 1e-12);
    std::vector<QVector3D> verts;
    std::unordered_map<VKey, int, VKeyHash> grid;
    grid.reserve(tris.size());

    int removed = 0;
    for (auto& t : tris) {
        QVector3D* ptrs[3] = { &t.v0, &t.v1, &t.v2 };
        for (int vi = 0; vi < 3; ++vi) {
            QVector3D& v = *ptrs[vi];
            if (!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z())) continue;
            VKey key{
                static_cast<int64_t>(std::llround(double(v.x()) * invTol)),
                static_cast<int64_t>(std::llround(double(v.y()) * invTol)),
                static_cast<int64_t>(std::llround(double(v.z()) * invTol))
            };
            auto it = grid.find(key);
            if (it != grid.end()) {
                v = verts[it->second];
                ++removed;
            } else {
                int idx = static_cast<int>(verts.size());
                grid.emplace(key, idx);
                verts.push_back(v);
            }
        }
    }
    return removed;
}

// ============================================================================
// 2. 基于拓扑邻接 BFS 的法向统一（兼容封闭实体与开放曲面）
// ============================================================================
int unifyNormals(std::vector<Triangle>& tris, double weldTolerance)
{
    const int nTris = static_cast<int>(tris.size());
    if (nTris == 0) return 0;

    IndexedMesh im = buildIndexedMesh(tris, weldTolerance);
    auto edgeMap = buildEdgeMap(im, tris.size());

    // 构建流形边邻接表：neighbor = (neighborTri, sameDirectionInitially)
    struct AdjItem {
        int  nbTri;
        bool sameDir; // true 表示共享边方向相同（即绕序冲突，需翻转其一）
    };
    std::vector<std::vector<AdjItem>> adj(nTris);
    std::vector<int> openEdgesPerTri(nTris, 0);

    for (const auto& [k, uses] : edgeMap) {
        if (uses.size() == 1) {
            openEdgesPerTri[uses[0].triIdx]++;
        } else if (uses.size() == 2) {
            const EdgeUse& u0 = uses[0];
            const EdgeUse& u1 = uses[1];
            if (u0.triIdx == u1.triIdx) continue;
            const bool conflict = (u0.from == u1.from && u0.to == u1.to);
            adj[u0.triIdx].push_back(AdjItem{ u1.triIdx, conflict });
            adj[u1.triIdx].push_back(AdjItem{ u0.triIdx, conflict });
        }
    }

    std::vector<uint8_t> visited(nTris, 0);
    std::vector<uint8_t> flipped(nTris, 0);

    for (int seed = 0; seed < nTris; ++seed) {
        if (visited[seed]) continue;

        std::vector<int> comp;
        std::queue<int> q;
        visited[seed] = 1;
        q.push(seed);

        int compOpenEdges = 0;
        while (!q.empty()) {
            const int u = q.front();
            q.pop();
            comp.push_back(u);
            compOpenEdges += openEdgesPerTri[u];

            for (const AdjItem& e : adj[u]) {
                if (visited[e.nbTri]) continue;
                visited[e.nbTri] = 1;
                // 若 u 已翻转，则 u 的实际边方向也反了
                const bool needFlipNb = e.sameDir ? (!flipped[u]) : (flipped[u] != 0);
                flipped[e.nbTri] = needFlipNb ? 1 : 0;
                q.push(e.nbTri);
            }
        }

        // 计算该连通分量的有符号体积（相对质心，提升数值稳定性）和面积加权法向
        QVector3D refPt(0, 0, 0);
        for (int ti : comp) refPt += tris[ti].v0;
        refPt /= float(comp.size());

        double signedVol6 = 0.0;
        double compArea = 0.0;
        QVector3D avgN(0, 0, 0);

        for (int ti : comp) {
            const Triangle& t = tris[ti];
            const QVector3D a = t.v0 - refPt;
            const QVector3D b = (flipped[ti] ? t.v2 : t.v1) - refPt;
            const QVector3D c = (flipped[ti] ? t.v1 : t.v2) - refPt;
            const QVector3D cr = QVector3D::crossProduct(b - a, c - a);
            compArea += 0.5 * double(cr.length());
            avgN += cr;
            signedVol6 += double(QVector3D::dotProduct(a, QVector3D::crossProduct(b, c)));
        }

        const double signedVol = signedVol6 / 6.0;
        const int approxTotalEdges = std::max(1, static_cast<int>(comp.size()) * 3 / 2);
        const double openRatio = double(compOpenEdges) / double(approxTotalEdges);
        const bool treatAsSolid = (compOpenEdges == 0) ||
                                  (openRatio < 0.30 && std::fabs(signedVol) > 1e-4 * std::pow(std::max(compArea, 1e-12), 1.5));

        bool invertWholeComp = false;
        if (treatAsSolid) {
            // 封闭或近封闭实体/薄壳：有符号体积为负说明法向整体朝内，翻转整个分量使其朝外
            if (signedVol < 0.0) invertWholeComp = true;
        } else {
            // 开放单层曲面：按面积加权法向与 +Z 保持一致
            if (QVector3D::dotProduct(avgN, QVector3D(0, 0, 1)) < 0.0f) {
                invertWholeComp = true;
            }
        }

        if (invertWholeComp) {
            for (int ti : comp) flipped[ti] ^= 1;
        }
    }

    int netFlipped = 0;
    for (int i = 0; i < nTris; ++i) {
        if (flipped[i]) {
            std::swap(tris[i].v1, tris[i].v2);
            ++netFlipped;
        }
    }
    return netFlipped;
}

// ============================================================================
// 3. 有向半边有序边界环检测
// ============================================================================
std::vector<EdgeLoop> detectBoundaryLoops(const std::vector<Triangle>& tris, double weldTolerance)
{
    std::vector<EdgeLoop> loops;
    if (tris.empty()) return loops;

    IndexedMesh im = buildIndexedMesh(tris, weldTolerance);
    auto edgeMap = buildEdgeMap(im, tris.size());

    struct DirectedEdge {
        int from;
        int to;
        bool used = false;
    };
    std::vector<DirectedEdge> openEdges;
    std::unordered_map<int, std::vector<int>> outgoing;

    for (const auto& [k, uses] : edgeMap) {
        if (uses.size() == 1) {
            const int id = static_cast<int>(openEdges.size());
            openEdges.push_back(DirectedEdge{ uses[0].from, uses[0].to, false });
            outgoing[uses[0].from].push_back(id);
        }
    }
    if (openEdges.empty()) return loops;

    for (size_t e0 = 0; e0 < openEdges.size(); ++e0) {
        if (openEdges[e0].used) continue;

        EdgeLoop loop;
        const int startV = openEdges[e0].from;
        int curEdge = static_cast<int>(e0);
        int curV = startV;

        while (curEdge >= 0) {
            openEdges[curEdge].used = true;
            loop.vertices.push_back(im.verts[curV]);
            const QVector3D prevDir = (im.verts[openEdges[curEdge].to] - im.verts[curV]).normalized();
            curV = openEdges[curEdge].to;

            if (curV == startV) {
                loop.isClosed = true;
                break;
            }

            // 查找从 curV 出发的下一条未使用开放边
            int nextEdge = -1;
            auto it = outgoing.find(curV);
            if (it != outgoing.end()) {
                float bestScore = -2.0f;
                for (int cand : it->second) {
                    if (openEdges[cand].used) continue;
                    // 若某个候选直接回到起点，优先闭合环
                    if (openEdges[cand].to == startV && loop.vertices.size() >= 2) {
                        nextEdge = cand;
                        break;
                    }
                    const QVector3D candDir = (im.verts[openEdges[cand].to] - im.verts[curV]).normalized();
                    const float score = QVector3D::dotProduct(prevDir, candDir);
                    if (nextEdge < 0 || score > bestScore) {
                        bestScore = score;
                        nextEdge = cand;
                    }
                }
            }
            curEdge = nextEdge;
        }

        if (loop.vertices.size() >= 3) {
            QVector3D c(0, 0, 0);
            for (const auto& p : loop.vertices) c += p;
            c /= float(loop.vertices.size());
            loop.center = c;

            double rSum = 0.0;
            double perim = 0.0;
            const size_t m = loop.vertices.size();
            for (size_t i = 0; i < m; ++i) {
                rSum += double((loop.vertices[i] - c).length());
                if (loop.isClosed || i + 1 < m) {
                    perim += double((loop.vertices[(i + 1) % m] - loop.vertices[i]).length());
                }
            }
            loop.approxRadius = rSum / double(m);
            loop.perimeter = perim;
            loops.push_back(std::move(loop));
        }
    }

    return loops;
}

// ============================================================================
// 4. 网格质量与拓扑分析
// ============================================================================
MeshStats analyzeMesh(const std::vector<Triangle>& tris, double weldTolerance)
{
    MeshStats s;
    s.totalTris = static_cast<int>(tris.size());
    if (tris.empty()) return s;

    computeBBox(tris, s.bboxMin, s.bboxMax);
    const QVector3D refPt = 0.5f * (s.bboxMin + s.bboxMax);

    double signedVol6 = 0.0;
    for (const auto& t : tris) {
        const double area = triArea(t);
        if (!std::isfinite(area) || area < 1e-16) {
            s.degenerateTris++;
            continue;
        }
        s.totalArea += area;
        const QVector3D a = t.v0 - refPt;
        const QVector3D b = t.v1 - refPt;
        const QVector3D c = t.v2 - refPt;
        signedVol6 += double(QVector3D::dotProduct(a, QVector3D::crossProduct(b, c)));
    }
    s.signedVolume = signedVol6 / 6.0;

    IndexedMesh im = buildIndexedMesh(tris, weldTolerance);
    auto edgeMap = buildEdgeMap(im, tris.size());

    std::vector<std::vector<int>> adj(tris.size());
    for (const auto& [k, uses] : edgeMap) {
        if (uses.size() == 1) {
            s.openEdges++;
        } else if (uses.size() == 2) {
            const EdgeUse& u0 = uses[0];
            const EdgeUse& u1 = uses[1];
            if (u0.from == u1.from && u0.to == u1.to) {
                s.inconsistentEdges++;
            }
            adj[u0.triIdx].push_back(u1.triIdx);
            adj[u1.triIdx].push_back(u0.triIdx);
        } else if (uses.size() > 2) {
            s.nonManifoldEdges++;
        }
    }
    s.flippedNormals = s.inconsistentEdges;
    s.isClosed = (s.openEdges == 0 && s.nonManifoldEdges == 0);

    // 统计拓扑连通分量数
    std::vector<uint8_t> vis(tris.size(), 0);
    for (size_t i = 0; i < tris.size(); ++i) {
        if (vis[i]) continue;
        s.connectedComponents++;
        std::queue<int> q;
        vis[i] = 1;
        q.push(static_cast<int>(i));
        while (!q.empty()) {
            int u = q.front(); q.pop();
            for (int nb : adj[u]) {
                if (!vis[nb]) { vis[nb] = 1; q.push(nb); }
            }
        }
    }

    return s;
}
