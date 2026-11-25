// ============================================================================
//  section_tool.cpp — 截面求交法：平面切三角网格，提取闭合轮廓并区分外环与孔
//  改进：
//    1) 过滤共面三角形（三顶点均贴平面时跳过，避免重复内部边）；
//    2) 端点容差匹配扩展至 3x3x3 邻桶查询，避免量化格子边界导致断链；
//    3) classifyLoops 增加 2D AABB 快速剪枝与面积序约束，提升多孔模型性能。
// ============================================================================

#include "stlreader.h"
#include "mesh_utils.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QString>
#include <QTextStream>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Seg {
    QVector3D a, b;
};

struct Loop {
    std::vector<QVector3D> pts;
    double    signedArea = 0.0;
    double    perimeter  = 0.0;
    QVector3D centroid{0, 0, 0};
    double    eqRadius   = 0.0;
    double    eqDiameter = 0.0;
    int       depth      = 0;
    bool      isHole     = false;
};

struct Key {
    int64_t x, y, z;
    bool operator==(const Key& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct KeyHash {
    std::size_t operator()(const Key& k) const {
        std::size_t h = 1469598103934665603ULL;
        auto mix = [&h](int64_t v) { h ^= static_cast<std::size_t>(v); h *= 1099511628211ULL; };
        mix(k.x); mix(k.y); mix(k.z);
        return h;
    }
};

static Key keyOf(const QVector3D& p, double inv)
{
    return Key{
        static_cast<int64_t>(std::llround(double(p.x()) * inv)),
        static_cast<int64_t>(std::llround(double(p.y()) * inv)),
        static_cast<int64_t>(std::llround(double(p.z()) * inv))
    };
}

// ① 平面 × 三角形 → 线段（跳过共面三角形，消除重复边）
static void triPlaneSegment(const Triangle& t, const QVector3D& n, float d, float eps,
                            std::vector<Seg>& out)
{
    const QVector3D v[3] = { t.v0, t.v1, t.v2 };
    float s[3];
    int onCount = 0;
    for (int i = 0; i < 3; ++i) {
        s[i] = QVector3D::dotProduct(n, v[i]) - d;
        if (std::fabs(s[i]) <= eps) ++onCount;
    }
    // 共面三角形跳过（否则三个顶点均在平面上会产生内部杂边）
    if (onCount == 3) return;

    QVector3D pts[4];
    int np = 0;
    auto addPt = [&](const QVector3D& p) {
        for (int k = 0; k < np; ++k)
            if ((pts[k] - p).lengthSquared() < eps * eps) return;
        if (np < 4) pts[np++] = p;
    };

    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        const float si = s[i], sj = s[j];
        const bool onI = std::fabs(si) <= eps;
        const bool onJ = std::fabs(sj) <= eps;

        if (onI) addPt(v[i]);
        if (onI && onJ) continue;

        if ((si > eps && sj < -eps) || (si < -eps && sj > eps)) {
            const double tParam = double(si) / double(si - sj);
            addPt(v[i] + (v[j] - v[i]) * float(tParam));
        }
    }

    if (np == 2) out.push_back(Seg{ pts[0], pts[1] });
}

// ② 线段 → 闭环（3x3x3 邻桶容差匹配，避免量化边界断链）
static std::vector<Loop> chainLoops(const std::vector<Seg>& segs, float tol,
                                    const QVector3D& u, const QVector3D& v)
{
    std::vector<Loop> loops;
    if (segs.empty()) return loops;

    const double inv = 1.0 / double(tol);
    const float tol2 = tol * tol;

    std::unordered_map<Key, std::vector<int>, KeyHash> at;
    at.reserve(segs.size() * 2);
    for (int i = 0; i < static_cast<int>(segs.size()); ++i) {
        at[keyOf(segs[i].a, inv)].push_back(i);
        at[keyOf(segs[i].b, inv)].push_back(i);
    }

    auto findNextUnused = [&](const QVector3D& pt, const std::vector<char>& used) -> int {
        const Key base = keyOf(pt, inv);
        int bestIdx = -1;
        float bestD2 = tol2 * 4.0f; // 允许 2*tol 邻桶内找最近端点
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    Key k{ base.x + dx, base.y + dy, base.z + dz };
                    auto it = at.find(k);
                    if (it == at.end()) continue;
                    for (int cand : it->second) {
                        if (used[cand]) continue;
                        const float da = (segs[cand].a - pt).lengthSquared();
                        const float db = (segs[cand].b - pt).lengthSquared();
                        const float d2 = std::min(da, db);
                        if (d2 <= bestD2) {
                            bestD2 = d2;
                            bestIdx = cand;
                        }
                    }
                }
            }
        }
        return bestIdx;
    };

    std::vector<char> used(segs.size(), 0);
    for (int s0 = 0; s0 < static_cast<int>(segs.size()); ++s0) {
        if (used[s0]) continue;

        std::vector<QVector3D> poly;
        const QVector3D start = segs[s0].a;
        QVector3D cur = start;
        int idx = s0;
        bool closed = false;

        for (int guard = 0; guard <= static_cast<int>(segs.size()) + 2; ++guard) {
            used[idx] = 1;
            poly.push_back(cur);

            const bool aIsCur = (segs[idx].a - cur).lengthSquared() <= (segs[idx].b - cur).lengthSquared();
            cur = aIsCur ? segs[idx].b : segs[idx].a;

            if ((cur - start).lengthSquared() <= tol2 * 4.0f && poly.size() >= 3) {
                closed = true;
                break;
            }

            const int nxt = findNextUnused(cur, used);
            if (nxt < 0) break;
            idx = nxt;
        }

        if (!closed || poly.size() < 3) continue;

        Loop L;
        L.pts = std::move(poly);

        double A2 = 0.0;
        double per = 0.0;
        QVector3D c(0, 0, 0);
        const int m = static_cast<int>(L.pts.size());
        for (int i = 0; i < m; ++i) {
            const QVector3D& p = L.pts[i];
            const QVector3D& q = L.pts[(i + 1) % m];
            const double xi = QVector3D::dotProduct(p, u), yi = QVector3D::dotProduct(p, v);
            const double xj = QVector3D::dotProduct(q, u), yj = QVector3D::dotProduct(q, v);
            A2  += xi * yj - xj * yi;
            per += (q - p).length();
            c   += p;
        }
        L.signedArea = A2 * 0.5;
        L.perimeter  = per;
        L.centroid   = c / float(m);

        const double absA = std::fabs(L.signedArea);
        L.eqRadius   = std::sqrt(std::max(0.0, absA) / M_PI);
        L.eqDiameter = 2.0 * L.eqRadius;
        loops.push_back(std::move(L));
    }

    return loops;
}

static bool pointInPoly2D(double px, double py, const std::vector<std::pair<double, double>>& poly)
{
    bool inside = false;
    const size_t m = poly.size();
    for (size_t i = 0, j = m - 1; i < m; j = i++) {
        const double xi = poly[i].first, yi = poly[i].second;
        const double xj = poly[j].first, yj = poly[j].second;
        if (((yi > py) != (yj > py)) &&
            (px < (xj - xi) * (py - yi) / (yj - yi + 1e-30) + xi))
            inside = !inside;
    }
    return inside;
}

static void classifyLoops(std::vector<Loop>& loops, const QVector3D& u, const QVector3D& v)
{
    struct Poly2D {
        std::vector<std::pair<double, double>> pts;
        double minX = 1e30, maxX = -1e30, minY = 1e30, maxY = -1e30;
    };
    const int n = static_cast<int>(loops.size());
    std::vector<Poly2D> p2(n);
    for (int i = 0; i < n; ++i) {
        p2[i].pts.reserve(loops[i].pts.size());
        for (const auto& pt : loops[i].pts) {
            const double x = QVector3D::dotProduct(pt, u);
            const double y = QVector3D::dotProduct(pt, v);
            p2[i].pts.emplace_back(x, y);
            p2[i].minX = std::min(p2[i].minX, x); p2[i].maxX = std::max(p2[i].maxX, x);
            p2[i].minY = std::min(p2[i].minY, y); p2[i].maxY = std::max(p2[i].maxY, y);
        }
    }

    for (int i = 0; i < n; ++i) {
        if (p2[i].pts.empty()) continue;
        const double px = p2[i].pts[0].first;
        const double py = p2[i].pts[0].second;
        int depth = 0;
        for (int j = 0; j < n; ++j) {
            if (i == j || p2[j].pts.size() < 3) continue;
            if (std::fabs(loops[j].signedArea) <= std::fabs(loops[i].signedArea)) continue;
            if (px < p2[j].minX || px > p2[j].maxX || py < p2[j].minY || py > p2[j].maxY) continue;
            if (pointInPoly2D(px, py, p2[j].pts)) ++depth;
        }
        loops[i].depth  = depth;
        loops[i].isHole = (depth % 2 == 1);
    }
}

int main(int argc, char* argv[])
{
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);

    QString path = "test_models/generality_suite/01_倾斜双曲马鞍面_9圆孔_模型.stl";
    char    axis = 'z';
    int     levels = 1;
    double  tol = 0.001;

    for (int i = 1; i < argc; ++i) {
        QString a = QString::fromLocal8Bit(argv[i]);
        if (a.startsWith("axis="))         axis = a.mid(5).at(0).toLower().toLatin1();
        else if (a.startsWith("levels="))  levels = std::max(1, a.mid(7).toInt());
        else if (a.startsWith("tol="))     tol = a.mid(4).toDouble();
        else if (i == 1)                   path = a;
    }
    if (tol <= 0) tol = 0.001;

    out << "========================================\n";
    out << "  截面求交法 — 轮廓与孔提取\n";
    out << "========================================\n";
    const std::vector<Triangle> tris = loadStl(path);
    if (tris.empty()) { out << "ERROR: 模型读取失败: " << path << "\n"; return 1; }

    QVector3D bbMin, bbMax;
    computeBBox(tris, bbMin, bbMax);

    QVector3D n(0, 0, 1);
    if (axis == 'x') n = QVector3D(1, 0, 0);
    else if (axis == 'y') n = QVector3D(0, 1, 0);

    const float lo = (axis == 'x') ? bbMin.x() : (axis == 'y') ? bbMin.y() : bbMin.z();
    const float hi = (axis == 'x') ? bbMax.x() : (axis == 'y') ? bbMax.y() : bbMax.z();

    out << "  模型: " << QFileInfo(path).fileName() << "\n";
    out << "  三角形: " << tris.size() << "\n";
    out << QString("  包围盒: (%1,%2,%3) -> (%4,%5,%6)\n")
               .arg(bbMin.x(), 0, 'f', 2).arg(bbMin.y(), 0, 'f', 2).arg(bbMin.z(), 0, 'f', 2)
               .arg(bbMax.x(), 0, 'f', 2).arg(bbMax.y(), 0, 'f', 2).arg(bbMax.z(), 0, 'f', 2);
    out << "  切平面法向: " << QChar(axis) << QString("   层数: %1   容差: %2 mm\n\n").arg(levels).arg(tol, 0, 'f', 4);

    QVector3D u = QVector3D::crossProduct(n, QVector3D(0, 1, 0));
    if (u.lengthSquared() < 1e-9f) u = QVector3D::crossProduct(n, QVector3D(1, 0, 0));
    u.normalize();
    QVector3D v = QVector3D::crossProduct(n, u).normalized();

    QFile csv("section_loops.csv");
    const bool csvOk = csv.open(QIODevice::WriteOnly | QIODevice::Text);
    QTextStream cs(&csv);
    if (csvOk) cs << "level,planeCoord,loopId,type,verts,area_mm2,perimeter_mm,eqDiameter_mm,cx,cy,cz\n";

    QFile csv2("section_contours.csv");
    const bool csv2Ok = csv2.open(QIODevice::WriteOnly | QIODevice::Text);
    QTextStream c2(&csv2);
    if (csv2Ok) c2 << "level,loopId,type,ptIndex,x,y,z\n";

    const float eps = std::max(1e-6f, float(tol));
    int grandHoles = 0;
    double grandHoleArea = 0.0;
    double minD = 1e30, maxD = 0.0;
    std::vector<double> allD;

    for (int li = 0; li < levels; ++li) {
        const double frac = (levels == 1) ? 0.5 : (double(li) + 0.5) / levels;
        const float d = float(lo + (hi - lo) * frac);

        std::vector<Seg> segs;
        segs.reserve(tris.size() / 8 + 16);
        for (const auto& t : tris) triPlaneSegment(t, n, d, eps, segs);

        std::vector<Loop> loops = chainLoops(segs, float(tol), u, v);
        classifyLoops(loops, u, v);
        std::sort(loops.begin(), loops.end(),
                  [](const Loop& A, const Loop& B) { return std::fabs(A.signedArea) > std::fabs(B.signedArea); });

        int holes = 0;
        for (const auto& L : loops) if (L.isHole) ++holes;

        out << QString("---- 第 %1 层  平面坐标 = %2  ----\n").arg(li + 1).arg(d, 0, 'f', 3);
        out << QString("     线段 %1 条   闭合环 %2 个   外环 %3 个   孔（内环）%4 个\n")
                   .arg(segs.size()).arg(loops.size()).arg(loops.size() - holes).arg(holes);

        for (int k = 0; k < static_cast<int>(loops.size()); ++k) {
            const Loop& L = loops[k];
            out << QString("     #%1 %2 verts=%3  area=%4 mm2  perim=%5 mm  eqD=%6 mm  depth=%7\n")
                       .arg(k, 2)
                       .arg(L.isHole ? "孔  " : "外环")
                       .arg(L.pts.size(), 5)
                       .arg(std::fabs(L.signedArea), 10, 'f', 3)
                       .arg(L.perimeter, 9, 'f', 2)
                       .arg(L.eqDiameter, 8, 'f', 3)
                       .arg(L.depth);

            if (csvOk) {
                cs << (li + 1) << ',' << QString::number(d, 'f', 3) << ',' << k << ','
                   << (L.isHole ? "hole" : "outer") << ',' << static_cast<int>(L.pts.size()) << ','
                   << QString::number(std::fabs(L.signedArea), 'f', 3) << ','
                   << QString::number(L.perimeter, 'f', 3) << ','
                   << QString::number(L.eqDiameter, 'f', 3) << ','
                   << QString::number(L.centroid.x(), 'f', 3) << ','
                   << QString::number(L.centroid.y(), 'f', 3) << ','
                   << QString::number(L.centroid.z(), 'f', 3) << '\n';
            }

            if (L.isHole) {
                ++grandHoles;
                grandHoleArea += std::fabs(L.signedArea);
                allD.push_back(L.eqDiameter);
                minD = std::min(minD, L.eqDiameter);
                maxD = std::max(maxD, L.eqDiameter);
            }

            if (csv2Ok) {
                const char* ty = L.isHole ? "hole" : "outer";
                for (int pi = 0; pi < static_cast<int>(L.pts.size()); ++pi) {
                    c2 << (li + 1) << ',' << k << ',' << ty << ',' << pi << ','
                       << QString::number(L.pts[pi].x(), 'f', 4) << ','
                       << QString::number(L.pts[pi].y(), 'f', 4) << ','
                       << QString::number(L.pts[pi].z(), 'f', 4) << '\n';
                }
            }
        }
        out << "\n";
    }

    double meanD = 0.0;
    for (double x : allD) meanD += x;
    if (!allD.empty()) meanD /= double(allD.size());

    out << "========================================\n";
    out << "  汇总\n";
    out << "========================================\n";
    out << QString("  总层数        : %1\n").arg(levels);
    out << QString("  孔（内环）总数 : %1\n").arg(grandHoles);
    out << QString("  孔总面积      : %1 mm²\n").arg(grandHoleArea, 0, 'f', 3);
    if (!allD.empty()) {
        out << QString("  等效孔径      : min %1 / mean %2 / max %3 mm\n")
                   .arg(minD, 0, 'f', 3).arg(meanD, 0, 'f', 3).arg(maxD, 0, 'f', 3);
    }
    if (csvOk) { csv.close(); out << "\n  环表已写入: " << QDir::current().filePath("section_loops.csv") << "\n"; }
    if (csv2Ok) { csv2.close(); out << "  轮廓点已写入: " << QDir::current().filePath("section_contours.csv") << "\n"; }
    out << "Done.\n";
    return 0;
}
