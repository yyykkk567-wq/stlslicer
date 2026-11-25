#include "mesh_utils.h"
#include <algorithm>
#include <cmath>
#include <limits>

QVector3D triNormalRaw(const Triangle& t)
{
    return QVector3D::crossProduct(t.v1 - t.v0, t.v2 - t.v0);
}

QVector3D triUnitNormal(const Triangle& t)
{
    QVector3D n = triNormalRaw(t);
    const float len = n.length();
    if (len > 1e-12f && std::isfinite(len)) return n / len;
    return QVector3D(0, 0, 0);
}

double triArea(const Triangle& t)
{
    return 0.5 * double(triNormalRaw(t).length());
}

void computeBBox(const std::vector<Triangle>& tris, QVector3D& bmin, QVector3D& bmax)
{
    bmin = QVector3D( std::numeric_limits<float>::infinity(),
                      std::numeric_limits<float>::infinity(),
                      std::numeric_limits<float>::infinity());
    bmax = QVector3D(-std::numeric_limits<float>::infinity(),
                     -std::numeric_limits<float>::infinity(),
                     -std::numeric_limits<float>::infinity());
    for (const auto& t : tris) {
        for (const auto& v : {t.v0, t.v1, t.v2}) {
            if (!std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z())) continue;
            bmin.setX(std::min(bmin.x(), v.x()));
            bmin.setY(std::min(bmin.y(), v.y()));
            bmin.setZ(std::min(bmin.z(), v.z()));
            bmax.setX(std::max(bmax.x(), v.x()));
            bmax.setY(std::max(bmax.y(), v.y()));
            bmax.setZ(std::max(bmax.z(), v.z()));
        }
    }
    if (!std::isfinite(bmin.x())) {
        bmin = QVector3D(0, 0, 0);
        bmax = QVector3D(0, 0, 0);
    }
}

void computeProjRange(const std::vector<Triangle>& tris,
                      const QVector3D& dirUnit,
                      double& smin,
                      double& smax)
{
    smin =  std::numeric_limits<double>::infinity();
    smax = -std::numeric_limits<double>::infinity();
    for (const auto& t : tris) {
        for (const auto& v : {t.v0, t.v1, t.v2}) {
            const double s = double(QVector3D::dotProduct(dirUnit, v));
            if (!std::isfinite(s)) continue;
            smin = std::min(smin, s);
            smax = std::max(smax, s);
        }
    }
    if (!std::isfinite(smin)) {
        smin = 0.0;
        smax = 0.0;
    }
}

void projRangeZ(const std::vector<Triangle>& tris, double& zmin, double& zmax)
{
    computeProjRange(tris, QVector3D(0, 0, 1), zmin, zmax);
}

QVector2D bboxCenterXY(const std::vector<Triangle>& tris)
{
    QVector3D bmin, bmax;
    computeBBox(tris, bmin, bmax);
    return QVector2D(0.5f * (bmin.x() + bmax.x()), 0.5f * (bmin.y() + bmax.y()));
}

void translateTrianglesInPlace(std::vector<Triangle>& tris, const QVector3D& offset)
{
    for (auto& t : tris) {
        t.v0 += offset;
        t.v1 += offset;
        t.v2 += offset;
    }
}

void rotateTrianglesInPlace(std::vector<Triangle>& tris, const QQuaternion& q)
{
    for (auto& t : tris) {
        t.v0 = q.rotatedVector(t.v0);
        t.v1 = q.rotatedVector(t.v1);
        t.v2 = q.rotatedVector(t.v2);
    }
}

QVector3D areaWeightedNormal(const std::vector<Triangle>& tris)
{
    double nx = 0.0, ny = 0.0, nz = 0.0;
    for (const auto& t : tris) {
        const QVector3D n = triNormalRaw(t);
        if (!std::isfinite(n.x()) || !std::isfinite(n.y()) || !std::isfinite(n.z())) continue;
        nx += double(n.x());
        ny += double(n.y());
        nz += double(n.z());
    }
    const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (len > 1e-12 && std::isfinite(len)) {
        return QVector3D(float(nx / len), float(ny / len), float(nz / len));
    }
    return QVector3D(0, 0, 1);
}

// 3x3 实对称矩阵 Jacobi 特征值分解
static void jacobiEigen3x3(double A[3][3], double V[3][3], double d[3])
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            V[i][j] = (i == j) ? 1.0 : 0.0;

    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        double maxOff = std::fabs(A[0][1]);
        if (std::fabs(A[0][2]) > maxOff) { maxOff = std::fabs(A[0][2]); p = 0; q = 2; }
        if (std::fabs(A[1][2]) > maxOff) { maxOff = std::fabs(A[1][2]); p = 1; q = 2; }
        if (maxOff < 1e-15) break;

        const double app = A[p][p], aqq = A[q][q], apq = A[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0.0)
            ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
            : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;

        A[p][p] = app - t * apq;
        A[q][q] = aqq + t * apq;
        A[p][q] = A[q][p] = 0.0;

        for (int r = 0; r < 3; ++r) {
            if (r == p || r == q) continue;
            const double arp = A[r][p], arq = A[r][q];
            A[r][p] = A[p][r] = c * arp - s * arq;
            A[r][q] = A[q][r] = s * arp + c * arq;
        }
        for (int r = 0; r < 3; ++r) {
            const double vrp = V[r][p], vrq = V[r][q];
            V[r][p] = c * vrp - s * vrq;
            V[r][q] = s * vrp + c * vrq;
        }
    }
    for (int i = 0; i < 3; ++i) d[i] = A[i][i];
}

PcaAxes computeMeshPCA(const std::vector<Triangle>& tris)
{
    PcaAxes res;
    if (tris.empty()) return res;

    // 1. 面积加权质心
    double sumW = 0.0;
    double cx = 0.0, cy = 0.0, cz = 0.0;
    for (const auto& t : tris) {
        const double a = triArea(t);
        if (a <= 1e-18 || !std::isfinite(a)) continue;
        const double mx = (double(t.v0.x()) + t.v1.x() + t.v2.x()) / 3.0;
        const double my = (double(t.v0.y()) + t.v1.y() + t.v2.y()) / 3.0;
        const double mz = (double(t.v0.z()) + t.v1.z() + t.v2.z()) / 3.0;
        if (!std::isfinite(mx) || !std::isfinite(my) || !std::isfinite(mz)) continue;
        cx += a * mx; cy += a * my; cz += a * mz;
        sumW += a;
    }
    if (sumW <= 1e-18) return res;
    cx /= sumW; cy /= sumW; cz /= sumW;
    res.centroid = QVector3D(float(cx), float(cy), float(cz));

    // 2. 面积加权 3x3 协方差矩阵（包含三角形内二阶矩近似，比纯质心更稳健）
    double C[3][3] = {{0}};
    for (const auto& t : tris) {
        const double a = triArea(t);
        if (a <= 1e-18 || !std::isfinite(a)) continue;
        const double p[3][3] = {
            { double(t.v0.x()) - cx, double(t.v0.y()) - cy, double(t.v0.z()) - cz },
            { double(t.v1.x()) - cx, double(t.v1.y()) - cy, double(t.v1.z()) - cz },
            { double(t.v2.x()) - cx, double(t.v2.y()) - cy, double(t.v2.z()) - cz }
        };
        const double m[3] = {
            (p[0][0] + p[1][0] + p[2][0]) / 3.0,
            (p[0][1] + p[1][1] + p[2][1]) / 3.0,
            (p[0][2] + p[1][2] + p[2][2]) / 3.0
        };
        // 精确三角形面积积分：E[x_i x_j] = (1/12)*(sum_k p_ki p_kj + 9*m_i m_j)
        const double w = a / 12.0;
        for (int i = 0; i < 3; ++i) {
            for (int j = i; j < 3; ++j) {
                const double s = p[0][i]*p[0][j] + p[1][i]*p[1][j] + p[2][i]*p[2][j] + 9.0*m[i]*m[j];
                C[i][j] += w * s;
            }
        }
    }
    for (int i = 0; i < 3; ++i)
        for (int j = i; j < 3; ++j)
            C[j][i] = C[i][j] /= sumW;

    double V[3][3], evals[3];
    jacobiEigen3x3(C, V, evals);

    // 按特征值降序排列：0=major, 1=mid, 2=minor
    int idx[3] = {0, 1, 2};
    std::sort(idx, idx + 3, [&](int a, int b) { return evals[a] > evals[b]; });

    auto colVec = [&](int k) {
        QVector3D v(float(V[0][k]), float(V[1][k]), float(V[2][k]));
        return v.normalized();
    };
    res.majorAxis = colVec(idx[0]);
    res.midAxis   = colVec(idx[1]);
    res.minorAxis = colVec(idx[2]);
    res.eigenvalues[0] = evals[idx[0]];
    res.eigenvalues[1] = evals[idx[1]];
    res.eigenvalues[2] = evals[idx[2]];

    // 符号消歧：优先与 +Z 同向（避免上下颠倒）
    if (QVector3D::dotProduct(res.minorAxis, QVector3D(0, 0, 1)) < 0.0f) {
        res.minorAxis = -res.minorAxis;
    }
    return res;
}

QVector3D estimateBuildDirection(const std::vector<Triangle>& tris, bool usePCA)
{
    if (tris.empty()) return QVector3D(0, 0, 1);
    if (!usePCA) return areaWeightedNormal(tris);

    PcaAxes pca = computeMeshPCA(tris);
    // 若模型近似各向同性（球体/立方体，最小与次大特征值接近），退回 +Z 或面积加权法向
    if (pca.eigenvalues[1] > 1e-12 && (pca.eigenvalues[2] / pca.eigenvalues[1]) < 0.75) {
        return pca.minorAxis;
    }
    return areaWeightedNormal(tris);
}

void fullFlattenAlign(std::vector<Triangle>& tgt,
                      std::vector<Triangle>& blade,
                      bool alignXY,
                      bool usePCA)
{
    QVector3D dir = estimateBuildDirection(tgt, usePCA).normalized();
    if (dir.lengthSquared() < 1e-12f) dir = QVector3D(0, 0, 1);

    QQuaternion q = QQuaternion::rotationTo(dir, QVector3D(0, 0, 1));
    rotateTrianglesInPlace(tgt, q);
    rotateTrianglesInPlace(blade, q);

    alignZBottomOnly(tgt, blade, alignXY);
}

void alignZBottomOnly(std::vector<Triangle>& tgt,
                      std::vector<Triangle>& blade,
                      bool alignXY)
{
    double zminT = 0.0, zmaxT = 0.0, zminB = 0.0, zmaxB = 0.0;
    projRangeZ(tgt, zminT, zmaxT);
    projRangeZ(blade, zminB, zmaxB);

    translateTrianglesInPlace(tgt, QVector3D(0, 0, float(-zminT)));
    translateTrianglesInPlace(blade, QVector3D(0, 0, float(-zminB)));

    if (alignXY) {
        QVector2D cT = bboxCenterXY(tgt);
        QVector2D cB = bboxCenterXY(blade);
        QVector2D d = cT - cB;
        translateTrianglesInPlace(blade, QVector3D(d.x(), d.y(), 0.0f));
    }
}
