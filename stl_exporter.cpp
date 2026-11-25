#include "stl_exporter.h"
#include "mesh_utils.h"

#include <QFile>
#include <QFileInfo>
#include <QDateTime>
#include <QDebug>
#include <cstring>
#include <cmath>
#include <limits>
#include <vector>

static inline bool isFiniteVec(const QVector3D& p)
{
    return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z());
}

static inline float area2(const Triangle& t)
{
    return triNormalRaw(t).lengthSquared();
}

static std::vector<Triangle> sanitize(const std::vector<Triangle>& in,
                                      bool doubleSided,
                                      bool disableFilter,
                                      double minArea2Scale,
                                      double minArea2Abs,
                                      std::size_t* removedCountOut)
{
    std::vector<Triangle> out;
    out.reserve(in.size() * (doubleSided ? 2 : 1));

    std::size_t removed = 0;
    QVector3D mn, mx;
    computeBBox(in, mn, mx);
    const double diag2 = double((mx - mn).lengthSquared());

    const double epsArea2 = disableFilter
                                ? 0.0
                                : std::max(minArea2Abs, diag2 * std::max(0.0, minArea2Scale));

    for (const auto& t : in) {
        if (!isFiniteVec(t.v0) || !isFiniteVec(t.v1) || !isFiniteVec(t.v2)) { ++removed; continue; }
        if (!disableFilter && area2(t) <= float(epsArea2)) { ++removed; continue; }

        out.push_back(t);
        if (doubleSided) {
            Triangle r = t;
            std::swap(r.v1, r.v2);
            out.push_back(r);
        }
    }
    if (removedCountOut) *removedCountOut = removed;
    return out;
}

static std::vector<Triangle> applyRebaseCopy(const std::vector<Triangle>& in,
                                             bool rebaseToOrigin,
                                             QVector3D* outAppliedShift)
{
    if (!rebaseToOrigin) {
        if (outAppliedShift) *outAppliedShift = QVector3D(0, 0, 0);
        return in;
    }
    QVector3D mn, mx;
    computeBBox(in, mn, mx);
    const QVector3D shift = 0.5f * (mn + mx);
    if (outAppliedShift) *outAppliedShift = shift;

    std::vector<Triangle> out;
    out.reserve(in.size());
    for (auto t : in) {
        t.v0 -= shift;
        t.v1 -= shift;
        t.v2 -= shift;
        out.push_back(t);
    }
    return out;
}

bool saveTrianglesToStlRebased(const QString& filePath,
                               const std::vector<Triangle>& tris,
                               bool doubleSided,
                               bool disableFilter,
                               double minArea2Scale,
                               double minArea2Abs,
                               bool rebaseToOrigin,
                               QVector3D* outAppliedShift,
                               std::size_t* removedCountOut)
{
    QVector3D shift;
    auto rebased = applyRebaseCopy(tris, rebaseToOrigin, &shift);

    std::size_t removed = 0;
    auto clean = sanitize(rebased, doubleSided, disableFilter, minArea2Scale, minArea2Abs, &removed);

    QFile f(filePath);
    if (!f.open(QIODevice::WriteOnly)) return false;

    // 单次连续内存打包写出（替代逐面片 write 系统调用，大网格导出提速 10x+）
    const quint32 n = static_cast<quint32>(clean.size());
    const size_t totalBytes = 84 + static_cast<size_t>(n) * 50;
    std::vector<char> buf(totalBytes, 0);

    const QByteArray hdrTag = QString("stlslicer binary | %1")
                                  .arg(QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss"))
                                  .toUtf8();
    std::memcpy(buf.data(), hdrTag.constData(), std::min<size_t>(80, static_cast<size_t>(hdrTag.size())));
    std::memcpy(buf.data() + 80, &n, sizeof(n));

    char* dst = buf.data() + 84;
    for (const auto& t : clean) {
        const QVector3D nrm = triUnitNormal(t);
        const float data[12] = {
            nrm.x(), nrm.y(), nrm.z(),
            t.v0.x(), t.v0.y(), t.v0.z(),
            t.v1.x(), t.v1.y(), t.v1.z(),
            t.v2.x(), t.v2.y(), t.v2.z()
        };
        std::memcpy(dst, data, 48);
        // 末尾 2 字节 attr 已初始化为 0
        dst += 50;
    }

    const qint64 written = f.write(buf.data(), static_cast<qint64>(buf.size()));
    f.close();
    if (written != static_cast<qint64>(buf.size())) return false;

    if (outAppliedShift) *outAppliedShift = shift;
    if (removedCountOut) *removedCountOut = removed;

    const QString err = quickStlBinarySanity(filePath);
    if (!err.isEmpty()) {
        qWarning() << "[stl] sanity failed:" << err;
        return false;
    }
    return true;
}

bool saveTrianglesToAsciiStlRebased(const QString& filePath,
                                    const std::vector<Triangle>& tris,
                                    bool doubleSided,
                                    bool disableFilter,
                                    double minArea2Scale,
                                    double minArea2Abs,
                                    bool rebaseToOrigin,
                                    QVector3D* outAppliedShift,
                                    std::size_t* removedCountOut)
{
    QVector3D shift;
    auto rebased = applyRebaseCopy(tris, rebaseToOrigin, &shift);

    std::size_t removed = 0;
    auto clean = sanitize(rebased, doubleSided, disableFilter, minArea2Scale, minArea2Abs, &removed);

    QFile f(filePath);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) return false;

    QByteArray outBuf;
    outBuf.reserve(static_cast<int>(clean.size() * 220 + 64));
    outBuf.append("solid stlslicer\n");
    for (const auto& t : clean) {
        const QVector3D nrm = triUnitNormal(t);
        outBuf.append(QString("  facet normal %1 %2 %3\n"
                              "    outer loop\n"
                              "      vertex %4 %5 %6\n"
                              "      vertex %7 %8 %9\n"
                              "      vertex %10 %11 %12\n"
                              "    endloop\n"
                              "  endfacet\n")
                          .arg(nrm.x()).arg(nrm.y()).arg(nrm.z())
                          .arg(t.v0.x()).arg(t.v0.y()).arg(t.v0.z())
                          .arg(t.v1.x()).arg(t.v1.y()).arg(t.v1.z())
                          .arg(t.v2.x()).arg(t.v2.y()).arg(t.v2.z())
                          .toUtf8());
    }
    outBuf.append("endsolid stlslicer\n");
    const qint64 written = f.write(outBuf);
    f.close();
    if (written != outBuf.size()) return false;

    if (outAppliedShift) *outAppliedShift = shift;
    if (removedCountOut) *removedCountOut = removed;
    return true;
}

bool saveTrianglesToStl(const QString& filePath,
                        const std::vector<Triangle>& tris,
                        bool doubleSided,
                        bool disableFilter,
                        double minArea2Scale,
                        double minArea2Abs,
                        std::size_t* removedCountOut)
{
    return saveTrianglesToStlRebased(filePath, tris,
                                     doubleSided, disableFilter,
                                     minArea2Scale, minArea2Abs,
                                     /*rebaseToOrigin*/ false,
                                     /*outAppliedShift*/ nullptr,
                                     removedCountOut);
}

bool saveTrianglesToAsciiStl(const QString& filePath,
                             const std::vector<Triangle>& tris,
                             bool doubleSided,
                             bool disableFilter,
                             double minArea2Scale,
                             double minArea2Abs,
                             std::size_t* removedCountOut)
{
    return saveTrianglesToAsciiStlRebased(filePath, tris,
                                          doubleSided, disableFilter,
                                          minArea2Scale, minArea2Abs,
                                          /*rebaseToOrigin*/ false,
                                          /*outAppliedShift*/ nullptr,
                                          removedCountOut);
}

bool saveTrianglesToStlWithShift(const QString& filePath,
                                 const std::vector<Triangle>& tris,
                                 const QVector3D& shift,
                                 bool doubleSided,
                                 bool disableFilter,
                                 double minArea2Scale,
                                 double minArea2Abs,
                                 std::size_t* removedCountOut)
{
    if (shift.isNull()) {
        return saveTrianglesToStlRebased(filePath, tris,
                                         doubleSided, disableFilter,
                                         minArea2Scale, minArea2Abs,
                                         /*rebaseToOrigin*/ false,
                                         /*outAppliedShift*/ nullptr,
                                         removedCountOut);
    }
    std::vector<Triangle> shifted;
    shifted.reserve(tris.size());
    for (auto t : tris) {
        t.v0 -= shift;
        t.v1 -= shift;
        t.v2 -= shift;
        shifted.push_back(t);
    }
    return saveTrianglesToStlRebased(filePath, shifted,
                                     doubleSided, disableFilter,
                                     minArea2Scale, minArea2Abs,
                                     /*rebaseToOrigin*/ false,
                                     /*outAppliedShift*/ nullptr,
                                     removedCountOut);
}

QString quickStlBinarySanity(const QString& filePath)
{
    QFile f(filePath);
    if (!f.open(QIODevice::ReadOnly)) return "cannot open file";
    const qint64 size = QFileInfo(f).size();
    if (size < 84) { f.close(); return "file too small"; }

    if (!f.seek(80)) { f.close(); return "seek failed"; }
    quint32 n = 0;
    if (f.read(reinterpret_cast<char*>(&n), sizeof(n)) != sizeof(n)) { f.close(); return "read count failed"; }

    const qint64 expect = 84LL + 50LL * static_cast<qint64>(n);
    f.close();

    if (size != expect) {
        return QString("size mismatch: size=%1, expect=%2 (count=%3)").arg(size).arg(expect).arg(n);
    }
    return QString();
}
