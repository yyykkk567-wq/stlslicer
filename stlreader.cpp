#include "stlreader.h"
#include <QFile>
#include <QDataStream>
#include <QTextStream>
#include <QRegularExpression>
#include <cmath>
#include <cstring>

static inline bool isFinitePt(float x, float y, float z)
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

std::vector<Triangle> loadStl(const QString& filename)
{
    std::vector<Triangle> tris;
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly)) return tris;

    const qint64 fileSize = file.size();
    if (fileSize < 15) return tris;

    // 1. 优先按标准二进制 STL 长度规则判定：size == 84 + 50 * triCount
    bool isBinary = false;
    quint32 binaryCount = 0;
    if (fileSize >= 84) {
        file.seek(80);
        if (file.read(reinterpret_cast<char*>(&binaryCount), sizeof(binaryCount)) == sizeof(binaryCount)) {
            const qint64 expectedSize = 84LL + 50LL * static_cast<qint64>(binaryCount);
            if (expectedSize == fileSize) {
                isBinary = true;
            }
        }
    }

    // 2. 若不满足严格二进制长度，检测是否为 ASCII STL
    bool isAscii = false;
    if (!isBinary) {
        file.seek(0);
        const QByteArray sample = file.read(std::min<qint64>(fileSize, 1024));
        const QByteArray trimmed = sample.trimmed();
        if (trimmed.startsWith("solid") &&
            (sample.contains("facet") || sample.contains("vertex") || sample.contains("endsolid"))) {
            isAscii = true;
        } else if (fileSize >= 84) {
            // 兼容尾部带少量冗余字节的非标准二进制 STL
            isBinary = true;
        }
    }

    if (isAscii) {
        file.seek(0);
        QTextStream in(&file);
        static const QRegularExpression wsRe(QStringLiteral("\\s+"));

        QVector3D verts[3];
        int vIdx = 0;
        while (!in.atEnd()) {
            const QString line = in.readLine().trimmed();
            if (line.startsWith(QLatin1String("vertex"), Qt::CaseInsensitive)) {
                const QStringList parts = line.split(wsRe, Qt::SkipEmptyParts);
                if (parts.size() >= 4) {
                    bool ok0 = false, ok1 = false, ok2 = false;
                    const float x = parts[1].toFloat(&ok0);
                    const float y = parts[2].toFloat(&ok1);
                    const float z = parts[3].toFloat(&ok2);
                    if (ok0 && ok1 && ok2 && isFinitePt(x, y, z)) {
                        verts[vIdx++] = QVector3D(x, y, z);
                        if (vIdx == 3) {
                            tris.push_back(Triangle{verts[0], verts[1], verts[2]});
                            vIdx = 0;
                        }
                    } else {
                        vIdx = 0;
                    }
                }
            } else if (line.startsWith(QLatin1String("endloop"), Qt::CaseInsensitive) ||
                       line.startsWith(QLatin1String("endfacet"), Qt::CaseInsensitive)) {
                vIdx = 0;
            }
        }
    } else if (isBinary) {
        const qint64 maxAvail = (fileSize - 84) / 50;
        const quint32 count = static_cast<quint32>(std::min<qint64>(binaryCount, std::max<qint64>(0, maxAvail)));
        file.seek(84);
        tris.reserve(count);

        char rec[50];
        for (quint32 i = 0; i < count; ++i) {
            if (file.read(rec, 50) != 50) break;
            float vals[12];
            std::memcpy(vals, rec, 48);
            if (!isFinitePt(vals[3], vals[4], vals[5]) ||
                !isFinitePt(vals[6], vals[7], vals[8]) ||
                !isFinitePt(vals[9], vals[10], vals[11])) {
                continue;
            }
            tris.push_back(Triangle{
                QVector3D(vals[3], vals[4], vals[5]),
                QVector3D(vals[6], vals[7], vals[8]),
                QVector3D(vals[9], vals[10], vals[11])
            });
        }
    }

    return tris;
}
