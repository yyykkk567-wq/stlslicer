#include "stlreader.h"
#include "mesh_utils.h"
#include "stl_exporter.h"
#include <QDir>
#include <QFileInfo>
#include <QTextStream>

int main(int argc, char* argv[])
{
    QTextStream out(stdout);
    QString targetPath = argc >= 2 ? QString::fromLocal8Bit(argv[1]) : "test_models/generality_suite/01_倾斜双曲马鞍面_9圆孔_模型.stl";
    QString outPath    = argc >= 3 ? QString::fromLocal8Bit(argv[2]) : "slice_output/aligned_blade.stl";

    out << "=== Make Blade (full target copy, PCA aligned) ===" << Qt::endl;
    auto blade = loadStl(targetPath);
    out << "Loaded: " << blade.size() << " triangles" << Qt::endl;
    if (blade.empty()) return 1;

    QVector3D dir = estimateBuildDirection(blade, /*usePCA=*/true);
    QQuaternion q = QQuaternion::rotationTo(dir, QVector3D(0, 0, 1));
    rotateTrianglesInPlace(blade, q);

    double zminT = 0.0, zmaxT = 0.0;
    projRangeZ(blade, zminT, zmaxT);
    translateTrianglesInPlace(blade, QVector3D(0, 0, float(-zminT)));
    QVector2D cT = bboxCenterXY(blade);
    translateTrianglesInPlace(blade, QVector3D(-cT.x(), -cT.y(), 0.0f));
    projRangeZ(blade, zminT, zmaxT);

    out << QString("Aligned Z[%1,%2] XY@origin").arg(zminT, 0, 'f', 3).arg(zmaxT, 0, 'f', 3) << Qt::endl;
    QFileInfo(outPath).dir().mkpath(".");
    bool ok = saveTrianglesToStl(outPath, blade, false, false);
    out << "Blade: " << blade.size() << " triangles, ok=" << ok << Qt::endl;
    out << "Done." << Qt::endl;
    return 0;
}
