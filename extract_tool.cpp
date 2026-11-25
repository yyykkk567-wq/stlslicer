/**
 * extract_tool.cpp — Auto-generate smooth hole-inpainted conformal blade STL from target model
 * Usage: extract_tool.exe <target.stl> <output_blade.stl> [res=64] [noflatten] [nopca]
 */
#include "stlreader.h"
#include "mesh_utils.h"
#include "slicer.h"
#include "stl_exporter.h"
#include <QDir>
#include <QFileInfo>
#include <QTextStream>
#include <chrono>

int main(int argc, char* argv[])
{
    QTextStream out(stdout);
    QString targetPath = "test_models/generality_suite/01_倾斜双曲马鞍面_9圆孔_模型.stl";
    QString outPath    = "slice_output/auto_conformal_blade.stl";
    int    gridRes     = 64;
    bool   noFlatten   = false;
    bool   usePCA      = true;

    int posArg = 0;
    for (int i = 1; i < argc; ++i) {
        QString a = QString::fromLocal8Bit(argv[i]);
        if (a == "noflatten" || a == "--no-flatten") noFlatten = true;
        else if (a == "nopca" || a == "--no-pca") usePCA = false;
        else if (a.startsWith("res=")) gridRes = a.mid(4).toInt();
        else {
            ++posArg;
            if (posArg == 1) targetPath = a;
            else if (posArg == 2) outPath = a;
            else if (posArg == 3) gridRes = a.toInt();
        }
    }

    out << "=== Auto Conforming Blade Generator (Biharmonic Inpainting) ===" << Qt::endl;
    out << "Target: " << targetPath << Qt::endl;
    auto tris = loadStl(targetPath);
    out << "Loaded: " << tris.size() << " triangles" << Qt::endl;
    if (tris.empty()) { out << "ERROR" << Qt::endl; return 1; }

    if (!noFlatten) {
        const QVector3D dir = estimateBuildDirection(tris, usePCA).normalized();
        rotateTrianglesInPlace(tris, QQuaternion::rotationTo(dir, QVector3D(0, 0, 1)));
    }
    double zmin = 0.0, zmax = 0.0;
    projRangeZ(tris, zmin, zmax);
    translateTrianglesInPlace(tris, QVector3D(0, 0, float(-zmin)));

    const auto t0 = std::chrono::high_resolution_clock::now();
    AutoBladeResult ab = generateAutoConformingBlade(tris, gridRes, 0.25);
    const auto t1 = std::chrono::high_resolution_clock::now();
    if (!ab.success) { out << "ERROR: failed to generate conformal blade" << Qt::endl; return 1; }

    QFileInfo(outPath).dir().mkpath(".");
    const bool ok = saveTrianglesToStlWithShift(outPath, ab.bladeTriangles, QVector3D(0, 0, 0), false, true);
    out << QString("Generated in %1 ms: grid %2x%3 (%4 tris), inpainted %5 cells")
               .arg(std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count())
               .arg(ab.gridNx).arg(ab.gridNy).arg(ab.bladeTriangles.size()).arg(ab.inpaintedCells) << Qt::endl;
    out << QString("Estimated thickness: median=%1 mm, max(95%%)=%2 mm, blade zSpan=%3 mm")
               .arg(ab.estimatedMedianThickness, 0, 'f', 2)
               .arg(ab.estimatedMaxThickness, 0, 'f', 2)
               .arg(ab.surfaceZSpan, 0, 'f', 2) << Qt::endl;
    out << "Exported: " << outPath << " ok=" << ok << Qt::endl;
    return ok ? 0 : 1;
}
