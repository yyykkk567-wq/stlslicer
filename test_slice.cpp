/**
 * test_slice.cpp — CLI slicing test & benchmark
 * Usage: test_slice.exe <target.stl> <blade.stl> [layerStep] [thickness] [tolerance]
 *                       [fast|accurate] [depth=N] [pca|nopca|noflatten] [fulltarget]
 *                       [export] [contours] [topBand=X] [angle=X]
 */

#include "stlreader.h"
#include "mesh_utils.h"
#include "slicer.h"
#include "stl_exporter.h"

#include <QTextStream>
#include <QDir>
#include <chrono>
#include <climits>

int main(int argc, char* argv[])
{
    QString targetPath = "test_models/generality_suite/01_倾斜双曲马鞍面_9圆孔_模型.stl";
    QString bladePath  = "test_models/generality_suite/01_倾斜双曲马鞍面_9圆孔_刀具.stl";
    QString outDir     = "slice_output";
    double layerStep     = 0.3;
    double thickness     = 1.8;
    double tolerance     = 0.3;
    bool   exportStl     = false;
    bool   exportCsv     = false;
    bool   noFlatten     = false;
    bool   usePCA        = true;
    double manualTopBand = -1.0;
    double normalAngle   = 25.0;
    bool   fullTarget    = true;

    SliceOptions opts;
    opts.fastMode        = false; // 默认启用距离场自适应细分
    opts.maxSubdivDepth  = 6;
    opts.extractContours = true;

    int posArg = 0;
    for (int i = 1; i < argc; ++i) {
        QString a = QString::fromLocal8Bit(argv[i]);
        if (a == "export") exportStl = true;
        else if (a == "contours" || a == "--contours") exportCsv = true;
        else if (a == "fast" || a == "--fast") opts.fastMode = true;
        else if (a == "accurate" || a == "--accurate") opts.fastMode = false;
        else if (a == "nocontours" || a == "--no-contours") opts.extractContours = false;
        else if (a == "noflatten" || a == "--no-flatten") noFlatten = true;
        else if (a == "pca" || a == "--pca") { usePCA = true; noFlatten = false; }
        else if (a == "nopca" || a == "--no-pca") { usePCA = false; noFlatten = false; }
        else if (a == "fulltarget" || a == "--full-target") fullTarget = true;
        else if (a == "topsurface" || a == "--top-surface") fullTarget = false;
        else if (a.startsWith("depth=")) opts.maxSubdivDepth = a.mid(6).toInt();
        else if (a.startsWith("topBand=")) manualTopBand = a.mid(8).toDouble();
        else if (a.startsWith("angle=")) normalAngle = a.mid(6).toDouble();
        else if (a.startsWith("out=")) outDir = a.mid(4);
        else {
            ++posArg;
            if (posArg == 1) targetPath = a;
            else if (posArg == 2) bladePath = a;
            else if (posArg == 3) layerStep = a.toDouble();
            else if (posArg == 4) thickness = a.toDouble();
            else if (posArg == 5) tolerance = a.toDouble();
        }
    }

    QTextStream out(stdout);
    out << "========================================\n";
    out << "  STL Slicer - CLI Test\n";
    out << "========================================\n";
    out << "  Align mode: " << (noFlatten ? "NO-FLATTEN (native Z)" : (usePCA ? "AUTO-FLATTEN (PCA)" : "AUTO-FLATTEN (AreaNormal)")) << "\n";
    out << "  Slice mode: " << (opts.fastMode ? "FAST (centroid)" : QString("ADAPTIVE (depth=%1)").arg(opts.maxSubdivDepth)) << "\n\n";

    out << "[1] Loading models...\n";
    std::vector<Triangle> target = loadStl(targetPath);
    const bool autoBlade = (bladePath.compare("auto", Qt::CaseInsensitive) == 0);
    std::vector<Triangle> blade;
    if (!autoBlade) blade = loadStl(bladePath);
    out << "  Target: " << target.size() << " triangles\n";
    out << "  Blade:  " << (autoBlade ? QString("AUTO-GENERATE (Biharmonic Inpainting)") : QString("%1 triangles").arg(blade.size())) << "\n";
    if (target.empty() || (!autoBlade && blade.empty())) {
        out << "ERROR: failed to load models!\n";
        return 1;
    }

    out << "\n[2] Aligning...\n";
    if (!noFlatten) {
        QVector3D estDir = estimateBuildDirection(target, usePCA);
        out << QString("  Estimated build dir: (%1, %2, %3)\n")
            .arg(estDir.x(), 0, 'f', 3).arg(estDir.y(), 0, 'f', 3).arg(estDir.z(), 0, 'f', 3);
        if (autoBlade) {
            QQuaternion q = QQuaternion::rotationTo(estDir.normalized(), QVector3D(0, 0, 1));
            rotateTrianglesInPlace(target, q);
            double zminT = 0.0, zmaxT = 0.0;
            projRangeZ(target, zminT, zmaxT);
            translateTrianglesInPlace(target, QVector3D(0, 0, float(-zminT)));
        } else {
            fullFlattenAlign(target, blade, /*alignXY=*/true, /*usePCA=*/usePCA);
        }
    } else {
        if (autoBlade) {
            double zminT = 0.0, zmaxT = 0.0;
            projRangeZ(target, zminT, zmaxT);
            translateTrianglesInPlace(target, QVector3D(0, 0, float(-zminT)));
        } else {
            alignZBottomOnly(target, blade, /*alignXY=*/false);
        }
    }

    if (autoBlade) {
        auto tb0 = std::chrono::high_resolution_clock::now();
        AutoBladeResult ab = generateAutoConformingBlade(target, 64, 0.25);
        auto tb1 = std::chrono::high_resolution_clock::now();
        if (!ab.success) {
            out << "ERROR: auto blade generation failed!\n";
            return 1;
        }
        blade = std::move(ab.bladeTriangles);
        if (posArg < 4) thickness = ab.estimatedMaxThickness;
        out << QString("  Auto-blade generated in %1 ms: %2x%3 (%4 tris), inpainted=%5 cells, estThick(med=%6, max=%7 mm), zSpan=%8 mm\n")
            .arg(std::chrono::duration_cast<std::chrono::milliseconds>(tb1 - tb0).count())
            .arg(ab.gridNx).arg(ab.gridNy).arg(blade.size())
            .arg(ab.inpaintedCells)
            .arg(ab.estimatedMedianThickness, 0, 'f', 2)
            .arg(ab.estimatedMaxThickness, 0, 'f', 2)
            .arg(ab.surfaceZSpan, 0, 'f', 2);
    }

    {
        double ztMin, ztMax, zbMin, zbMax;
        projRangeZ(target, ztMin, ztMax);
        projRangeZ(blade, zbMin, zbMax);
        out << QString("  After:  target Z[%1,%2] blade Z[%3,%4]\n")
            .arg(ztMin, 0, 'f', 3).arg(ztMax, 0, 'f', 3).arg(zbMin, 0, 'f', 3).arg(zbMax, 0, 'f', 3);
    }

    out << "\n[3] " << (fullTarget ? "Using full target model" : "Extracting top surface") << "...\n";
    const QVector3D dir(0, 0, 1);
    std::vector<Triangle> tTarget;
    if (fullTarget) {
        tTarget = target;
        out << "  Full target: " << tTarget.size() << " triangles\n";
    } else {
        double ztMin2, ztMax2;
        projRangeZ(target, ztMin2, ztMax2);
        double topBand = (manualTopBand > 0) ? manualTopBand : std::max(0.5, (ztMax2 - ztMin2) * 0.05);
        tTarget = extractTopSurfaceTriangles(target, dir, normalAngle, topBand);
        out << "  Top surface: " << tTarget.size() << " triangles\n";
        if (tTarget.empty()) {
            out << "  Fallback to full target\n";
            tTarget = target;
        }
    }

    out << QString("\n[4] Slicing (step=%1 thick=%2 tol=%3)...\n")
        .arg(layerStep).arg(thickness).arg(tolerance);

    auto t1 = std::chrono::high_resolution_clock::now();
    std::vector<SliceLayer> layers = sliceThinPlateAlongDirection(
        blade, tTarget, dir, layerStep, thickness, tolerance, nullptr, opts);
    auto t2 = std::chrono::high_resolution_clock::now();

    out << "\n========================================\n";
    out << "  Results\n";
    out << "========================================\n";
    out << "  Slice time:   " << std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count() << " ms\n";
    out << "  Total layers: " << layers.size() << "\n";

    int nonEmpty = 0;
    long long totalTris = 0;
    double totalArea = 0.0;
    int minTris = INT_MAX, maxTris = 0;
    for (const auto& L : layers) {
        int n = static_cast<int>(L.triangles.size());
        if (n > 0) {
            ++nonEmpty;
            totalTris += n;
            minTris = std::min(minTris, n);
            maxTris = std::max(maxTris, n);
            for (const auto& t : L.triangles) totalArea += triArea(t);
        }
    }
    out << "  Non-empty:    " << nonEmpty << "\n";
    if (nonEmpty > 0) {
        out << "  Tris/layer:   " << minTris << " ~ " << maxTris << "\n";
        out << "  Total tris:   " << totalTris << "\n";
        out << "  Total area:   " << totalArea << " mm^2\n";
    }

    out << "\n  Per-layer:\n";
    for (size_t i = 0; i < layers.size(); ++i) {
        const auto& L = layers[i];
        double a = 0.0;
        for (const auto& t : L.triangles) a += triArea(t);
        double zMinL = 0.0, zMaxL = 0.0;
        if (!L.triangles.empty()) projRangeZ(L.triangles, zMinL, zMaxL);
        out << QString("  L%1 z=%2 tris=%3 area=%4 zSpan=%5 outer=%6 holes=%7\n")
            .arg(i, 3)
            .arg(L.z, 7, 'f', 3)
            .arg(L.triangles.size(), 6)
            .arg(a, 9, 'f', 2)
            .arg(L.triangles.empty() ? 0.0 : (zMaxL - zMinL), 6, 'f', 2)
            .arg(L.outerCount(), 3)
            .arg(L.holeCount(), 4);
    }

    if ((exportStl || exportCsv) && nonEmpty > 0) {
        QDir().mkpath(outDir);

        if (exportStl) {
            out << "\n[5] Exporting layers (unified global coordinate frame, no per-layer drift)...\n";
            const QVector3D zeroShift(0, 0, 0);
            for (size_t i = 0; i < layers.size(); ++i) {
                if (!layers[i].triangles.empty()) {
                    QString p = QString("%1/layer_%2.stl").arg(outDir).arg(i, 4, 10, QChar('0'));
                    saveTrianglesToStlWithShift(p, layers[i].triangles, zeroShift, false, true);
                    out << "  " << p << " (" << layers[i].triangles.size() << " tris)\n";
                }
            }
        }
        if (exportCsv) {
            QString sumCsv = outDir + "/slice_contours_summary.csv";
            QString ptsCsv = outDir + "/slice_contours_points.csv";
            if (exportLayerContoursCsv(sumCsv, ptsCsv, layers)) {
                out << "\n[6] Contours CSV exported:\n  " << sumCsv << "\n  " << ptsCsv << "\n";
            }
        }
    }

    out << "\nDone.\n";
    return 0;
}
