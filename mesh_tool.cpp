/**
 * mesh_tool.cpp — Mesh repair & topology analysis CLI
 * Usage: mesh_tool.exe <input.stl> [output.stl]
 */
#include "stlreader.h"
#include "mesh_repair.h"
#include "mesh_utils.h"
#include "stl_exporter.h"
#include <QTextStream>
#include <chrono>

static void printStats(QTextStream& out, const MeshStats& s)
{
    out << "  Triangles:          " << s.totalTris << Qt::endl;
    out << "  Degenerate:         " << s.degenerateTris << Qt::endl;
    out << "  Open edges:         " << s.openEdges << Qt::endl;
    out << "  Non-manifold edges: " << s.nonManifoldEdges << Qt::endl;
    out << "  Inconsistent edges: " << s.inconsistentEdges << Qt::endl;
    out << "  Components:         " << s.connectedComponents << Qt::endl;
    out << "  Closed manifold:    " << (s.isClosed ? "Yes" : "No") << Qt::endl;
    out << "  Area:               " << s.totalArea << " mm^2" << Qt::endl;
    out << "  Signed volume:      " << s.signedVolume << " mm^3" << Qt::endl;
    out << QString("  BBox: X[%1,%2] Y[%3,%4] Z[%5,%6]")
        .arg(s.bboxMin.x(), 0, 'f', 2).arg(s.bboxMax.x(), 0, 'f', 2)
        .arg(s.bboxMin.y(), 0, 'f', 2).arg(s.bboxMax.y(), 0, 'f', 2)
        .arg(s.bboxMin.z(), 0, 'f', 2).arg(s.bboxMax.z(), 0, 'f', 2) << Qt::endl;
}

int main(int argc, char* argv[])
{
    QTextStream out(stdout);

    QString inPath  = argc >= 2 ? QString::fromLocal8Bit(argv[1]) : "test_models/generality_suite/04_法向损坏波纹壳_3圆孔_模型.stl";
    QString outPath = argc >= 3 ? QString::fromLocal8Bit(argv[2]) : "";

    out << "=== Mesh Repair & Topology Analysis Tool ===" << Qt::endl;
    out << "Input: " << inPath << Qt::endl;

    auto t0 = std::chrono::high_resolution_clock::now();
    std::vector<Triangle> tris = loadStl(inPath);
    out << "Loaded: " << tris.size() << " triangles" << Qt::endl;
    if (tris.empty()) { out << "ERROR: failed to load STL" << Qt::endl; return 1; }

    // PCA 主方向报告
    PcaAxes pca = computeMeshPCA(tris);
    out << QString("PCA build direction (minor axis): (%1, %2, %3)  evals=[%4, %5, %6]")
        .arg(pca.minorAxis.x(), 0, 'f', 3).arg(pca.minorAxis.y(), 0, 'f', 3).arg(pca.minorAxis.z(), 0, 'f', 3)
        .arg(pca.eigenvalues[0], 0, 'f', 1).arg(pca.eigenvalues[1], 0, 'f', 1).arg(pca.eigenvalues[2], 0, 'f', 1)
        << Qt::endl;

    out << "\n--- Before Repair ---" << Qt::endl;
    printStats(out, analyzeMesh(tris));

    out << "\n--- Boundary Loop Detection ---" << Qt::endl;
    auto loops = detectBoundaryLoops(tris);
    int closedCount = 0;
    for (const auto& L : loops) if (L.isClosed) ++closedCount;
    out << "  Total loops: " << loops.size() << " (closed: " << closedCount << ")" << Qt::endl;
    int shown = 0;
    for (const auto& L : loops) {
        if (shown >= 8) { out << "  ... (" << (loops.size() - 8) << " more)" << Qt::endl; break; }
        out << QString("  Loop %1 [%2]: %3 verts, center=(%4,%5,%6), R=%7mm, perim=%8mm")
            .arg(shown + 1)
            .arg(L.isClosed ? "closed" : "open")
            .arg(L.vertices.size())
            .arg(L.center.x(), 0, 'f', 1).arg(L.center.y(), 0, 'f', 1).arg(L.center.z(), 0, 'f', 1)
            .arg(L.approxRadius, 0, 'f', 2)
            .arg(L.perimeter, 0, 'f', 2) << Qt::endl;
        ++shown;
    }

    if (!outPath.isEmpty()) {
        out << "\n--- Repairing (Weld + Topology BFS Normal Unification) ---" << Qt::endl;
        int nWeld = weldVertices(tris, 1e-6);
        out << "  Welded duplicate vertices: " << nWeld << Qt::endl;

        int nFlip = unifyNormals(tris, 1e-6);
        out << "  Net flipped triangles:     " << nFlip << Qt::endl;

        out << "\n--- After Repair ---" << Qt::endl;
        printStats(out, analyzeMesh(tris));

        bool ok = saveTrianglesToStlRebased(outPath, tris, false, false, 1e-16, 1e-16, false);
        out << "\n  Exported: " << outPath << " ok=" << ok << Qt::endl;
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    out << "\nDone. (" << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << " ms)" << Qt::endl;
    return 0;
}
