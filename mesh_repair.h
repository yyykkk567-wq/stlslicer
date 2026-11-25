#pragma once

#include "stlreader.h"
#include <QVector3D>
#include <vector>

/// 有序边界环检测结果
struct EdgeLoop {
    std::vector<QVector3D> vertices;  ///< 按边界半边方向有序排列的顶点
    QVector3D center{0, 0, 0};
    double approxRadius = 0.0;
    double perimeter    = 0.0;
    bool   isClosed     = false;
};

/// 基于拓扑边邻接 BFS 的法向统一：
/// - 封闭/近封闭连通分量：相邻面共享边绕序一致，并按有符号体积确保整体法向朝外；
/// - 开放单层曲面分量：相邻面绕序一致，按面积加权法向朝 +Z 对齐。
/// 返回净翻转的三角形数量。
int unifyNormals(std::vector<Triangle>& tris, double weldTolerance = 1e-6);

/// 基于空间哈希合并重复顶点（原地修改），返回被合并的冗余顶点计数。
int weldVertices(std::vector<Triangle>& tris, double tolerance = 1e-6);

/// 检测开放边并按有向半边追踪为有序边界环。
std::vector<EdgeLoop> detectBoundaryLoops(const std::vector<Triangle>& tris,
                                          double weldTolerance = 1e-6);

/// 网格质量与拓扑统计信息
struct MeshStats {
    int    totalTris           = 0;
    int    degenerateTris      = 0;  // 零面积三角形
    int    openEdges           = 0;  // 仅属于 1 个面的边界边
    int    nonManifoldEdges    = 0;  // 属于 >2 个面的非流形边
    int    inconsistentEdges   = 0;  // 相邻两面法向绕序冲突的流形边
    int    connectedComponents = 0;  // 拓扑连通分量数
    int    flippedNormals      = 0;  // 兼容旧字段：同 inconsistentEdges
    double totalArea           = 0.0;
    double signedVolume        = 0.0;
    bool   isClosed            = false;
    QVector3D bboxMin{0, 0, 0};
    QVector3D bboxMax{0, 0, 0};
};

MeshStats analyzeMesh(const std::vector<Triangle>& tris, double weldTolerance = 1e-6);
