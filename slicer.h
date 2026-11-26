#pragma once

#include <vector>
#include <functional>
#include <QVector3D>
#include <QString>
#include "stlreader.h"
#include "mesh_utils.h"

/// 切片层提取出的闭合轮廓（外环 / 孔内环）
struct SliceContour {
    std::vector<QVector3D> points;     // 有序 3D 轮廓顶点（曲面空间坐标）
    QVector3D centroid{0, 0, 0};
    double    signedArea  = 0.0;       // 投影至切片法向平面的有符号面积 (mm^2)
    double    perimeter   = 0.0;       // 3D 周长 (mm)
    double    eqDiameter  = 0.0;       // 等效直径 2*sqrt(|A|/pi) (mm)
    int       depth       = 0;         // 嵌套深度（偶数=外环，奇数=孔）
    bool      isHole      = false;
    bool      isClosed    = false;
};

struct SliceLayer {
    double z = 0.0;                      // 层采样深度（半层中面位置）
    std::vector<Triangle>     triangles; // 该曲面层裁剪得到的三角网格
    std::vector<SliceContour> contours;  // 该曲面层提取出的外环与孔轮廓

    int outerCount() const {
        int c = 0;
        for (const auto& k : contours) if (!k.isHole) ++c;
        return c;
    }
    int holeCount() const {
        int c = 0;
        for (const auto& k : contours) if (k.isHole) ++c;
        return c;
    }
};

/// 切片运行参数配置（取代早期硬编码的 kFastMode）
struct SliceOptions {
    bool   fastMode        = false;  // true=质心快速判定；false=距离场自适应四等分细分
    int    maxSubdivDepth  = 4;      // 自适应细分最大深度（1..9，默认 4 兼顾精度与速度）
    bool   extractContours = true;   // 是否提取每层外环与孔轮廓
    double surfaceEps      = 1e-3;   // 贴表面判定余量 (mm)
    double sliverAreaMin   = 1e-12;  // 退化三角形最小面积 (mm^2)
    double sliverAspectMax = 1e9;    // 长宽比阈值（默认放开，避免共形栅格化产生假孔）
    int    numThreads      = 0;      // 并行工作线程数（0=自动按硬件核心数调度；>0=指定线程数）
};

/// 进度与取消回调
struct SliceProgress {
    std::function<void(int current, int total, const char* stage)> report;
    std::function<bool()> isCancelled;
};

/// 自动共形基准刀片生成参数与结果
struct AutoBladeResult {
    std::vector<Triangle> bladeTriangles;   // 生成的连续无孔零厚度共形曲面刀片
    double estimatedMedianThickness = 0.0;  // 估计的壳体中位壁厚 (mm)
    double estimatedMaxThickness    = 0.0;  // 估计的壳体最大壁厚（95分位，适配变壁厚件）
    double surfaceZSpan             = 0.0;  // 生成共形刀片的曲面 Z 跨度 (mm)
    int    gridNx                   = 0;
    int    gridNy                   = 0;
    int    inpaintedCells           = 0;    // 通过双调和曲面补洞自动填补的孔洞格点数
    bool   success                  = false;
};

/// 创新模块 C：单模型全自动共形基准刀片生成
/// 基于目标模型的上下包络高度场光栅化 + 调和/双调和（Δ²Z=0）保曲率补洞 + 厚度自动估计。
/// 要求目标模型已沿切片主方向对齐至 +Z 轴。
AutoBladeResult generateAutoConformingBlade(
    const std::vector<Triangle>& alignedTargetModel,
    int gridResolution = 64,
    double normalMinZ  = 0.25
);

// 提取“上表面”三角形（用于构建曲面刀片）
std::vector<Triangle> extractTopSurfaceTriangles(
    const std::vector<Triangle>& targetModel,
    const QVector3D& upDirUnit,
    double normalAngleDeg,
    double topBandHeight
);

// 从单个曲面切片层的三角网格中提取闭合轮廓并区分外环与孔
std::vector<SliceContour> extractLayerContours(
    const std::vector<Triangle>& layerTris,
    const QVector3D& sliceDirUnit,
    double weldTol = 1e-4
);

// 将所有切片层的轮廓统计与轮廓点导出为 CSV（供下游路径规划与孔边界补偿使用）
bool exportLayerContoursCsv(
    const QString& summaryCsvPath,
    const QString& pointsCsvPath,
    const std::vector<SliceLayer>& layers
);

// 沿 Z 方向切片
std::vector<SliceLayer> sliceToolSurfaceAgainstTargetAlongZ(
    const std::vector<Triangle>& toolSurface,
    const std::vector<Triangle>& targetModel,
    double layerHeight,
    double tolerance,
    int refineIters = 3,
    const SliceProgress* progress = nullptr,
    const SliceOptions& options = SliceOptions{}
);

// 薄板/曲面跟随模式：沿任意单位方向切片（总位移 = thickness）
std::vector<SliceLayer> sliceThinPlateAlongDirection(
    const std::vector<Triangle>& toolSurface,
    const std::vector<Triangle>& targetModel,
    const QVector3D& directionUnit,
    double layerStep,
    double thickness,
    double tolerance,
    const SliceProgress* progress = nullptr,
    const SliceOptions& options = SliceOptions{}
);
