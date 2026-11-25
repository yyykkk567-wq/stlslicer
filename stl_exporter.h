#pragma once
#include <vector>
#include <cstddef>
#include <QString>
#include <QVector3D>
#include "stlreader.h"  // Triangle { QVector3D v0,v1,v2; }

// 兼容简化版（保持你原来的调用习惯）
bool saveTrianglesToStl(const QString& filePath,
                        const std::vector<Triangle>& tris,
                        bool doubleSided = true,
                        bool disableFilter = false,
                        double minArea2Scale = 1e-16,
                        double minArea2Abs   = 1e-16,
                        std::size_t* removedCountOut = nullptr);

bool saveTrianglesToAsciiStl(const QString& filePath,
                             const std::vector<Triangle>& tris,
                             bool doubleSided = true,
                             bool disableFilter = false,
                             double minArea2Scale = 1e-16,
                             double minArea2Abs   = 1e-16,
                             std::size_t* removedCountOut = nullptr);

// 高级版：支持导出前重定位（将几何平移到近原点）
// - rebaseToOrigin: true 则以 bbox 中心为轴对平移写出（强烈建议用于窄条带）
// - outAppliedShift: 返回应用的平移矢量（世界→导出坐标 = 点 - shift）
// 其他参数同上
bool saveTrianglesToStlRebased(const QString& filePath,
                               const std::vector<Triangle>& tris,
                               bool doubleSided = true,
                               bool disableFilter = false,
                               double minArea2Scale = 1e-16,
                               double minArea2Abs   = 1e-16,
                               bool rebaseToOrigin  = true,
                               QVector3D* outAppliedShift = nullptr,
                               std::size_t* removedCountOut = nullptr);

bool saveTrianglesToAsciiStlRebased(const QString& filePath,
                                    const std::vector<Triangle>& tris,
                                    bool doubleSided = true,
                                    bool disableFilter = false,
                                    double minArea2Scale = 1e-16,
                                    double minArea2Abs   = 1e-16,
                                    bool rebaseToOrigin  = true,
                                    QVector3D* outAppliedShift = nullptr,
                                    std::size_t* removedCountOut = nullptr);

// 使用统一的全局偏移导出（批量导出多层时防止每层各自 rebase 导致层间错位）
bool saveTrianglesToStlWithShift(const QString& filePath,
                                 const std::vector<Triangle>& tris,
                                 const QVector3D& shift,
                                 bool doubleSided = false,
                                 bool disableFilter = true,
                                 double minArea2Scale = 1e-16,
                                 double minArea2Abs   = 1e-16,
                                 std::size_t* removedCountOut = nullptr);

// 快速自检二进制 STL 长度（84 + 50*n）
QString quickStlBinarySanity(const QString& filePath);
