#pragma once

#include "stlreader.h"
#include <QVector2D>
#include <QVector3D>
#include <QQuaternion>
#include <vector>

struct PcaAxes {
    QVector3D majorAxis{1, 0, 0};   // 最大方差方向
    QVector3D midAxis{0, 1, 0};     // 次大方差方向
    QVector3D minorAxis{0, 0, 1};   // 最小方差方向（薄壳/曲面板厚度主方向）
    QVector3D centroid{0, 0, 0};
    double eigenvalues[3] = {0.0, 0.0, 0.0};
};

// 基础几何量
QVector3D triNormalRaw(const Triangle& t);
QVector3D triUnitNormal(const Triangle& t);
double    triArea(const Triangle& t);

// 包围盒与投影范围
void      computeBBox(const std::vector<Triangle>& tris, QVector3D& bmin, QVector3D& bmax);
void      computeProjRange(const std::vector<Triangle>& tris, const QVector3D& dirUnit, double& smin, double& smax);
void      projRangeZ(const std::vector<Triangle>& tris, double& zmin, double& zmax);
QVector2D bboxCenterXY(const std::vector<Triangle>& tris);

// 刚体变换
void translateTrianglesInPlace(std::vector<Triangle>& tris, const QVector3D& offset);
void rotateTrianglesInPlace(std::vector<Triangle>& tris, const QQuaternion& q);

// 方向估计：面积加权法向 vs PCA 最小厚度主轴
QVector3D areaWeightedNormal(const std::vector<Triangle>& tris);
PcaAxes   computeMeshPCA(const std::vector<Triangle>& tris);
QVector3D estimateBuildDirection(const std::vector<Triangle>& tris, bool usePCA = true);

// 对齐（旋平 + Z 底对齐 + 可选 XY 中心对齐）
void fullFlattenAlign(std::vector<Triangle>& tgt,
                      std::vector<Triangle>& blade,
                      bool alignXY = true,
                      bool usePCA = true);

// 仅平移对齐（不旋转，保持原生 Z 轴）
void alignZBottomOnly(std::vector<Triangle>& tgt,
                      std::vector<Triangle>& blade,
                      bool alignXY = false);
