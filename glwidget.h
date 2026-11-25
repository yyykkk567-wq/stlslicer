#pragma once

#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLBuffer>
#include <QMatrix4x4>
#include <QColor>
#include <QPoint>
#include <QString>
#include <QVector3D>
#include <vector>

#include "stlreader.h"
#include "slicer.h"

class GLWidget : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT
public:
    enum class ViewPreset {
        Isometric,
        TopXY,
        FrontXZ,
        SideYZ
    };

    explicit GLWidget(QWidget *parent = nullptr);
    ~GLWidget() override;

    // 网格与切片数据设置
    void setTriangles(const std::vector<Triangle>& tris);
    void setSlices(const std::vector<SliceLayer>& slices);
    void setTrianglesWithColors(const std::vector<Triangle>& target,
                                const QColor& targetColor,
                                const std::vector<Triangle>& blade,
                                const QColor& bladeColor);
    void setTargetTriangles(const std::vector<Triangle>& target);
    void setBladeTriangles(const std::vector<Triangle>& blade);
    void setTargetColor(const QColor& c) { m_targetColor = c; update(); }
    void setBladeColor(const QColor& c)  { m_bladeColor  = c; update(); }

    // 图层显隐与逐层预览
    void setShowTarget(bool on)   { m_showTarget   = on; update(); }
    void setShowBlade(bool on)    { m_showBlade    = on; update(); }
    void setShowSlices(bool on)   { m_showSlices   = on; update(); }
    void setShowContours(bool on) { m_showContours = on; update(); }
    void setWireframe(bool on)    { m_wireframe    = on; update(); }
    void setShowGrid(bool on)     { m_showGrid     = on; update(); }
    /// layerIndex < 0 表示全部层；>= 0 表示单层预览
    void setPreviewLayer(int layerIndex);

    // 相机控制与高清截图
    void setViewPreset(ViewPreset preset);
    void resetCamera();
    bool saveScreenshot(const QString& pngPath);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    struct VertexPN {
        float px, py, pz;
        float nx, ny, nz;
    };

    struct MeshGpu {
        QOpenGLBuffer vbo{QOpenGLBuffer::VertexBuffer};
        int  vertexCount = 0;
        bool dirty       = true;
    };

    struct LineGpu {
        QOpenGLBuffer vbo{QOpenGLBuffer::VertexBuffer};
        int vertexCount = 0;
    };

    struct SliceLayerGpu {
        MeshGpu mesh;
        LineGpu outerLines;
        LineGpu holeLines;
    };

    void uploadMesh(MeshGpu& gpu, const std::vector<Triangle>& tris);
    void uploadLineSegments(LineGpu& gpu, const std::vector<float>& xyzVerts);
    void uploadSlicesGpu();
    void uploadGridGpu();
    void drawMeshGpu(MeshGpu& gpu, const QColor& color, float alpha = 1.0f);
    void drawLinesGpu(LineGpu& gpu, const QVector4D& color, float lineWidth);
    void drawAxesAndGrid();
    void updateBoundingBox();
    void releaseSliceGpus();

    // CPU 数据
    std::vector<Triangle>   m_target;
    std::vector<Triangle>   m_blade;
    std::vector<SliceLayer> m_slices;

    QColor m_targetColor = QColor(65, 145, 245);
    QColor m_bladeColor  = QColor(235, 95, 75);

    // GPU 资源（全 VBO 批处理，避免每帧堆分配与数百次 DrawCall）
    QOpenGLShaderProgram*      m_shader = nullptr;
    MeshGpu                    m_targetGpu;
    MeshGpu                    m_bladeGpu;
    std::vector<SliceLayerGpu> m_sliceGpus;
    LineGpu                    m_gridGpu;
    bool m_slicesDirty   = false;
    bool m_gridDirty     = true;
    bool m_glInitialized = false;

    // 视图开关
    bool m_showTarget   = true;
    bool m_showBlade    = true;
    bool m_showSlices   = true;
    bool m_showContours = true;
    bool m_wireframe    = false;
    bool m_showGrid     = true;
    int  m_previewLayer = -1;

    // 相机状态
    float  rotX = 30.0f;
    float  rotY = -35.0f;
    float  zoom = 1.0f;
    float  panX = 0.0f;
    float  panY = 0.0f;
    QPoint lastMousePos;

    // 包围盒
    QVector3D bboxMin{0, 0, 0};
    QVector3D bboxMax{0, 0, 0};
    QVector3D bboxCenter{0, 0, 0};
    float     bboxSize = 10.0f;
};
