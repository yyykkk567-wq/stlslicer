#include "glwidget.h"
#include "mesh_utils.h"

#include <QImage>
#include <QMouseEvent>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

static const char* kVertShaderSrc = R"(
#version 120
attribute vec3 aPos;
attribute vec3 aNormal;
uniform mat4 uMvp;
uniform mat4 uModelView;
uniform mat3 uNormalMat;
varying vec3 vNormal;
varying vec3 vViewPos;
void main() {
    vec4 mvPos = uModelView * vec4(aPos, 1.0);
    vViewPos = mvPos.xyz;
    vNormal  = normalize(uNormalMat * aNormal);
    gl_Position = uMvp * vec4(aPos, 1.0);
}
)";

static const char* kFragShaderSrc = R"(
#version 120
varying vec3 vNormal;
varying vec3 vViewPos;
uniform vec4 uColor;
uniform int  uUseLighting;
void main() {
    if (uUseLighting == 0) {
        gl_FragColor = uColor;
        return;
    }
    vec3 N = normalize(vNormal);
    vec3 V = normalize(-vViewPos);
    if (dot(N, V) < 0.0) N = -N;

    vec3 L1 = normalize(vec3(0.45, 0.70, 0.80));
    vec3 L2 = normalize(vec3(-0.60, -0.30, 0.50));

    float diff1 = max(dot(N, L1), 0.0);
    float diff2 = max(dot(N, L2), 0.0);

    vec3 H1 = normalize(L1 + V);
    float spec = pow(max(dot(N, H1), 0.0), 36.0) * 0.24;

    float ambient = 0.28;
    vec3 lit = uColor.rgb * (ambient + 0.60 * diff1 + 0.24 * diff2) + vec3(spec);
    gl_FragColor = vec4(clamp(lit, 0.0, 1.0), uColor.a);
}
)";

GLWidget::GLWidget(QWidget *parent)
    : QOpenGLWidget(parent)
{
    setFocusPolicy(Qt::StrongFocus);
}

GLWidget::~GLWidget()
{
    if (m_glInitialized) {
        makeCurrent();
        if (m_targetGpu.vbo.isCreated()) m_targetGpu.vbo.destroy();
        if (m_bladeGpu.vbo.isCreated())  m_bladeGpu.vbo.destroy();
        if (m_gridGpu.vbo.isCreated())   m_gridGpu.vbo.destroy();
        releaseSliceGpus();
        delete m_shader;
        m_shader = nullptr;
        doneCurrent();
    }
}

void GLWidget::releaseSliceGpus()
{
    for (auto& g : m_sliceGpus) {
        if (g.mesh.vbo.isCreated())       g.mesh.vbo.destroy();
        if (g.outerLines.vbo.isCreated()) g.outerLines.vbo.destroy();
        if (g.holeLines.vbo.isCreated())  g.holeLines.vbo.destroy();
    }
    m_sliceGpus.clear();
}

void GLWidget::setTriangles(const std::vector<Triangle>& tris)
{
    m_target = tris;
    m_blade.clear();
    m_targetGpu.dirty = true;
    m_bladeGpu.dirty = true;
    updateBoundingBox();
    update();
}

void GLWidget::setSlices(const std::vector<SliceLayer>& slices)
{
    m_slices = slices;
    m_slicesDirty = true;
    if (m_previewLayer >= static_cast<int>(m_slices.size())) {
        m_previewLayer = -1;
    }
    update();
}

void GLWidget::setTrianglesWithColors(const std::vector<Triangle>& target,
                                      const QColor& targetColor,
                                      const std::vector<Triangle>& blade,
                                      const QColor& bladeColor)
{
    m_target = target;
    m_blade  = blade;
    m_targetColor = targetColor;
    m_bladeColor  = bladeColor;
    m_targetGpu.dirty = true;
    m_bladeGpu.dirty  = true;
    updateBoundingBox();
    update();
}

void GLWidget::setTargetTriangles(const std::vector<Triangle>& target)
{
    m_target = target;
    m_targetGpu.dirty = true;
    updateBoundingBox();
    update();
}

void GLWidget::setBladeTriangles(const std::vector<Triangle>& blade)
{
    m_blade = blade;
    m_bladeGpu.dirty = true;
    updateBoundingBox();
    update();
}

void GLWidget::setPreviewLayer(int layerIndex)
{
    m_previewLayer = layerIndex;
    update();
}

void GLWidget::setViewPreset(ViewPreset preset)
{
    panX = 0.0f;
    panY = 0.0f;
    zoom = 1.0f;
    switch (preset) {
        case ViewPreset::Isometric: rotX = 30.0f;  rotY = -35.0f; break;
        case ViewPreset::TopXY:     rotX = 0.0f;   rotY = 0.0f;   break;
        case ViewPreset::FrontXZ:   rotX = -90.0f; rotY = 0.0f;   break;
        case ViewPreset::SideYZ:    rotX = -90.0f; rotY = -90.0f; break;
    }
    update();
}

void GLWidget::resetCamera()
{
    setViewPreset(ViewPreset::Isometric);
}

bool GLWidget::saveScreenshot(const QString& pngPath)
{
    const QImage img = grabFramebuffer();
    if (img.isNull()) return false;
    return img.save(pngPath, "PNG");
}

void GLWidget::updateBoundingBox()
{
    const bool hasTarget = !m_target.empty();
    const bool hasBlade  = !m_blade.empty();
    if (!hasTarget && !hasBlade) {
        bboxMin = bboxMax = bboxCenter = QVector3D(0, 0, 0);
        bboxSize = 10.0f;
        m_gridDirty = true;
        return;
    }

    QVector3D mn(1e30f, 1e30f, 1e30f), mx(-1e30f, -1e30f, -1e30f);
    auto accum = [&](const std::vector<Triangle>& tris) {
        if (tris.empty()) return;
        QVector3D a, b;
        computeBBox(tris, a, b);
        mn.setX(std::min(mn.x(), a.x())); mn.setY(std::min(mn.y(), a.y())); mn.setZ(std::min(mn.z(), a.z()));
        mx.setX(std::max(mx.x(), b.x())); mx.setY(std::max(mx.y(), b.y())); mx.setZ(std::max(mx.z(), b.z()));
    };
    accum(m_target);
    accum(m_blade);

    bboxMin = mn;
    bboxMax = mx;
    bboxCenter = 0.5f * (bboxMin + bboxMax);
    bboxSize = std::max({bboxMax.x() - bboxMin.x(), bboxMax.y() - bboxMin.y(), bboxMax.z() - bboxMin.z()});
    if (!std::isfinite(bboxSize) || bboxSize < 1e-3f) bboxSize = 10.0f;
    m_gridDirty = true;
}

void GLWidget::initializeGL()
{
    initializeOpenGLFunctions();
    m_glInitialized = true;

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glClearColor(0.13f, 0.145f, 0.165f, 1.0f);

    m_shader = new QOpenGLShaderProgram(this);
    m_shader->addShaderFromSourceCode(QOpenGLShader::Vertex, kVertShaderSrc);
    m_shader->addShaderFromSourceCode(QOpenGLShader::Fragment, kFragShaderSrc);
    m_shader->bindAttributeLocation("aPos", 0);
    m_shader->bindAttributeLocation("aNormal", 1);
    m_shader->link();
}

void GLWidget::resizeGL(int w, int h)
{
    glViewport(0, 0, w, h > 0 ? h : 1);
}

void GLWidget::uploadMesh(MeshGpu& gpu, const std::vector<Triangle>& tris)
{
    if (!gpu.dirty) return;
    gpu.dirty = false;

    if (tris.empty()) {
        gpu.vertexCount = 0;
        return;
    }

    std::vector<VertexPN> verts;
    verts.reserve(tris.size() * 3);
    for (const auto& t : tris) {
        QVector3D n = triUnitNormal(t);
        if (n.lengthSquared() < 1e-12f) n = QVector3D(0, 0, 1);
        verts.push_back(VertexPN{ t.v0.x(), t.v0.y(), t.v0.z(), n.x(), n.y(), n.z() });
        verts.push_back(VertexPN{ t.v1.x(), t.v1.y(), t.v1.z(), n.x(), n.y(), n.z() });
        verts.push_back(VertexPN{ t.v2.x(), t.v2.y(), t.v2.z(), n.x(), n.y(), n.z() });
    }

    if (!gpu.vbo.isCreated()) gpu.vbo.create();
    gpu.vbo.bind();
    gpu.vbo.allocate(verts.data(), static_cast<int>(verts.size() * sizeof(VertexPN)));
    gpu.vbo.release();
    gpu.vertexCount = static_cast<int>(verts.size());
}

void GLWidget::uploadLineSegments(LineGpu& gpu, const std::vector<float>& xyzVerts)
{
    if (xyzVerts.empty()) {
        gpu.vertexCount = 0;
        return;
    }
    if (!gpu.vbo.isCreated()) gpu.vbo.create();
    gpu.vbo.bind();
    gpu.vbo.allocate(xyzVerts.data(), static_cast<int>(xyzVerts.size() * sizeof(float)));
    gpu.vbo.release();
    gpu.vertexCount = static_cast<int>(xyzVerts.size() / 3);
}

void GLWidget::uploadSlicesGpu()
{
    if (!m_slicesDirty) return;
    m_slicesDirty = false;

    releaseSliceGpus();
    m_sliceGpus.resize(m_slices.size());

    for (size_t i = 0; i < m_slices.size(); ++i) {
        auto& gpu = m_sliceGpus[i];
        gpu.mesh.dirty = true;
        uploadMesh(gpu.mesh, m_slices[i].triangles);

        // 将整层所有外环与孔轮廓各自分别合批打包为 GL_LINES VBO，渲染仅需 2 次 DrawCall
        std::vector<float> outerBuf;
        std::vector<float> holeBuf;
        for (const auto& c : m_slices[i].contours) {
            const size_t m = c.points.size();
            if (m < 2) continue;
            auto& dst = c.isHole ? holeBuf : outerBuf;
            const size_t segCount = c.isClosed ? m : (m - 1);
            dst.reserve(dst.size() + segCount * 6);
            for (size_t k = 0; k < segCount; ++k) {
                const QVector3D& a = c.points[k];
                const QVector3D& b = c.points[(k + 1) % m];
                dst.push_back(a.x()); dst.push_back(a.y()); dst.push_back(a.z());
                dst.push_back(b.x()); dst.push_back(b.y()); dst.push_back(b.z());
            }
        }
        uploadLineSegments(gpu.outerLines, outerBuf);
        uploadLineSegments(gpu.holeLines, holeBuf);
    }
}

void GLWidget::uploadGridGpu()
{
    if (!m_gridDirty) return;
    m_gridDirty = false;

    const float half = std::max(bboxSize * 0.72f, 5.0f);
    const float z0 = bboxMin.z();
    const int lines = 12;
    const float step = (2.0f * half) / float(lines);
    std::vector<float> gridPts;
    gridPts.reserve((lines + 1) * 4 * 3);
    for (int i = 0; i <= lines; ++i) {
        const float off = -half + i * step;
        gridPts.push_back(bboxCenter.x() - half); gridPts.push_back(bboxCenter.y() + off); gridPts.push_back(z0);
        gridPts.push_back(bboxCenter.x() + half); gridPts.push_back(bboxCenter.y() + off); gridPts.push_back(z0);
        gridPts.push_back(bboxCenter.x() + off);  gridPts.push_back(bboxCenter.y() - half); gridPts.push_back(z0);
        gridPts.push_back(bboxCenter.x() + off);  gridPts.push_back(bboxCenter.y() + half); gridPts.push_back(z0);
    }
    uploadLineSegments(m_gridGpu, gridPts);
}

void GLWidget::drawMeshGpu(MeshGpu& gpu, const QColor& color, float alpha)
{
    if (gpu.vertexCount <= 0 || !gpu.vbo.isCreated()) return;

    m_shader->setUniformValue("uColor", QVector4D(color.redF(), color.greenF(), color.blueF(), alpha));
    m_shader->setUniformValue("uUseLighting", 1);

    gpu.vbo.bind();
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(VertexPN), reinterpret_cast<const void*>(0));
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(VertexPN), reinterpret_cast<const void*>(3 * sizeof(float)));

    glDrawArrays(GL_TRIANGLES, 0, gpu.vertexCount);

    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    gpu.vbo.release();
}

void GLWidget::drawLinesGpu(LineGpu& gpu, const QVector4D& color, float lineWidth)
{
    if (gpu.vertexCount <= 0 || !gpu.vbo.isCreated()) return;

    m_shader->setUniformValue("uUseLighting", 0);
    m_shader->setUniformValue("uColor", color);
    glLineWidth(lineWidth);

    gpu.vbo.bind();
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
    glDrawArrays(GL_LINES, 0, gpu.vertexCount);
    glDisableVertexAttribArray(0);
    gpu.vbo.release();
    glLineWidth(1.0f);
}

void GLWidget::drawAxesAndGrid()
{
    if (!m_showGrid) return;

    drawLinesGpu(m_gridGpu, QVector4D(0.28f, 0.30f, 0.35f, 0.55f), 1.0f);

    // 简短 XYZ 坐标轴
    m_shader->setUniformValue("uUseLighting", 0);
    const float axisLen = bboxSize * 0.20f;
    const QVector3D o(bboxMin.x(), bboxMin.y(), bboxMin.z());
    glLineWidth(2.0f);
    glEnableVertexAttribArray(0);
    auto drawAxis = [&](const QVector3D& end, const QVector4D& col) {
        const float pts[6] = { o.x(), o.y(), o.z(), end.x(), end.y(), end.z() };
        m_shader->setUniformValue("uColor", col);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, pts);
        glDrawArrays(GL_LINES, 0, 2);
    };
    drawAxis(o + QVector3D(axisLen, 0, 0), QVector4D(0.95f, 0.32f, 0.32f, 1.0f));
    drawAxis(o + QVector3D(0, axisLen, 0), QVector4D(0.30f, 0.88f, 0.42f, 1.0f));
    drawAxis(o + QVector3D(0, 0, axisLen), QVector4D(0.32f, 0.62f, 1.00f, 1.0f));
    glDisableVertexAttribArray(0);
    glLineWidth(1.0f);
}

void GLWidget::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!m_shader || !m_shader->isLinked()) return;

    uploadMesh(m_targetGpu, m_target);
    uploadMesh(m_bladeGpu, m_blade);
    uploadSlicesGpu();
    uploadGridGpu();

    const float aspect = (height() > 0) ? (float(width()) / float(height())) : 1.0f;
    QMatrix4x4 proj;
    proj.perspective(45.0f, aspect, std::max(0.01f, bboxSize * 0.01f), bboxSize * 25.0f);

    QMatrix4x4 view;
    view.translate(panX * bboxSize * 0.002f, -panY * bboxSize * 0.002f, -bboxSize * 1.85f / zoom);
    view.rotate(rotX, 1, 0, 0);
    view.rotate(rotY, 0, 1, 0);
    view.translate(-bboxCenter);

    m_shader->bind();
    m_shader->setUniformValue("uMvp", proj * view);
    m_shader->setUniformValue("uModelView", view);
    m_shader->setUniformValue("uNormalMat", view.normalMatrix());

    drawAxesAndGrid();

    if (m_wireframe) glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);

    const bool hasVisibleSlices = m_showSlices && !m_slices.empty();
    if (m_showTarget) {
        drawMeshGpu(m_targetGpu, m_targetColor, hasVisibleSlices ? 0.24f : 1.0f);
    }
    if (m_showBlade) {
        drawMeshGpu(m_bladeGpu, m_bladeColor, hasVisibleSlices ? 0.18f : 0.85f);
    }

    if (hasVisibleSlices) {
        const int nLayers  = static_cast<int>(m_sliceGpus.size());
        const int startIdx = (m_previewLayer >= 0 && m_previewLayer < nLayers) ? m_previewLayer : 0;
        const int endIdx   = (m_previewLayer >= 0 && m_previewLayer < nLayers) ? m_previewLayer : (nLayers - 1);

        for (int i = startIdx; i <= endIdx; ++i) {
            const float t = (nLayers > 1) ? (float(i) / float(nLayers - 1)) : 0.0f;
            const QColor layerCol = QColor::fromHsvF(0.55f - 0.38f * t, 0.72f, 0.92f);
            drawMeshGpu(m_sliceGpus[i].mesh, layerCol, 1.0f);
        }

        if (m_wireframe) glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);

        if (m_showContours) {
            glDisable(GL_DEPTH_TEST);
            for (int i = startIdx; i <= endIdx; ++i) {
                drawLinesGpu(m_sliceGpus[i].outerLines, QVector4D(0.18f, 0.95f, 0.62f, 1.0f), 2.2f);
                drawLinesGpu(m_sliceGpus[i].holeLines,  QVector4D(1.00f, 0.58f, 0.14f, 1.0f), 1.9f);
            }
            glEnable(GL_DEPTH_TEST);
        }
    } else if (m_wireframe) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }

    m_shader->release();
}

void GLWidget::mousePressEvent(QMouseEvent* event)
{
    lastMousePos = event->pos();
}

void GLWidget::mouseMoveEvent(QMouseEvent* event)
{
    const QPoint pos = event->pos();
    const int dx = pos.x() - lastMousePos.x();
    const int dy = pos.y() - lastMousePos.y();

    if (event->buttons() & Qt::LeftButton) {
        rotY += dx * 0.5f;
        rotX = std::clamp(rotX + dy * 0.5f, -179.0f, 179.0f);
        update();
    } else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
        panX += dx / std::max(zoom, 0.2f);
        panY += dy / std::max(zoom, 0.2f);
        update();
    }
    lastMousePos = pos;
}

void GLWidget::mouseDoubleClickEvent(QMouseEvent* /*event*/)
{
    resetCamera();
}

void GLWidget::wheelEvent(QWheelEvent* event)
{
    const float numDegrees = event->angleDelta().y() / 8.0f;
    if (numDegrees != 0.0f) {
        zoom = std::clamp(zoom * std::pow(0.95f, -numDegrees / 15.0f), 0.1f, 20.0f);
        update();
    }
}
