#include "mainwindow.h"
#include "glwidget.h"
#include "mesh_utils.h"
#include "mesh_repair.h"

#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDebug>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QFuture>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrentRun>
#include <chrono>

namespace {
QString defaultImportDir()
{
    QDir dir(QCoreApplication::applicationDirPath());
    for (int depth = 0; depth < 4; ++depth) {
        if (dir.exists(QStringLiteral("test_models"))) {
            return dir.absolutePath();
        }
        if (!dir.cdUp()) break;
    }
    if (QDir::current().exists(QStringLiteral("test_models"))) {
        return QDir::currentPath();
    }
    return QDir::homePath();
}

QString defaultExportDir()
{
    const QString desktop = QStandardPaths::writableLocation(QStandardPaths::DesktopLocation);
    const QString base = desktop.isEmpty() ? QDir::homePath() : desktop;
    const QString fixed = QDir(base).filePath(QStringLiteral("切片"));
    QDir().mkpath(fixed);
    return fixed;
}

QString findConformalPlannerExecutable()
{
    const QString envExe = qEnvironmentVariable("CONFORMAL_PLANNER_EXE");
    if (!envExe.isEmpty() && QFileInfo::exists(envExe)) {
        return QFileInfo(envExe).absoluteFilePath();
    }

#ifdef Q_OS_WIN
    const QString exeName = QStringLiteral("conformal_planner.exe");
#else
    const QString exeName = QStringLiteral("conformal_planner");
#endif

    QDir dir(QCoreApplication::applicationDirPath());
    if (dir.exists(exeName)) {
        return dir.filePath(exeName);
    }

    for (int depth = 0; depth < 4; ++depth) {
        const QStringList relCandidates = {
            QStringLiteral("conformal_planner/build/") + exeName,
            QStringLiteral("conformal_planner/build/Release/") + exeName,
            QStringLiteral("conformal_planner/build/Debug/") + exeName,
            QStringLiteral("conformal-planner/build/") + exeName,
        };
        for (const QString& rel : relCandidates) {
            if (dir.exists(rel)) {
                return QFileInfo(dir.filePath(rel)).absoluteFilePath();
            }
        }
        if (!dir.cdUp()) break;
    }

    return QStandardPaths::findExecutable(QStringLiteral("conformal_planner"));
}
} // namespace

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent)
{
    setupUi();
}

void MainWindow::setupUi()
{
    setWindowTitle("STL Slicer — 曲面立体结构微滴喷射打印切片软件");
    setMinimumSize(1200, 760);
    resize(1420, 900);

    setStyleSheet(R"(
        QMainWindow { background-color: #1e2024; }
        QWidget { font-family: "Microsoft YaHei", "SimHei", sans-serif; font-size: 12px; color: #e2e6ec; }
        QScrollArea { border: none; background-color: #23262b; }
        QWidget#sidePanel { background-color: #23262b; }
        QFrame#viewportToolbar {
            background-color: #262930; border: 1px solid #383d47; border-radius: 5px;
        }
        QSplitter::handle { background-color: #32363f; width: 3px; }
        QSplitter::handle:hover { background-color: #5aa9ff; }
        QGroupBox {
            border: 1px solid #3d424d; border-radius: 6px; margin-top: 10px; padding: 12px 8px 8px 8px;
            font-weight: bold; font-size: 12.5px; color: #66b2ff;
        }
        QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; }
        QPushButton {
            background-color: #343841; border: 1px solid #4d5360; border-radius: 4px;
            padding: 5px 10px; min-height: 20px; color: #e8ecf2;
        }
        QPushButton:hover { background-color: #424854; border-color: #66b2ff; }
        QPushButton:pressed { background-color: #292c34; }
        QPushButton:disabled { background-color: #2a2d34; color: #707682; border-color: #383c45; }
        QPushButton#sliceBtn {
            background-color: #1a64c2; border-color: #3b88eb; font-weight: bold; font-size: 13.5px; min-height: 32px;
        }
        QPushButton#sliceBtn:hover { background-color: #2175df; }
        QPushButton#exportBtn { background-color: #228e5d; border-color: #31b87a; }
        QPushButton#exportBtn:hover { background-color: #29a86e; }
        QPushButton#toolBtn {
            background-color: #30343d; border: 1px solid #454b57; border-radius: 4px;
            padding: 4px 10px; font-size: 11.5px; min-height: 18px;
        }
        QPushButton#toolBtn:hover { background-color: #3e4450; border-color: #66b2ff; }
        QComboBox, QSpinBox, QDoubleSpinBox {
            background-color: #191b1f; border: 1px solid #484e5a; border-radius: 3px;
            padding: 4px 6px; color: #e8ecf2; min-height: 20px;
        }
        QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus { border-color: #66b2ff; }
        QComboBox QAbstractItemView { background-color: #23262b; selection-background-color: #1a64c2; }
        QLabel { color: #cbd2dc; }
        QCheckBox { spacing: 5px; color: #d8dee8; }
        QProgressBar {
            border: 1px solid #484e5a; border-radius: 3px; background-color: #191b1f;
            text-align: center; color: #e8ecf2; height: 18px;
        }
        QProgressBar::chunk { background-color: #2d7ee6; border-radius: 2px; }
        QStatusBar { background-color: #181a1e; border-top: 1px solid #343842; color: #a8b0bc; padding-left: 6px; }
    )");

    QSplitter *splitter = new QSplitter(Qt::Horizontal, this);
    splitter->setChildrenCollapsible(false);

    // ═══ LEFT SCROLLABLE PANEL（可拖拽调宽，彻底避免文字截断）═══
    QScrollArea *scroll = new QScrollArea();
    scroll->setWidgetResizable(true);
    scroll->setMinimumWidth(320);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    QWidget *panel = new QWidget();
    panel->setObjectName("sidePanel");
    QVBoxLayout *layout = new QVBoxLayout(panel);
    layout->setSpacing(6);
    layout->setContentsMargins(8, 6, 8, 8);

    // 1. 模型导入与拓扑修复
    QGroupBox *fileGroup = new QGroupBox("1. 模型导入、自动制刀与修复");
    QVBoxLayout *fileLayout = new QVBoxLayout(fileGroup);
    fileLayout->setSpacing(5);
    importTargetButton = new QPushButton("导入被切模型 (STL)");
    importBladeButton  = new QPushButton("手动导入刀具曲面 (STL)");

    QHBoxLayout *autoBladeRow = new QHBoxLayout();
    autoBladeRow->setSpacing(4);
    autoBladeButton = new QPushButton("一键生成共形刀具（免外部刀片）");
    autoBladeButton->setStyleSheet("background-color: #21666b; border-color: #349ea6; font-weight: bold;");
    saveBladeButton = new QPushButton("保存刀片");
    saveBladeButton->setFixedWidth(74);
    autoBladeRow->addWidget(autoBladeButton, 1);
    autoBladeRow->addWidget(saveBladeButton);

    repairMeshButton   = new QPushButton("拓扑修复被切模型（焊接 + BFS 法向）");
    targetInfoLabel = new QLabel("未加载被切模型");
    targetInfoLabel->setStyleSheet("color: #8b93a0; font-size: 11px; padding-left: 2px;");
    targetInfoLabel->setWordWrap(true);
    bladeInfoLabel = new QLabel("未加载刀具（可直接点击一键生成）");
    bladeInfoLabel->setStyleSheet("color: #8b93a0; font-size: 11px; padding-left: 2px;");
    bladeInfoLabel->setWordWrap(true);
    fileLayout->addWidget(importTargetButton);
    fileLayout->addWidget(targetInfoLabel);
    fileLayout->addWidget(importBladeButton);
    fileLayout->addLayout(autoBladeRow);
    fileLayout->addWidget(bladeInfoLabel);
    fileLayout->addWidget(repairMeshButton);
    layout->addWidget(fileGroup);

    // 2. 模型对齐
    QGroupBox *alignGroup = new QGroupBox("2. 主轴定向与对齐");
    QVBoxLayout *alignLayout = new QVBoxLayout(alignGroup);
    alignLayout->setSpacing(5);
    alignModeCombo = new QComboBox();
    alignModeCombo->addItem("PCA 最小厚度主轴旋平（推荐）");
    alignModeCombo->addItem("面积加权法向旋平");
    alignModeCombo->addItem("不旋转（仅 Z 底对齐）");
    alignButton = new QPushButton("执行对齐");
    alignLayout->addWidget(alignModeCombo);
    alignLayout->addWidget(alignButton);
    layout->addWidget(alignGroup);

    // 3. 切片参数
    QGroupBox *paramGroup = new QGroupBox("3. 曲面切片参数");
    QVBoxLayout *paramLayout = new QVBoxLayout(paramGroup);
    paramLayout->setSpacing(5);

    auto addRow = [&](const QString& title, QWidget* w) {
        QHBoxLayout *row = new QHBoxLayout();
        row->setSpacing(8);
        QLabel *lbl = new QLabel(title);
        lbl->setFixedWidth(104);
        row->addWidget(lbl);
        row->addWidget(w, 1);
        paramLayout->addLayout(row);
    };

    layerHeightSpin = new QDoubleSpinBox();
    layerHeightSpin->setRange(0.01, 20.0);
    layerHeightSpin->setDecimals(3);
    layerHeightSpin->setSingleStep(0.05);
    layerHeightSpin->setValue(0.30);
    layerHeightSpin->setSuffix(" mm");

    thicknessSpin = new QDoubleSpinBox();
    thicknessSpin->setRange(0.05, 500.0);
    thicknessSpin->setDecimals(2);
    thicknessSpin->setSingleStep(0.2);
    thicknessSpin->setValue(1.80);
    thicknessSpin->setSuffix(" mm");

    toleranceSpin = new QDoubleSpinBox();
    toleranceSpin->setRange(0.02, 5.0);
    toleranceSpin->setDecimals(3);
    toleranceSpin->setSingleStep(0.05);
    toleranceSpin->setValue(0.30);
    toleranceSpin->setSuffix(" mm");

    sliceModeCombo = new QComboBox();
    sliceModeCombo->addItem("协调细分 + 等值面裁剪");
    sliceModeCombo->addItem("质心快速判定 (Fast)");

    subdivDepthSpin = new QSpinBox();
    subdivDepthSpin->setRange(1, 9);
    subdivDepthSpin->setValue(5);

    extractContoursChk = new QCheckBox("自动提取每层外环与微孔轮廓");
    extractContoursChk->setChecked(true);

    addRow("层步长", layerHeightSpin);
    addRow("板厚 / 高度", thicknessSpin);
    addRow("边界容差", toleranceSpin);
    addRow("裁剪模式", sliceModeCombo);
    addRow("细分深度 (1~9)", subdivDepthSpin);
    paramLayout->addWidget(extractContoursChk);
    layout->addWidget(paramGroup);

    // 4. 切片执行与导出
    QGroupBox *actionGroup = new QGroupBox("4. 执行切片与结果导出");
    QVBoxLayout *actionLayout = new QVBoxLayout(actionGroup);
    actionLayout->setSpacing(5);

    sliceButton = new QPushButton("执行曲面切片（多核加速）");
    sliceButton->setObjectName("sliceBtn");

    progressBar = new QProgressBar();
    progressBar->setRange(0, 100);
    progressBar->setValue(0);
    progressBar->setVisible(false);

    cancelSliceButton = new QPushButton("取消切片");
    cancelSliceButton->setVisible(false);

    sliceResultLabel = new QLabel("等待执行切片");
    sliceResultLabel->setStyleSheet("color: #66b2ff; font-size: 11.5px; padding: 2px;");
    sliceResultLabel->setWordWrap(true);

    exportAllButton = new QPushButton("批量导出切片 STL（统一坐标系）");
    exportAllButton->setObjectName("exportBtn");
    exportCsvButton = new QPushButton("导出外环与孔特征 CSV");
    sendToPlannerButton = new QPushButton("送入路径规划与栅格化 (Conformal Planner) →");
    sendToPlannerButton->setStyleSheet(
        "QPushButton { background-color: #1f6f5b; color: #ffffff; font-weight: 600; padding: 6px; border-radius: 4px; }"
        "QPushButton:hover { background-color: #278870; }"
        "QPushButton:disabled { background-color: #3a3f47; color: #777; }");

    actionLayout->addWidget(sliceButton);
    actionLayout->addWidget(progressBar);
    actionLayout->addWidget(cancelSliceButton);
    actionLayout->addWidget(sliceResultLabel);
    actionLayout->addWidget(exportAllButton);
    actionLayout->addWidget(exportCsvButton);
    actionLayout->addWidget(sendToPlannerButton);
    layout->addWidget(actionGroup);

    // 5. 逐层预览与图层显隐
    QGroupBox *viewGroup = new QGroupBox("5. 逐层预览与图层控制");
    QVBoxLayout *viewLayout = new QVBoxLayout(viewGroup);
    viewLayout->setSpacing(5);

    QHBoxLayout *chkRow1 = new QHBoxLayout();
    showTargetChk = new QCheckBox("被切模型"); showTargetChk->setChecked(true);
    showBladeChk  = new QCheckBox("刀具曲面"); showBladeChk->setChecked(true);
    showGridChk   = new QCheckBox("参考网格"); showGridChk->setChecked(true);
    chkRow1->addWidget(showTargetChk);
    chkRow1->addWidget(showBladeChk);
    chkRow1->addWidget(showGridChk);

    QHBoxLayout *chkRow2 = new QHBoxLayout();
    showSlicesChk   = new QCheckBox("切片网格"); showSlicesChk->setChecked(true);
    showContoursChk = new QCheckBox("外环/孔轮廓"); showContoursChk->setChecked(true);
    wireframeChk    = new QCheckBox("线框"); wireframeChk->setChecked(false);
    chkRow2->addWidget(showSlicesChk);
    chkRow2->addWidget(showContoursChk);
    chkRow2->addWidget(wireframeChk);

    layerInfoLabel = new QLabel("预览层：无切片结果");
    layerInfoLabel->setStyleSheet("color: #f0be55; font-size: 11.5px; padding-top: 2px;");
    layerInfoLabel->setWordWrap(true);

    QHBoxLayout *sliderRow = new QHBoxLayout();
    sliderRow->setSpacing(4);
    prevLayerBtn = new QPushButton("◀");
    prevLayerBtn->setFixedWidth(30);
    prevLayerBtn->setEnabled(false);
    layerSlider = new QSlider(Qt::Horizontal);
    layerSlider->setRange(-1, -1);
    layerSlider->setValue(-1);
    layerSlider->setEnabled(false);
    nextLayerBtn = new QPushButton("▶");
    nextLayerBtn->setFixedWidth(30);
    nextLayerBtn->setEnabled(false);
    sliderRow->addWidget(prevLayerBtn);
    sliderRow->addWidget(layerSlider, 1);
    sliderRow->addWidget(nextLayerBtn);

    viewLayout->addLayout(chkRow1);
    viewLayout->addLayout(chkRow2);
    viewLayout->addWidget(layerInfoLabel);
    viewLayout->addLayout(sliderRow);
    layout->addWidget(viewGroup);

    layout->addStretch(1);
    scroll->setWidget(panel);

    // ═══ RIGHT VIEWPORT CONTAINER（顶部快捷工具栏 + OpenGL 3D 视口）═══
    QWidget *rightPane = new QWidget();
    QVBoxLayout *rightLayout = new QVBoxLayout(rightPane);
    rightLayout->setContentsMargins(6, 6, 8, 6);
    rightLayout->setSpacing(6);

    QFrame *toolbar = new QFrame();
    toolbar->setObjectName("viewportToolbar");
    QHBoxLayout *tbLayout = new QHBoxLayout(toolbar);
    tbLayout->setContentsMargins(8, 4, 8, 4);
    tbLayout->setSpacing(6);

    auto makeToolBtn = [&](const QString& text) {
        QPushButton *b = new QPushButton(text);
        b->setObjectName("toolBtn");
        return b;
    };

    QLabel *lblPreset = new QLabel("显示:");
    lblPreset->setStyleSheet("color: #9aa3b2; font-size: 11.5px;");
    QPushButton *btnShowModelOnly = makeToolBtn("原始模型");
    QPushButton *btnShowSliceOnly = makeToolBtn("仅看切片");
    QPushButton *btnShowOverlay   = makeToolBtn("叠加对比");

    QLabel *lblCam = new QLabel("  视角:");
    lblCam->setStyleSheet("color: #9aa3b2; font-size: 11.5px;");
    QPushButton *btnIso   = makeToolBtn("等轴测");
    QPushButton *btnTop   = makeToolBtn("俯视 XY");
    QPushButton *btnFront = makeToolBtn("前视 XZ");
    QPushButton *btnPng   = makeToolBtn("保存高清截图 (PNG)");
    btnPng->setStyleSheet("background-color: #2c4a6e; border-color: #4a7db8; padding: 4px 10px; font-size: 11.5px;");

    tbLayout->addWidget(lblPreset);
    tbLayout->addWidget(btnShowModelOnly);
    tbLayout->addWidget(btnShowSliceOnly);
    tbLayout->addWidget(btnShowOverlay);
    tbLayout->addWidget(lblCam);
    tbLayout->addWidget(btnIso);
    tbLayout->addWidget(btnTop);
    tbLayout->addWidget(btnFront);
    tbLayout->addStretch(1);
    tbLayout->addWidget(btnPng);

    glWidget = new GLWidget(this);
    glWidget->setMinimumSize(680, 560);

    rightLayout->addWidget(toolbar);
    rightLayout->addWidget(glWidget, 1);

    splitter->addWidget(scroll);
    splitter->addWidget(rightPane);
    splitter->setSizes({350, 1070});
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);

    setCentralWidget(splitter);

    statusLabel = new QLabel("就绪 — 请导入被切模型与刀具曲面 STL（左键旋转 / 右键平移 / 滚轮缩放 / 双击重置）");
    statusLabel->setContentsMargins(4, 0, 4, 0);
    statusBar()->addWidget(statusLabel, 1);

    // Connections
    connect(importTargetButton, &QPushButton::clicked, this, &MainWindow::onImportTargetModel);
    connect(importBladeButton,  &QPushButton::clicked, this, &MainWindow::onImportBladeModel);
    connect(autoBladeButton,    &QPushButton::clicked, this, &MainWindow::onGenerateAutoBlade);
    connect(saveBladeButton,    &QPushButton::clicked, this, &MainWindow::onSaveBladeStl);
    connect(repairMeshButton,   &QPushButton::clicked, this, &MainWindow::onRepairTargetMesh);
    connect(alignButton,        &QPushButton::clicked, this, &MainWindow::onAlignOnly);
    connect(sliceButton,        &QPushButton::clicked, this, &MainWindow::onSlice);
    connect(cancelSliceButton,  &QPushButton::clicked, this, &MainWindow::onCancelSlice);
    connect(exportAllButton,     &QPushButton::clicked, this, &MainWindow::onExportAllSlicesStl);
    connect(exportCsvButton,     &QPushButton::clicked, this, &MainWindow::onExportContoursCsv);
    connect(sendToPlannerButton, &QPushButton::clicked, this, &MainWindow::onSendToPathPlanner);
    connect(btnPng,              &QPushButton::clicked, this, &MainWindow::onSaveViewportPng);

    connect(btnShowModelOnly, &QPushButton::clicked, this, [this]() { onApplyDisplayPreset(0); });
    connect(btnShowSliceOnly, &QPushButton::clicked, this, [this]() { onApplyDisplayPreset(1); });
    connect(btnShowOverlay,   &QPushButton::clicked, this, [this]() { onApplyDisplayPreset(2); });

    connect(btnIso,   &QPushButton::clicked, this, [this]() { glWidget->setViewPreset(GLWidget::ViewPreset::Isometric); });
    connect(btnTop,   &QPushButton::clicked, this, [this]() { glWidget->setViewPreset(GLWidget::ViewPreset::TopXY); });
    connect(btnFront, &QPushButton::clicked, this, [this]() { glWidget->setViewPreset(GLWidget::ViewPreset::FrontXZ); });

    connect(sliceModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onSliceModeChanged);
    connect(layerSlider,  &QSlider::valueChanged, this, &MainWindow::onLayerSliderChanged);
    connect(prevLayerBtn, &QPushButton::clicked,  this, &MainWindow::onPrevLayer);
    connect(nextLayerBtn, &QPushButton::clicked,  this, &MainWindow::onNextLayer);

    connect(showTargetChk,   &QCheckBox::toggled, this, &MainWindow::onViewOptionsChanged);
    connect(showBladeChk,    &QCheckBox::toggled, this, &MainWindow::onViewOptionsChanged);
    connect(showSlicesChk,   &QCheckBox::toggled, this, &MainWindow::onViewOptionsChanged);
    connect(showContoursChk, &QCheckBox::toggled, this, &MainWindow::onViewOptionsChanged);
    connect(wireframeChk,    &QCheckBox::toggled, this, &MainWindow::onViewOptionsChanged);
    connect(showGridChk,     &QCheckBox::toggled, this, &MainWindow::onViewOptionsChanged);

    connect(this, &MainWindow::sliceProgressChanged,
            this, &MainWindow::onSliceProgressChanged);

    sliceWatcher = new QFutureWatcher<std::vector<SliceLayer>>(this);
    connect(sliceWatcher, &QFutureWatcher<std::vector<SliceLayer>>::finished,
            this, &MainWindow::onSliceFinished);

    setSlicingUiBusy(false);
}

void MainWindow::onImportTargetModel()
{
    const QString file = QFileDialog::getOpenFileName(this, "选择被切模型 STL", defaultImportDir(), "STL文件 (*.stl *.STL)");
    if (file.isEmpty()) return;
    targetBaseName = QFileInfo(file).completeBaseName();

    const bool hadPrevSlice = !sliceLayers.empty();
    targetTriangles = loadStl(file);
    alignedTarget.clear();
    alignedBlade.clear();
    sliceLayers.clear();
    // 若上一个模型已完成切片，切换新模型时顺带清空旧刀片，避免旧刀片坐标拉偏新模型视角
    if (hadPrevSlice) {
        bladeTriangles.clear();
        bladeInfoLabel->setText("已切换新模型，请导入对应刀具曲面");
        bladeInfoLabel->setStyleSheet("color: #8b93a0; font-size: 11px; padding-left: 2px;");
    }
    glWidget->setSlices(sliceLayers);
    updateLayerSliderRange();

    const QString fname = QFileInfo(file).fileName();
    const MeshStats st = analyzeMesh(targetTriangles);
    targetInfoLabel->setText(QString("%1 | %2 tris | %3 mm² | 冲突边 %4")
                                 .arg(fname)
                                 .arg(st.totalTris)
                                 .arg(st.totalArea, 0, 'f', 0)
                                 .arg(st.inconsistentEdges));
    targetInfoLabel->setStyleSheet("color: #66b2ff; font-size: 11px; padding-left: 2px;");
    sliceResultLabel->setText("已加载新模型，请导入刀具并执行切片");
    statusLabel->setText("已加载被切模型: " + file);

    // 自动恢复“原始模型”显示并重置视角，彻底避免切模型后视口为空
    onApplyDisplayPreset(0);
    refreshSceneDisplay();
    glWidget->resetCamera();
}

void MainWindow::onImportBladeModel()
{
    const QString file = QFileDialog::getOpenFileName(this, "选择刀具曲面 STL（零厚度）", defaultImportDir(), "STL文件 (*.stl *.STL)");
    if (file.isEmpty()) return;

    bladeTriangles = loadStl(file);
    alignedTarget.clear();
    alignedBlade.clear();
    sliceLayers.clear();
    glWidget->setSlices(sliceLayers);
    updateLayerSliderRange();

    const QString fname = QFileInfo(file).fileName();
    bladeInfoLabel->setText(QString("%1 | %2 tris").arg(fname).arg(bladeTriangles.size()));
    bladeInfoLabel->setStyleSheet("color: #f0ae4a; font-size: 11px; padding-left: 2px;");
    sliceResultLabel->setText("已更新刀片，请重新对齐并切片");
    statusLabel->setText("已加载刀具曲面: " + file);

    onApplyDisplayPreset(0);
    refreshSceneDisplay();
    glWidget->resetCamera();
}

void MainWindow::onGenerateAutoBlade()
{
    if (targetTriangles.empty()) {
        QMessageBox::information(this, "提示", "请先导入被切模型 STL。");
        return;
    }

    // 1. 按当前选择的对齐方式先将目标模型定向并 Z 底归零
    alignedTarget = targetTriangles;
    const int mode = alignModeCombo->currentIndex();
    if (mode != 2) {
        const QVector3D dir = estimateBuildDirection(alignedTarget, /*usePCA=*/(mode == 0)).normalized();
        if (dir.lengthSquared() > 1e-12f) {
            const QQuaternion q = QQuaternion::rotationTo(dir, QVector3D(0, 0, 1));
            rotateTrianglesInPlace(alignedTarget, q);
        }
    }
    double zminT = 0.0, zmaxT = 0.0;
    projRangeZ(alignedTarget, zminT, zmaxT);
    translateTrianglesInPlace(alignedTarget, QVector3D(0, 0, float(-zminT)));

    // 2. 基于包络高度场 + 调和/双调和（Δ²Z=0）保曲率补洞生成无孔共形刀片
    const auto t0 = std::chrono::high_resolution_clock::now();
    AutoBladeResult ab = generateAutoConformingBlade(alignedTarget, /*gridResolution=*/64, /*normalMinZ=*/0.25);
    const auto t1 = std::chrono::high_resolution_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

    if (!ab.success) {
        QMessageBox::warning(this, "自动生成失败", "无法从当前模型提取有效上表面包络，请尝试先执行拓扑修复或手动导入刀具。");
        return;
    }

    bladeTriangles = ab.bladeTriangles;
    alignedBlade   = ab.bladeTriangles;
    sliceLayers.clear();
    glWidget->setSlices(sliceLayers);
    updateLayerSliderRange();

    // 自动回填估计的壁厚（优先取 95 分位最大壁厚以兼容变壁厚模型，保留两位小数）
    if (ab.estimatedMaxThickness >= 0.05 && ab.estimatedMaxThickness <= 500.0) {
        thicknessSpin->setValue(std::round(ab.estimatedMaxThickness * 20.0) / 20.0);
    }

    bladeInfoLabel->setText(
        QString("自动共形刀片 | %1×%2 (%3 tris) | 补孔 %4 格点 | 估厚 %5~%6 mm")
            .arg(ab.gridNx).arg(ab.gridNy).arg(alignedBlade.size())
            .arg(ab.inpaintedCells)
            .arg(ab.estimatedMedianThickness, 0, 'f', 2)
            .arg(ab.estimatedMaxThickness, 0, 'f', 2));
    bladeInfoLabel->setStyleSheet("color: #4dd0c8; font-size: 11px; padding-left: 2px;");

    sliceResultLabel->setText(QString("自动共形刀片已就绪（耗时 %1 ms），可直接点击执行切片").arg(ms));
    statusLabel->setText(
        QString("自动生成共形刀具完成（%1 ms）：曲面跨度 %2 mm，中位壁厚 %3 mm / 最大壁厚 %4 mm")
            .arg(ms)
            .arg(ab.surfaceZSpan, 0, 'f', 2)
            .arg(ab.estimatedMedianThickness, 0, 'f', 2)
            .arg(ab.estimatedMaxThickness, 0, 'f', 2));

    onApplyDisplayPreset(0);
    refreshSceneDisplay();
    glWidget->resetCamera();
}

void MainWindow::onSaveBladeStl()
{
    const auto& src = alignedBlade.empty() ? bladeTriangles : alignedBlade;
    if (src.empty()) {
        QMessageBox::information(this, "提示", "当前没有可保存的刀具曲面，请先导入或一键生成共形刀具。");
        return;
    }
    const QString stamp  = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    const QString prefix = targetBaseName.isEmpty() ? QStringLiteral("auto") : targetBaseName;
    const QString defPath = QString("%1/%2_自动共形刀具_%3.stl").arg(defaultExportDir(), prefix, stamp);
    const QString path = QFileDialog::getSaveFileName(this, "保存共形刀具 STL", defPath, "STL文件 (*.stl)");
    if (path.isEmpty()) return;

    if (saveTrianglesToStlWithShift(path, src, QVector3D(0, 0, 0), false, true)) {
        statusLabel->setText("已保存共形刀具 STL: " + path);
    } else {
        QMessageBox::warning(this, "保存失败", "无法写入刀具 STL 文件，请检查目录权限。");
    }
}

void MainWindow::onRepairTargetMesh()
{
    if (targetTriangles.empty()) {
        QMessageBox::information(this, "提示", "请先导入被切模型 STL。");
        return;
    }

    const MeshStats before = analyzeMesh(targetTriangles);
    const int welded  = weldVertices(targetTriangles, 1e-6);
    const int flipped = unifyNormals(targetTriangles, 1e-6);
    const MeshStats after = analyzeMesh(targetTriangles);

    alignedTarget.clear();
    alignedBlade.clear();
    sliceLayers.clear();
    glWidget->setSlices(sliceLayers);
    updateLayerSliderRange();
    onApplyDisplayPreset(0);
    refreshSceneDisplay();

    targetInfoLabel->setText(QString("已修复 | %1 tris | 开放边 %2 | 冲突边 %3")
                                 .arg(after.totalTris)
                                 .arg(after.openEdges)
                                 .arg(after.inconsistentEdges));
    statusLabel->setText(QString("网格拓扑修复完成：焊接 %1 顶点，净翻转 %2 面片，冲突边 %3 → %4")
                             .arg(welded).arg(flipped)
                             .arg(before.inconsistentEdges).arg(after.inconsistentEdges));

    QMessageBox::information(
        this, "拓扑修复结果",
        QString("焊接冗余顶点：%1\n净翻转面片：%2\n\n修复前：开放边 %3，绕序冲突边 %4，有符号体积 %5 mm³\n"
                "修复后：开放边 %6，绕序冲突边 %7，有符号体积 %8 mm³")
            .arg(welded).arg(flipped)
            .arg(before.openEdges).arg(before.inconsistentEdges).arg(before.signedVolume, 0, 'f', 1)
            .arg(after.openEdges).arg(after.inconsistentEdges).arg(after.signedVolume, 0, 'f', 1));
}

void MainWindow::onAlignOnly()
{
    if (bladeTriangles.empty() || targetTriangles.empty()) {
        QMessageBox::information(this, "提示", "请先导入被切模型与刀具曲面。");
        return;
    }

    alignedTarget = targetTriangles;
    alignedBlade  = bladeTriangles;

    const int mode = alignModeCombo->currentIndex();
    if (mode == 0) {
        fullFlattenAlign(alignedTarget, alignedBlade, /*alignXY=*/true, /*usePCA=*/true);
        statusLabel->setText("对齐完成：PCA 最小厚度主轴旋平 + Z 底对齐 + XY 居中");
    } else if (mode == 1) {
        fullFlattenAlign(alignedTarget, alignedBlade, /*alignXY=*/true, /*usePCA=*/false);
        statusLabel->setText("对齐完成：面积加权法向旋平 + Z 底对齐 + XY 居中");
    } else {
        alignZBottomOnly(alignedTarget, alignedBlade, /*alignXY=*/false);
        statusLabel->setText("对齐完成：保持原生 Z 轴，仅 Z 底对齐");
    }
    if (sliceLayers.empty()) onApplyDisplayPreset(0);
    refreshSceneDisplay();
    glWidget->resetCamera();
}

void MainWindow::refreshSceneDisplay()
{
    const QColor targetColor(65, 145, 245), bladeColor(235, 95, 75);
    if (!alignedTarget.empty() && !alignedBlade.empty()) {
        glWidget->setTrianglesWithColors(alignedTarget, targetColor, alignedBlade, bladeColor);
    } else {
        glWidget->setTrianglesWithColors(targetTriangles, targetColor, bladeTriangles, bladeColor);
    }
}

void MainWindow::onSliceModeChanged(int index)
{
    subdivDepthSpin->setEnabled(index == 0);
}

void MainWindow::onSlice()
{
    if (slicing) return;
    if (targetTriangles.empty()) {
        QMessageBox::information(this, "提示", "请先导入被切模型 STL。");
        return;
    }
    // 单模型全自动体验：若尚未加载刀片，自动生成无孔共形基准刀片后再切片
    if (bladeTriangles.empty()) {
        onGenerateAutoBlade();
        if (bladeTriangles.empty()) return;
    }

    const double step      = layerHeightSpin->value();
    const double userSpan  = thicknessSpin->value();
    const double tolerance = toleranceSpin->value();

    std::vector<Triangle> t0 = alignedTarget.empty() ? targetTriangles : alignedTarget;
    std::vector<Triangle> b0 = alignedBlade.empty()  ? bladeTriangles  : alignedBlade;
    if (alignedTarget.empty() || alignedBlade.empty()) {
        const int mode = alignModeCombo->currentIndex();
        if (mode == 2) alignZBottomOnly(t0, b0, false);
        else fullFlattenAlign(t0, b0, /*alignXY=*/true, /*usePCA=*/(mode == 0));
        alignedTarget = t0;
        alignedBlade  = b0;
        refreshSceneDisplay();
    }

    const QVector3D dir(0, 0, 1);

    SliceOptions opts;
    opts.fastMode        = (sliceModeCombo->currentIndex() == 1);
    opts.maxSubdivDepth  = subdivDepthSpin->value();
    opts.extractContours = extractContoursChk->isChecked();

    sliceCancelFlag.store(false, std::memory_order_relaxed);
    setSlicingUiBusy(true);
    progressBar->setRange(0, 100);
    progressBar->setValue(0);
    sliceResultLabel->setText("正在构建空间索引…");
    statusLabel->setText(opts.fastMode
                             ? "多核切片进行中（质心快速模式）…"
                             : QString("多核切片进行中（协调细分 depth=%1 + Marching Triangles）…").arg(opts.maxSubdivDepth));

    QFuture<std::vector<SliceLayer>> future = QtConcurrent::run(
        [this,
         blade  = std::move(b0),
         target = std::move(t0),
         dir, step, userSpan, tolerance, opts]() -> std::vector<SliceLayer>
        {
            SliceProgress pr;
            pr.report = [this](int cur, int tot, const char* stage) {
                emit sliceProgressChanged(cur, tot, QString::fromUtf8(stage ? stage : ""));
            };
            pr.isCancelled = [this]() {
                return sliceCancelFlag.load(std::memory_order_relaxed);
            };
            return sliceThinPlateAlongDirection(blade, target, dir, step, userSpan, tolerance, &pr, opts);
        });

    sliceWatcher->setFuture(future);
}

void MainWindow::onCancelSlice()
{
    if (!slicing) return;
    sliceCancelFlag.store(true, std::memory_order_relaxed);
    cancelSliceButton->setEnabled(false);
    statusLabel->setText("正在取消…（等待当前并发层退出）");
}

void MainWindow::onSliceProgressChanged(int current, int total, const QString &stage)
{
    if (!slicing || total <= 0) return;

    const int pct = qBound(0, int(100.0 * double(current) / double(total)), 100);
    progressBar->setValue(pct);

    const QString stageCn = (stage == QLatin1String("grid"))
                                ? QStringLiteral("构建 CSR 索引与伪法向")
                                : QStringLiteral("并发切片与孔轮廓提取");
    sliceResultLabel->setText(QString("%1  %2 / %3").arg(stageCn).arg(current).arg(total));
}

void MainWindow::onSliceFinished()
{
    const bool wasCancelled = sliceCancelFlag.load(std::memory_order_relaxed);
    setSlicingUiBusy(false);

    std::vector<SliceLayer> result = sliceWatcher->result();
    if (wasCancelled) {
        progressBar->setValue(0);
        sliceResultLabel->setText("切片已取消");
        statusLabel->setText("切片已取消，原有结果未改动。");
        return;
    }

    sliceLayers = std::move(result);

    int nonEmpty = 0, totalOuter = 0, totalHoles = 0;
    for (const auto& L : sliceLayers) {
        if (!L.triangles.empty()) ++nonEmpty;
        totalOuter += L.outerCount();
        totalHoles += L.holeCount();
    }

    if (glWidget) {
        glWidget->setSlices(sliceLayers);
        // 切片完成后自动切到“仅看切片”干净视图，避免底模叠影干扰
        onApplyDisplayPreset(1);
    }
    updateLayerSliderRange();

    progressBar->setValue(100);
    statusLabel->setText(QString("切片完成：总层 %1（非空 %2）| 累计外环 %3 | 累计孔 %4")
                             .arg(sliceLayers.size()).arg(nonEmpty).arg(totalOuter).arg(totalHoles));
    sliceResultLabel->setText(QString("完成：%1 层（非空 %2）\n累计外环 %3 | 累计孔 %4")
                                  .arg(sliceLayers.size()).arg(nonEmpty).arg(totalOuter).arg(totalHoles));
}

void MainWindow::updateLayerSliderRange()
{
    const int n = static_cast<int>(sliceLayers.size());
    if (n <= 0) {
        layerSlider->setEnabled(false);
        prevLayerBtn->setEnabled(false);
        nextLayerBtn->setEnabled(false);
        layerSlider->setRange(-1, -1);
        layerSlider->setValue(-1);
        layerInfoLabel->setText("预览层：无切片结果");
        return;
    }
    layerSlider->setEnabled(true);
    prevLayerBtn->setEnabled(true);
    nextLayerBtn->setEnabled(true);
    layerSlider->setRange(-1, n - 1);
    layerSlider->setValue(0); // 默认停在第 0 层方便直接审阅单层孔阵
    onLayerSliderChanged(0);
}

void MainWindow::onLayerSliderChanged(int value)
{
    if (glWidget) glWidget->setPreviewLayer(value);

    const int n = static_cast<int>(sliceLayers.size());
    prevLayerBtn->setEnabled(n > 0 && value > -1);
    nextLayerBtn->setEnabled(n > 0 && value < n - 1);

    if (value < 0 || value >= n) {
        layerInfoLabel->setText(QString("预览模式：全部 %1 层叠加").arg(n));
    } else {
        const SliceLayer& L = sliceLayers[value];
        layerInfoLabel->setText(QString("当前层：L%1 / L%2  (Z = %3 mm)\n面片 %4  |  外环 %5  |  孔 %6")
                                    .arg(value).arg(n - 1)
                                    .arg(L.z, 0, 'f', 2)
                                    .arg(L.triangles.size())
                                    .arg(L.outerCount())
                                    .arg(L.holeCount()));
    }
}

void MainWindow::onPrevLayer()
{
    if (layerSlider->value() > layerSlider->minimum()) {
        layerSlider->setValue(layerSlider->value() - 1);
    }
}

void MainWindow::onNextLayer()
{
    if (layerSlider->value() < layerSlider->maximum()) {
        layerSlider->setValue(layerSlider->value() + 1);
    }
}

void MainWindow::onApplyDisplayPreset(int preset)
{
    // 0=仅看原始模型, 1=仅看切片与轮廓, 2=叠加对比
    const bool t = (preset == 0 || preset == 2);
    const bool b = (preset == 0);
    const bool s = (preset == 1 || preset == 2);
    const bool c = (preset == 1 || preset == 2);

    showTargetChk->setChecked(t);
    showBladeChk->setChecked(b);
    showSlicesChk->setChecked(s);
    showContoursChk->setChecked(c);
    onViewOptionsChanged();
}

void MainWindow::onViewOptionsChanged()
{
    if (!glWidget) return;
    glWidget->setShowTarget(showTargetChk->isChecked());
    glWidget->setShowBlade(showBladeChk->isChecked());
    glWidget->setShowSlices(showSlicesChk->isChecked());
    glWidget->setShowContours(showContoursChk->isChecked());
    glWidget->setWireframe(wireframeChk->isChecked());
    glWidget->setShowGrid(showGridChk->isChecked());
}

void MainWindow::onSaveViewportPng()
{
    const QString stamp  = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    const QString prefix = targetBaseName.isEmpty() ? QStringLiteral("slice_preview") : targetBaseName;
    const QString defName = QString("%1/%2_%3.png").arg(defaultExportDir(), prefix, stamp);
    const QString path = QFileDialog::getSaveFileName(this, "保存 3D 视口高清截图", defName, "PNG 图像 (*.png)");
    if (path.isEmpty()) return;

    if (glWidget && glWidget->saveScreenshot(path)) {
        statusLabel->setText("已保存视口截图: " + path);
    } else {
        QMessageBox::warning(this, "保存失败", "无法导出 PNG 截图，请检查保存路径权限。");
    }
}

void MainWindow::setSlicingUiBusy(bool busy)
{
    slicing = busy;
    if (sliceButton)        sliceButton->setEnabled(!busy);
    if (cancelSliceButton)  { cancelSliceButton->setVisible(busy); cancelSliceButton->setEnabled(busy); }
    if (progressBar)        progressBar->setVisible(busy);
    if (importTargetButton) importTargetButton->setEnabled(!busy);
    if (importBladeButton)  importBladeButton->setEnabled(!busy);
    if (autoBladeButton)    autoBladeButton->setEnabled(!busy);
    if (saveBladeButton)    saveBladeButton->setEnabled(!busy);
    if (repairMeshButton)   repairMeshButton->setEnabled(!busy);
    if (alignButton)        alignButton->setEnabled(!busy);
    if (exportAllButton)     exportAllButton->setEnabled(!busy);
    if (exportCsvButton)     exportCsvButton->setEnabled(!busy);
    if (sendToPlannerButton) sendToPlannerButton->setEnabled(!busy);
}

void MainWindow::waitSliceIfRunning()
{
    if (sliceWatcher && sliceWatcher->isRunning()) {
        sliceCancelFlag.store(true, std::memory_order_relaxed);
        sliceWatcher->waitForFinished();
    }
}

MainWindow::~MainWindow()
{
    waitSliceIfRunning();
}

void MainWindow::closeEvent(QCloseEvent *e)
{
    waitSliceIfRunning();
    QMainWindow::closeEvent(e);
}

void MainWindow::onExportAllSlicesStl()
{
    if (sliceLayers.empty()) {
        QMessageBox::information(this, "提示", "请先执行切片。");
        return;
    }
    const QString dir = QFileDialog::getExistingDirectory(this, "选择切片 STL 导出目录", defaultExportDir());
    if (dir.isEmpty()) return;

    // 自动按模型名 + 实时时间戳创建独立子目录：
    // 1) 彻底避免 Windows 覆盖同名文件时保留旧“创建日期”（NTFS Tunneling）
    // 2) 避免覆盖之前满意的切片结果
    const QString stamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    const QString prefix = targetBaseName.isEmpty() ? QStringLiteral("slices") : targetBaseName;
    const QString subDir = QString("%1/%2_slices_%3").arg(dir, prefix, stamp);
    if (!QDir().mkpath(subDir)) {
        QMessageBox::warning(this, "导出失败", "无法创建导出子目录：\n" + subDir);
        return;
    }

    const QVector3D unifiedShift(0.0f, 0.0f, 0.0f);
    int exported = 0, skippedEmpty = 0, failed = 0;
    for (int i = 0; i < static_cast<int>(sliceLayers.size()); ++i) {
        const auto& tris = sliceLayers[i].triangles;
        if (tris.empty()) { ++skippedEmpty; continue; }

        const QString file = QString("%1/slice_layer_%2.stl").arg(subDir).arg(i, 3, 10, QChar('0'));
        std::size_t removed = 0;
        const bool ok = saveTrianglesToStlWithShift(
            file, tris, unifiedShift,
            /*doubleSided=*/false, /*disableFilter=*/true,
            1e-18, 1e-18, &removed);
        if (ok) ++exported;
        else    ++failed;
    }

    QString msg = QString("成功导出 %1 个非空层（跳过空层 %2").arg(exported).arg(skippedEmpty);
    if (failed > 0) msg += QString("，失败 %1").arg(failed);
    msg += QString("）。\n所有切片层已保持统一世界坐标系对齐。\n\n输出目录：\n%1").arg(subDir);
    QMessageBox::information(this, "导出完成", msg);
    statusLabel->setText("已导出切片 STL 至: " + subDir);
}

void MainWindow::onExportContoursCsv()
{
    if (sliceLayers.empty()) {
        QMessageBox::information(this, "提示", "请先执行切片。");
        return;
    }
    const QString dir = QFileDialog::getExistingDirectory(this, "选择轮廓 CSV 导出目录", defaultExportDir());
    if (dir.isEmpty()) return;

    const QString stamp  = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    const QString prefix = targetBaseName.isEmpty() ? QStringLiteral("slice") : targetBaseName;
    const QString sumPath = QString("%1/%2_%3_contours_summary.csv").arg(dir, prefix, stamp);
    const QString ptsPath = QString("%1/%2_%3_contours_points.csv").arg(dir, prefix, stamp);
    if (exportLayerContoursCsv(sumPath, ptsPath, sliceLayers)) {
        QMessageBox::information(this, "导出完成",
                                 QString("轮廓统计与顶点已导出：\n%1\n%2").arg(sumPath, ptsPath));
        statusLabel->setText("已导出轮廓 CSV 至: " + dir);
    } else {
        QMessageBox::warning(this, "导出失败", "无法写入 CSV 文件，请检查目录权限。");
    }
}

void MainWindow::onSendToPathPlanner()
{
    if (sliceLayers.empty()) {
        QMessageBox::information(this, "提示", "请先执行曲面切片，再将切片层送入路径规划与栅格化平台。");
        return;
    }

    int idx = layerSlider ? layerSlider->value() : 0;
    if (idx < 0 || idx >= static_cast<int>(sliceLayers.size())) {
        // 默认选取第一个非空层
        idx = 0;
        for (int i = 0; i < static_cast<int>(sliceLayers.size()); ++i) {
            if (!sliceLayers[i].triangles.empty()) { idx = i; break; }
        }
    }
    if (sliceLayers[idx].triangles.empty()) {
        QMessageBox::warning(this, "提示", QString("当前第 L%1 层为空，请先用滑块切换至非空切片层。").arg(idx));
        return;
    }

    const QString handoffDir = defaultExportDir() + "/handoff";
    QDir().mkpath(handoffDir);
    const QString stamp  = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    const QString prefix = targetBaseName.isEmpty() ? QStringLiteral("slice") : targetBaseName;
    const QString layerFile = QString("%1/%2_L%3_%4.stl")
                                  .arg(handoffDir, prefix)
                                  .arg(idx, 3, 10, QChar('0'))
                                  .arg(stamp);

    std::size_t removed = 0;
    if (!saveTrianglesToStlWithShift(layerFile, sliceLayers[idx].triangles,
                                     QVector3D(0.0f, 0.0f, 0.0f), false, true,
                                     1e-18, 1e-18, &removed)) {
        QMessageBox::warning(this, "联动失败", "无法写出临时衔接 STL 文件：\n" + layerFile);
        return;
    }

    QString plannerExe = findConformalPlannerExecutable();
    if (plannerExe.isEmpty() || !QFileInfo::exists(plannerExe)) {
        QMessageBox::warning(this, "未找到路径规划程序",
                             "未能自动定位 Conformal Planner 可执行文件（可将两套仓库并排放置编译，或设置环境变量 CONFORMAL_PLANNER_EXE）。\n\n当前切片层已保存至:\n" + layerFile);
        return;
    }

    if (QProcess::startDetached(plannerExe, {layerFile}, QFileInfo(plannerExe).absolutePath())) {
        statusLabel->setText(QString("已将第 L%1 层送入 Conformal Planner：%2").arg(idx).arg(layerFile));
    } else {
        QMessageBox::warning(this, "启动失败", "无法启动 Conformal Planner 进程，请检查程序路径。");
    }
}
