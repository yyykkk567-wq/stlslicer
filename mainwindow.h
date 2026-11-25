#pragma once

#include <QMainWindow>
#include <QFutureWatcher>
#include <QProgressBar>
#include <QString>
#include <atomic>
#include <vector>

#include "stlreader.h"
#include "slicer.h"
#include "stl_exporter.h"

class QPushButton;
class QDoubleSpinBox;
class QLabel;
class QComboBox;
class QCheckBox;
class QSpinBox;
class QSlider;
class QCloseEvent;
class GLWidget;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

signals:
    void sliceProgressChanged(int current, int total, const QString &stage);

private slots:
    void onImportTargetModel();
    void onImportBladeModel();
    void onGenerateAutoBlade();
    void onSaveBladeStl();
    void onRepairTargetMesh();
    void onAlignOnly();
    void onSlice();
    void onCancelSlice();
    void onExportAllSlicesStl();
    void onExportContoursCsv();
    void onSendToPathPlanner();
    void onSaveViewportPng();

    void onLayerSliderChanged(int value);
    void onPrevLayer();
    void onNextLayer();
    void onViewOptionsChanged();
    void onApplyDisplayPreset(int preset);
    void onSliceModeChanged(int index);

    void onSliceProgressChanged(int current, int total, const QString &stage);
    void onSliceFinished();

protected:
    void closeEvent(QCloseEvent *e) override;

private:
    // 模型导入与修复
    QPushButton *importTargetButton = nullptr;
    QPushButton *importBladeButton  = nullptr;
    QPushButton *autoBladeButton    = nullptr;
    QPushButton *saveBladeButton    = nullptr;
    QPushButton *repairMeshButton   = nullptr;
    QLabel      *targetInfoLabel    = nullptr;
    QLabel      *bladeInfoLabel     = nullptr;

    // 对齐控制
    QComboBox   *alignModeCombo     = nullptr;
    QPushButton *alignButton        = nullptr;

    // 切片参数（类型安全数值输入框）
    QDoubleSpinBox *layerHeightSpin    = nullptr;
    QDoubleSpinBox *thicknessSpin      = nullptr;
    QDoubleSpinBox *toleranceSpin      = nullptr;
    QComboBox      *sliceModeCombo     = nullptr;
    QSpinBox       *subdivDepthSpin    = nullptr;
    QCheckBox      *extractContoursChk = nullptr;

    // 执行与导出
    QPushButton  *sliceButton       = nullptr;
    QPushButton  *cancelSliceButton = nullptr;
    QPushButton  *exportAllButton      = nullptr;
    QPushButton  *exportCsvButton      = nullptr;
    QPushButton  *sendToPlannerButton  = nullptr;
    QLabel       *sliceResultLabel     = nullptr;
    QProgressBar *progressBar       = nullptr;

    // 视图与逐层预览
    QCheckBox   *showTargetChk      = nullptr;
    QCheckBox   *showBladeChk       = nullptr;
    QCheckBox   *showSlicesChk      = nullptr;
    QCheckBox   *showContoursChk    = nullptr;
    QCheckBox   *wireframeChk       = nullptr;
    QCheckBox   *showGridChk        = nullptr;
    QSlider     *layerSlider        = nullptr;
    QPushButton *prevLayerBtn       = nullptr;
    QPushButton *nextLayerBtn       = nullptr;
    QLabel      *layerInfoLabel     = nullptr;

    QLabel      *statusLabel        = nullptr;
    GLWidget    *glWidget           = nullptr;

    // 数据与会话状态
    std::vector<Triangle>   targetTriangles;
    std::vector<Triangle>   bladeTriangles;
    std::vector<Triangle>   alignedTarget;
    std::vector<Triangle>   alignedBlade;
    std::vector<SliceLayer> sliceLayers;
    QString                 targetBaseName;

    // 后台切片任务
    QFutureWatcher<std::vector<SliceLayer>> *sliceWatcher = nullptr;
    std::atomic<bool> sliceCancelFlag{false};
    bool slicing = false;

    void setupUi();
    void refreshSceneDisplay();
    void updateLayerSliderRange();
    void setSlicingUiBusy(bool busy);
    void waitSliceIfRunning();
};
