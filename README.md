# STL Slicer — Non-Planar Conformal Slicing Kernel & Qt6/OpenGL Platform
### 复杂带孔曲面跟随切片几何内核与桌面软件平台

[![CI](https://github.com/yyykkk567-wq/stlslicer/actions/workflows/ci.yml/badge.svg)](https://github.com/yyykkk567-wq/stlslicer/actions/workflows/ci.yml)
[![Standard](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/17)
[![Framework](https://img.shields.io/badge/Qt-6.x-41CD52?logo=qt)](https://www.qt.io/)
[![Graphics](https://img.shields.io/badge/OpenGL-3.3%2B%20GLSL-5586A4?logo=opengl)](https://www.opengl.org/)
[![Build](https://img.shields.io/badge/CMake-3.16%2B-064F8C?logo=cmake)](https://cmake.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

**[English](#overview) | [中文说明](#项目简介)**

![STL Slicer Overview](./docs/images/hero_slicer_overview.png)

---

## Overview

**STL Slicer** is a from-scratch **C++17 / Qt6 / OpenGL** computational geometry kernel and desktop application designed for **non-planar conformal slicing of perforated freeform thin-shell structures** in micro-droplet jetting and multi-axis conformal additive manufacturing.

Unlike conventional planar slicers that produce severe stair-stepping artifacts and sever continuous surface features on curved shells, **STL Slicer** adopts a decoupled **Tool-Surface vs. Target-Solid** architecture. It automatically synthesizes curvature-preserving hole-inpainted conformal blades (`Δ²Z = 0`), evaluates exact signed distance fields (SDF) via an angle-weighted pseudo-normal **Flat CSR `UniformGrid`**, and extracts watertight, **T-junction-free** curved layers with hundreds of sub-millimeter micro-holes in **< 100 ms**.

### Key Technical Highlights

- **Mesh Topology Reconstruction & Repair (`mesh_repair`)**
  - Strict byte-length validated binary & ASCII STL parser (`stlreader`).
  - Exact triangle-area second-moment **Jacobi PCA** minimum-thickness axis estimation—resolving normal-averaging failure on perforated shells where hole sidewall area exceeds 50%.
  - **1 μm spatial-hash vertex welding** + **manifold-edge BFS** + **signed-volume** outward normal unification (reconstructs 464 closed boundary loops on a 17,320-triangle perforated shell in **54 ms**).
- **Two-Pass Flat CSR `UniformGrid` & Angle-Weighted Pseudo-Normal SDF (`slicer`)**
  - Two-pass prefix-sum **Compressed Sparse Row (CSR)** contiguous spatial index (`cellStart` + `cellTris`), eliminating nested heap allocations and maximizing CPU L1/L2 cache locality.
  - Precomputed face/edge/vertex **angle-weighted pseudo-normals** (Bærentzen & Aanæs), eliminating inside/outside SDF sign ambiguity along sharp hole rims.
  - Shell-layer lower-bound pruning + **`O(1)` versioned timestamp deduplication (`triStamp`)** (zero `memset` overhead) + configurable C++17 atomic work-stealing multithreading (`SliceOptions::numThreads`, **16.2× speedup**: `7.40 s → 0.46 s`).
- **T-Junction-Free Conformal Clipping & Matrix-Free CG Biharmonic Auto-Blade (`slicer`, `mesh_utils`)**
  - Coordinated pre-refinement + **Red-Green conforming local subdivision** + shared-edge cached **Marching Triangles** zero-isosurface clipping + mid-layer sampling, eliminating T-junction cracks and missing micro-holes.
  - Single-model **Matrix-Free Conjugate Gradient (CG) biharmonic energy minimization (`min 0.5 ||Δ_h Z||²`, 13-point finite-difference stencil)** envelope height-field inpainting that automatically generates smooth, hole-free conformal tool surfaces in **~3–8 ms**—eliminating large-hole harmonic sag (**99.5% RMSE reduction** on a 16 mm hole, thickness estimation error `≤ 0.02 mm`).
- **Qt6 / OpenGL Visualization & 1 GUI + 5 CLI Toolchain**
  - Custom GLSL Blinn-Phong shader + static VBO batching + 4× MSAA 3D viewport (`glwidget`).
  - 2D ray-casting parity contour nesting (`outer` boundary vs. interior `hole` classification), unified world-coordinate STL/CSV export, and one-click process handoff to **[Conformal Planner](https://github.com/yyykkk567-wq/conformal-planner)**.

![Core Computational Geometry Algorithms](./docs/images/slicer_algorithms.png)

---

## System Architecture

```mermaid
flowchart LR
    A["Input STL Mesh\n(Binary / ASCII)"] --> B["Topology Repair & PCA\n1 μm Weld · BFS Normals · Jacobi PCA"]
    B --> C["Auto-Conformal Blade\nBiharmonic Inpainting (Δ²Z = 0)"]
    B --> D["Flat CSR UniformGrid\nAngle-Weighted Pseudo-Normal SDF"]
    C --> E["Conformal Layer Slicing\nRed-Green Subdiv + Marching Triangles"]
    D --> E
    E --> F["Contour & Hole Nesting\n2D Ray-Casting Parity"]
    F --> G["Outputs & Handoff\nQt6/OpenGL GUI · World-Frame STL/CSV"]
```

### Repository Structure

| Target / Module | Source Files | Description |
| :--- | :--- | :--- |
| **`slicer_core`** (Static Lib) | `stlreader.*`, `mesh_utils.*`, `mesh_repair.*`, `slicer.*`, `stl_exporter.*` | Core C++17 computational geometry, CSR spatial indexing, topology repair, Biharmonic auto-blade, and adaptive conformal slicing engine |
| **`stlslicer`** (GUI App) | `main.cpp`, `mainwindow.*`, `glwidget.*` | Interactive Qt6 + OpenGL 3.3+ desktop platform with multi-layer inspection, repair diagnostics, and downstream planner handoff |
| **`test_slice`** (CLI) | `test_slice.cpp` | Command-line conformal slicing benchmark & batch STL/CSV exporter |
| **`extract_tool`** (CLI) | `extract_tool.cpp` | Standalone Biharmonic (`Δ²Z = 0`) hole-inpainted conformal blade generator |
| **`make_blade`** (CLI) | `make_blade.cpp` | PCA-aligned full-model reference blade builder |
| **`mesh_tool`** (CLI) | `mesh_tool.cpp` | Mesh topology diagnostics, boundary loop detector, and BFS normal repair CLI |
| **`section_tool`** (CLI) | `section_tool.cpp` | Planar cross-section contour & hole nesting analyzer |
| **`test_models/`** | `generality_suite/*.stl` | 5 synthetic multi-geometry benchmark pairs (tilted saddle, dome, cylinder tile, corrupted wavy shell, variable-thickness wedge) |

---

## Build & Quick Start

### Prerequisites
- **Compiler**: C++17 compatible (`GCC 9+`, `Clang 10+`, `MinGW-w64 11+`, or `MSVC 2019+`)
- **CMake**: `>= 3.16` (Ninja recommended)
- **Qt**: `Qt 6.x` (`Core`, `Gui`, `Widgets`, `OpenGL`, `OpenGLWidgets`, `Concurrent`)

### Build Instructions

```bash
# Configure & build all 6 targets (1 GUI + 5 CLI tools)
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

*(On Windows with Qt installed in a custom path, pass `-DCMAKE_PREFIX_PATH="C:/Qt/6.x.x/mingw_64"`.)*

### Run GUI & CLI Benchmarks

```bash
# Launch interactive Qt6/OpenGL desktop application
./build/stlslicer

# Run adaptive conformal slicing benchmark (defaults to 35-deg tilted 9-hole saddle)
./build/test_slice

# Slice using single-model Biharmonic auto-generated conformal blade + export STL/CSV
./build/test_slice "test_models/generality_suite/02_球冠穹顶薄壳_5圆孔_模型.stl" auto 0.3 1.8 0.3 export contours

# Diagnose & repair mesh with 40% corrupted normals
./build/mesh_tool "test_models/generality_suite/04_法向损坏波纹壳_3圆孔_模型.stl" repaired_wavy.stl
```

---

## 项目简介

**STL Slicer** 是一套基于标准 **C++17 / Qt6 / OpenGL** 从零手写实现的**复杂带孔自由曲面跟随切片几何内核与桌面软件平台**，面向微滴喷射打印与多轴共形增材制造场景，不依赖任何重型黑盒商业几何内核。

针对传统平面切片在带孔薄壳曲面上严重的台阶效应与特征断裂问题，本项目采用**“共形刀具曲面 — 目标实体模型”解耦架构**，集成了网格拓扑修复、二阶矩 PCA 定向、双调和方程自动制刀、扁平 CSR 空间加速与无 T-junction 自适应裁剪算法，支持将任意单层曲面切片一键送入下游共形路径规划与栅格化引擎（**[Conformal Planner](https://github.com/yyykkk567-wq/conformal-planner)**）。

### 核心算法与工程亮点

1. **网格预处理与拓扑修复内核（`mesh_repair`）**
   - 实现严格字节数校验的二进制/ASCII 双格式 STL 解析；
   - 提出**精确三角形面积二阶矩 Jacobi PCA** 最小厚度主轴定向，彻底解决多孔薄壳侧壁面积占比 `> 50%` 时传统面积加权法向失效的问题；
   - 实现 **1 μm 空间哈希顶点焊接** + **流形边 BFS 传播** + **有符号体积外向法向统一**，消除传统主方向点积法底面法向误翻问题。
2. **两遍压缩扁平 CSR `UniformGrid` 与角度加权伪法向 SDF（`slicer`）**
   - 构建仅含 `cellStart` 与 `cellTris` 两块连续内存的扁平 CSR 空间索引，最大化 CPU 缓存行命中率；
   - 预计算面/边/顶点**内角加权伪法向（Angle-Weighted Pseudo-Normals）**，根除孔边尖锐折角处的内外符号歧义；
   - 结合纯外壳层距离下界剪枝、**`triStamp` 免 `memset` 时间戳 `O(1)` 判重**与可配线程数（`SliceOptions::numThreads`）的 C++17 原子任务窃取多核并发，快速模式由 **7.40 s 提速至 0.46 s（16.2 倍）**。
3. **无 T-junction 协调细分裁剪与无矩阵 CG 双调和自动共形制刀（`slicer`、`mesh_utils`）**
   - 提出**协调预细化 + 边界 Red-Green 局部加密 + 共享边哈希缓存 Marching Triangles 零等值面裁剪 + 半层中面采样**，彻底消除粗刀片漏孔、T-junction 悬空裂缝与顶底面弦高缺口；
   - 研发基于包络高度场与 **无矩阵共轭梯度（Matrix-Free CG）双调和极小化（`min 0.5 ||Δ_h Z||²`，13 点差分）** 保曲率补洞的单模型自动共形制刀算法（**~3–8 ms** 收敛，彻底消除大孔拉普拉斯塌陷，16 mm 大孔 **RMSE 降幅 99.5%**，壁厚自动估算精度 `≤ 0.02 mm`）。
4. **跨几何通用压测指标（`test_models/generality_suite`）**

| 测试几何模型 | 面片数 | 理论特征 | 自适应切片耗时 (6 层) | 每层外环 / 检出内孔 |
| :--- | :---: | :---: | :---: | :---: |
| `01_倾斜双曲马鞍面_9圆孔` | 18,864 | 35° 大倾角双曲率 + 9 圆孔 | **91 ms** | `outer = 1`, `holes = 9` |
| `02_球冠穹顶薄壳_5圆孔` | 16,096 | 球面穹顶薄壳 + 5 圆孔 | **84 ms** | `outer = 1`, `holes = 5` |
| `03_圆柱弧面瓦片_4矩形槽孔` | 13,360 | 柱面瓦片 + 4 尖角矩形槽孔 | **72 ms** | `outer = 1`, `holes = 4` |
| `04_法向损坏波纹壳_3圆孔` | 10,688 | 40% 随机翻转坏法向 + 波纹壳 | **68 ms** | `outer = 1`, `holes = 3` |
| `05_变壁厚楔形曲面_1中心孔` | 11,696 | 渐变壁厚逐层消隐验证 | **76 ms** | 逐层精确过渡 |

---

## License

Released under the [MIT License](./LICENSE). Copyright (c) 2026 Feiyang You (游飞扬).
