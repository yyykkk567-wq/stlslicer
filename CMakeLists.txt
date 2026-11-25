cmake_minimum_required(VERSION 3.16)

project(stlslicer VERSION 0.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 自动处理 Qt MOC/RCC（界面为纯代码布局，关闭未使用的 AUTOUIC）
set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# 查找 Qt6 组件、OpenGL 与跨平台线程库
find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Concurrent)
find_package(OpenGL REQUIRED)
find_package(Threads REQUIRED)

# 公共核心几何与切片库（GUI 与所有 CLI 工具共用，避免代码重复编译）
add_library(slicer_core STATIC
    stlreader.cpp
    stlreader.h
    mesh_utils.cpp
    mesh_utils.h
    mesh_repair.cpp
    mesh_repair.h
    slicer.cpp
    slicer.h
    stl_exporter.cpp
    stl_exporter.h
)
target_link_libraries(slicer_core PUBLIC Qt6::Core Qt6::Gui Threads::Threads)

# GUI 主程序
qt_add_executable(stlslicer MANUAL_FINALIZATION
    main.cpp
    mainwindow.cpp
    mainwindow.h
    glwidget.cpp
    glwidget.h
)
target_link_libraries(stlslicer PUBLIC
    slicer_core
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    Qt6::Concurrent
    OpenGL::GL
)
set_target_properties(stlslicer PROPERTIES
    WIN32_EXECUTABLE TRUE
)

include(GNUInstallDirs)
install(TARGETS stlslicer
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

# CLI 1: 切片测试与批量验证
qt_add_executable(test_slice MANUAL_FINALIZATION
    test_slice.cpp
)
target_link_libraries(test_slice PUBLIC slicer_core)

# CLI 2: 从目标模型提取顶面刀具
qt_add_executable(extract_tool MANUAL_FINALIZATION
    extract_tool.cpp
)
target_link_libraries(extract_tool PUBLIC slicer_core)

# CLI 3: 制作完整目标刀片副本
qt_add_executable(make_blade MANUAL_FINALIZATION
    make_blade.cpp
)
target_link_libraries(make_blade PUBLIC slicer_core)

# CLI 4: 网格质量分析与拓扑修复
qt_add_executable(mesh_tool MANUAL_FINALIZATION
    mesh_tool.cpp
)
target_link_libraries(mesh_tool PUBLIC slicer_core)

# CLI 5: 截面求交轮廓与孔特征提取
qt_add_executable(section_tool MANUAL_FINALIZATION
    section_tool.cpp
)
target_link_libraries(section_tool PUBLIC slicer_core)

qt_finalize_executable(stlslicer)
qt_finalize_executable(test_slice)
qt_finalize_executable(extract_tool)
qt_finalize_executable(make_blade)
qt_finalize_executable(mesh_tool)
qt_finalize_executable(section_tool)
