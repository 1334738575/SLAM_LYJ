cmake_minimum_required(VERSION 3.21)
project(SLAM_LYJ_Bin LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)

option(SLAM_LYJ_BUILD_LEGACY "Build the original CUDA, Ceres and Python examples" OFF)
include(cmake/packagePath.txt)
include(cmake/Modules.cmake)
if(MSVC)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Zi")
    add_link_options(/DEBUG)
endif()

if(NOT SLAM_LYJ_BUILD_LEGACY)
    include(config/Reconstruction.cmake)
    return()
endif()

option(USE_BOOST "Enable Boost serialization" OFF)
option(USE_OLD_SHADER "Use precompiled shaders" ON)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(Vulkan REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)
find_package(Glfw)
find_package(glm REQUIRED)

slam_module(CUDA CUDA_LYJ SLAM_LYJ_CUDA)
slam_module(COMMON COMMON_LYJ SLAM_LYJ_COMMON)
slam_module(OPTIMIZE OPTIMIZE_LYJ SLAM_LYJ_optimize)
slam_module(PATHPLAN PATH_PLAN_LYJ SLAM_LYJ_pathplan)
slam_module(VULKAN Vulkan_LYJ SLAM_LYJ_vulkan)
slam_module(IMAGEPROCESS ImageProcess_LYJ ImageProcess_LYJ)
slam_module(SRC SLAM_LYJ_src SLAM_LYJ_src)
slam_module(QT QT_LYJ SLAM_LYJ_qt)

add_subdirectory(PY_3DGS)

add_executable(${PROJECT_NAME} example/main.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE
    ${OpenCV_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${VULKAN_INCLUDE_DIRS}
    ${GLFW_INCLUDE_DIRS} ${GLM_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PRIVATE
    ${OpenCV_LIBS} ${VULKAN_LIBRARIES} ${GLFW_LIBRARIES} Ceres::ceres
    CUDA_LYJ OPTIMIZE_LYJ COMMON_LYJ PATH_PLAN_LYJ Vulkan_LYJ ImageProcess_LYJ QT_LYJ SLAM_LYJ_src)
set_target_properties(${PROJECT_NAME} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/Output"
    VS_DEBUGGER_ENVIRONMENT "PATH=${SLAM_LYJ_LEGACY_BIN_DIRS};%PATH%")
