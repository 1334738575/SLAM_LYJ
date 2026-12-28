# SLAM_LYJ

默认构建采用 codex7 的稀疏重建流程。命令行、Qt 界面和 C++ 调用方共用子模块中的算法。

| 子模块 | 主要职责 |
| --- | --- |
| SLAM_LYJ_COMMON | 相机、位姿、三角化、RANSAC、网格、线程池及基础文件读写 |
| ImageProcess_LYJ | 图像与标定加载、鱼眼视图、特征提取、帧对生成、匹配与对应图 |
| SLAM_LYJ_optimize | 稀疏求解器、优化因子、位姿和地图点优化、纹理网格优化 |
| SLAM_LYJ_src | 单目和多鱼眼流水线、阶段调度、重建结果读写及命令行入口 |
| SLAM_LYJ_qt | 匹配查看器、重建可视化、FastSFM Studio |

## Windows 构建

根目录的 CMakeLists.txt 加载 [cmake/packagePath.txt](cmake/packagePath.txt)。第三方包根目录由 `SLAM_LYJ_DEPS_DIR` 指定，默认使用仓库的 `dependencies`，本机也支持相邻的 `../codex7/external`。Qt、GLFW、GLM、MKL 和 OpenMP 的查找位置也在该文件维护。首次配置可用 `-D` 覆盖路径。

[CMakePresets.json](CMakePresets.json) 提供 Visual Studio 2022 x64 和 Unix Makefiles 预设，需要 CMake 3.21 或更高版本。配置、构建和测试命令共用预设名，默认构建 Release，并行任务数为 2。

| 预设 | 用途 | 构建目录 | 需要先安装的 SDK |
| --- | --- | --- | --- |
| `cpu` | CPU 源码构建 | `build/dll` | 无 |
| `cpu-ai` | CPU 源码构建并启用 ALIKED Vulkan 特征提取与引导匹配 | `build/dll-ai` | Vulkan SDK（含 `glslc`） |
| `python` | CPU、Python 扩展和嵌入式解释器 | `build/python` | 无 |
| `full` | 源码构建各模块，启用 Qt、Vulkan、四个模型、SiftGPU、PoseLib 和 MKL | `build/dllfull` | 无 |
| `prebuilt` | 复用完整加速版的 SLAM 模块，源码构建四个模型 | `build/sdk-check` | `full` 生成的 `build/sdk-full` |
| `studio` | 复用 CPU 版的五个模块，单独编译 Qt 模块 | `build/mixed` | `cpu` 生成的 `build/sdk` |
| `studio-ai` | 复用 CPU AI 版的模块，单独编译带 ALIKED 选项的 Qt 模块 | `build/mixed-ai` | Vulkan SDK、`cpu-ai` 生成的 `build/sdk-ai` |
| `macos` | macOS 必需 Vulkan，启用 Qt Studio、投影器、ORB 匹配和四个模型 | `build/macos` | Homebrew 的 Vulkan/MoltenVK 与 Qt 5 |

在仓库根目录运行以下命令构建 CPU 版，并将 SDK 安装到 `build/sdk`。

```powershell
cmake --list-presets
cmake --preset cpu
cmake --build --preset cpu
ctest --preset cpu
cmake --install build/dll --config Release
```

在 `cacheVariables` 中编辑选项。`base` 存放共用选项，`windows` 指定生成器和架构，`prebuilt` 继承 `full` 的算法配置，`studio` 继承 `cpu`。修改 JSON 后重新执行对应的 `cmake --preset` 和 `cmake --build --preset` 命令。

各模块生成独立的 DLL 和导入库。安装目录中的 `bin`、`lib`、`include` 和 `lib/cmake` 分别保存运行库、导入库、模块头文件和 CMake 包。应用程序从构建目录的 `bin/Release` 运行。

### 按模块选择源码或预编译库

在 JSON 中将对应的 `*_FROM_SOURCE` 设为 `true` 可从源码增量编译，设为 `false` 可加载预编译动态库。硬件模块在相应后端启用时参与构建。

命令行可覆盖同名预设项。例如，`cmake --preset prebuilt -DSLAM_LYJ_IMAGEPROCESS_FROM_SOURCE=ON` 只将图像处理模块切换为源码编译。再次执行 `cmake --preset prebuilt` 会恢复 JSON 中该项的值。

| 模块目标 | 从源码编译的开关 |
| --- | --- |
| COMMON_LYJ | SLAM_LYJ_COMMON_FROM_SOURCE |
| ImageProcess_LYJ | SLAM_LYJ_IMAGEPROCESS_FROM_SOURCE |
| OPTIMIZE_LYJ | SLAM_LYJ_OPTIMIZE_FROM_SOURCE |
| SLAM_LYJ_src | SLAM_LYJ_SRC_FROM_SOURCE |
| PATH_PLAN_LYJ | SLAM_LYJ_PATHPLAN_FROM_SOURCE |
| Vulkan_LYJ | SLAM_LYJ_VULKAN_FROM_SOURCE |
| CUDA_LYJ | SLAM_LYJ_CUDA_FROM_SOURCE |
| QT_LYJ | SLAM_LYJ_QT_FROM_SOURCE |

`SLAM_LYJ_PREBUILT_DIR` 默认指向仓库根目录的 `install`，也可以指向一次完整构建的目录，或指定的安装前缀。单独指定某个模块时，使用对应的 CMake 包目录变量，例如 `-DCOMMON_LYJ_DIR=.../lib/cmake/COMMON_LYJ`。复用时选择相同的编译器、架构、配置和算法后端。

安装 `cpu` 版 SDK 后，可只构建 Qt 界面及其启动程序。

```powershell
cmake --preset studio
cmake --build --preset studio --target fastsfm_ui
.\build\mixed\bin\Release\fastsfm_ui.exe
```

`QT_LYJ` 统一负责图像匹配显示、三维查看器和交互界面，依赖流水线、优化、图像、公共、路径规划及已启用的硬件模块。启用 `SLAM_LYJ_BUILD_UI` 后，`fastsfm_ui` 调用 `QT_LYJ::runStudio`。各模块的 `example` 目录用于测试，`BUILD_TESTING=OFF` 可关闭集成构建的测试目标。

### 算法选项

默认使用 OpenCV SIFT、内置 PoselibLyj 和 Eigen。通过 CMake 选项启用其他后端。

| 选项 | 所需依赖 |
| --- | --- |
| SLAM_LYJ_WITH_SIFTGPU | SiftGPU、GLEW、OpenGL |
| SLAM_LYJ_USE_EXTERNAL_POSELIB | 已安装的 PoseLib |
| SLAM_LYJ_USE_MKL_PARDISO | oneMKL。使用 NuGet 包时可用 SLAM_LYJ_OPENMP_RUNTIME 指定 Intel OpenMP 的 libiomp5md.dll |
| SLAM_LYJ_USE_CHOLMOD | SuiteSparse CHOLMOD，与 MKL 二选一 |
| SLAM_LYJ_USE_VULKAN_PROJECTOR、SLAM_LYJ_WITH_VULKAN_ORB_MATCHER | Vulkan SDK（macOS 为 MoltenVK）、GLFW 和 GLM；macOS 上必需 |
| SLAM_LYJ_WITH_VULKAN_ALIKED | Vulkan SDK 和 glslc |
| SLAM_LYJ_ENABLE_CUDA | CUDA Toolkit 和 SLAM_LYJ_CUDA |
| SLAM_LYJ_BUILD_UI | Qt 5 或 Qt 6，生成 fastsfm_ui |

使用 `full` 构建并安装加速版，再用 `prebuilt` 验证 SDK。

```powershell
cmake --preset full
cmake --build --preset full
ctest --preset full
cmake --install build/dllfull --config Release

cmake --preset prebuilt
cmake --build --preset prebuilt
ctest --preset prebuilt
```

原工程示例可在独立构建目录中用 `SLAM_LYJ_BUILD_LEGACY=ON` 配置。

### 深度学习特征提取与匹配

[ImageProcess_LYJ/thirdParty/lightglue_vulkan](ImageProcess_LYJ/thirdParty/lightglue_vulkan) 包含 C++17 实现、公共头文件、GLSL、五份模型权重及其许可。`full` 和 `prebuilt` 都从这里编译模型动态库，用构建电脑上的 `glslc` 将着色器编译为 SPIR-V。`SLAM_LYJ_IMAGEPROCESS_FROM_SOURCE` 只控制图像处理模块本身。`cmake/packagePath.txt` 中的 `LGVK_MODEL_DIR` 可指定另一套同格式权重。

| 动态库 | 功能 | 源文件 |
| --- | --- | --- |
| SuperPointVulkan | SuperPoint 特征提取 | superpoint.cpp |
| LightGlueVulkan | 匹配 SuperPoint 特征 | lightglue.cpp |
| XFeatVulkan | XFeat 特征提取与匹配 | xfeat.cpp |
| AlikedVulkan | ALIKED T16、N16 特征提取与匹配 | aliked.cpp |

`LGVK_BUILD_PACKAGES=ON` 构建四个库。`SLAM_LYJ_WITH_VULKAN_ALIKED=ON` 使单目流水线支持 `--feature aliked-t16` 和 `--feature aliked-n16`，并编译位姿引导匹配所需的 `xguided.comp`。如果只需要 ALIKED，可以同时设置 `LGVK_BUILD_PACKAGES=OFF`。两项都关闭时，CPU 构建可省去 Vulkan SDK。SuperPoint、LightGlue 和 XFeat 可通过各自的 C 接口调用。

启用 ALIKED 构建后，FastSFM Studio 的“特征后端”会额外列出 `ALIKED T16 (Vulkan)` 和 `ALIKED N16 (Vulkan)`，并在“特征与匹配”中提供每帧最大点数和位姿引导匹配开关。`cpu-ai` 与 `studio-ai` 预设分别用于构建带 ALIKED 的 CPU 模块和复用它编译 Qt 界面：

```powershell
cmake --preset cpu-ai
cmake --build --preset cpu-ai
cmake --install build/dll-ai --config Release
cmake --preset studio-ai
cmake --build --preset studio-ai --target fastsfm_ui
.\build\mixed-ai\bin\Release\fastsfm_ui.exe
```

在 Windows 或 Linux 上单独编译模型需要 CMake、C++17 编译器、Vulkan SDK（含 `glslc` 或 `glslangValidator`）和线程库；macOS 上由 Homebrew 的 `molten-vk`、`vulkan-headers`、`vulkan-loader` 和 `glslang` 提供对应组件。根目录的 `models` 预设开启 `SLAM_LYJ_BUILD_MODELS_ONLY`，测试使用内存生成的图像或特征。运行测试需要可用的 Vulkan 计算设备。

```sh
cmake --preset models
cmake --build --preset models
ctest --preset models
cmake --install build/models --config Release
```

`full` 构建也可将四个库分别打包供外部应用使用。ZIP 位于 `build/dllfull/ImageProcess_LYJ/thirdParty/lightglue_vulkan/packages/Release`。

```powershell
cmake --build --preset full --target vulkan_packages
ctest --preset full -R "^vulkan_(superpoint|lightglue|xfeat|aliked)$"
```

外部工程将安装前缀加入 `CMAKE_PREFIX_PATH`，在创建应用目标后链接所需的包。每个包的 `share/<包名>/example` 也可以独立编译。

```cmake
find_package(SuperPointVulkan 1 CONFIG REQUIRED)
find_package(LightGlueVulkan 1 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE SuperPointVulkan::SuperPointVulkan LightGlueVulkan::LightGlueVulkan)
SuperPointVulkan_deploy(my_app)
LightGlueVulkan_deploy(my_app)
```

### Android 和 iOS 的模型库

移动端预设只构建上表中的四个库。需要目标平台工具链、宿主机的 `glslc` 以及带 `vulkan/vulkan.hpp` 的 Vulkan 头文件。默认从 `VULKAN_SDK` 查找，也可通过 `-DGLSLC=...` 和 `-DLGVK_VULKAN_INCLUDE_DIR=...` 指定。

Android 需要 Ninja，设置环境变量 `ANDROID_NDK_HOME` 指向 NDK 根目录。`models-android` 默认使用 `arm64-v8a`、API 24 和 `c++_shared`。

```sh
cmake --preset models-android
cmake --build --preset models-android
cmake --install build/models-android
```

安装前缀是 `build/sdk-models-android`。其他 NDK 工程通过 `find_package` 链接这些产物时，可将该前缀的绝对路径追加到 `CMAKE_FIND_ROOT_PATH`。应用打包 `lib` 中的四个 `.so` 及相同 NDK 的 `libc++_shared.so`，将 `assets` 下需要的模型目录加入应用资源。初始化前把各目录解包到应用可读的文件系统路径，向对应的模型创建函数传入该目录的 UTF-8 路径。运行时需要设备支持 Vulkan 计算。

iOS 预设使用 macOS、Xcode、CMake 3.28 及以上版本。设置 `MOLTENVK_XCFRAMEWORK` 指向动态版 `MoltenVK.xcframework`，也可在 `cmake/packagePath.txt` 中配置 `LGVK_MOLTENVK_XCFRAMEWORK`。

```sh
cmake --preset models-ios
cmake --build --preset models-ios
cmake --install build/models-ios --config Release
```

该预设面向 arm64 真机，默认部署目标 iOS 15。模型以动态 Framework 形式安装在 `build/sdk-models-ios/lib`，权重和着色器位于各 Framework 内的 `Models` 目录。应用在 Xcode 内嵌入并签名所需的模型 Framework 与 MoltenVK。使用模拟器时需单独选择 `iphonesimulator`、相应架构和构建目录。

## Linux 和 macOS

Linux CPU 版使用 C++17、CMake 3.21 及以上、Make、Eigen3、OpenCV 4 和 libjpeg-turbo。Debian 或 Ubuntu 可安装 `build-essential cmake libeigen3-dev libopencv-dev libturbojpeg0-dev`。依赖安装在自定义前缀时，设置 `CMAKE_PREFIX_PATH` 或修改 `cmake/packagePath.txt`。

```sh
cmake --preset unix
cmake --build --preset unix
ctest --preset unix
cmake --install build/unix
./build/sdk-unix/bin/sparse_reconstruction --help
```

macOS 使用 Xcode 命令行工具，必需 Vulkan（通过 Homebrew 的 MoltenVK 运行），无法关闭 `SLAM_LYJ_ENABLE_VULKAN` 或 Studio 的 Vulkan 投影器。先安装依赖，`qt@5` 属于 keg-only 软件包，`cmake/packagePath.txt` 会自动定位 `/opt/homebrew/opt/qt@5` 或 `/usr/local/opt/qt@5`，不需要额外设置 `CMAKE_PREFIX_PATH`。

```sh
brew install cmake molten-vk vulkan-headers vulkan-loader vulkan-tools \
  glslang shaderc glfw glm glew qt@5 eigen opencv jpeg-turbo
```

`macos` 预设启用全部 Vulkan 后端（网格投影、ORB 匹配、ALIKED、四个模型动态库）和 Qt Studio。`SLAM_LYJ_VULKAN_FROM_SOURCE=ON` 从子模块编译 `Vulkan_LYJ`，运行时由 `libvulkan` 加载 MoltenVK ICD。

```sh
cmake --preset macos
cmake --build --preset macos
ctest --preset macos
cmake --install build/macos
./build/macos/bin/fastsfm_ui
```

在 macOS 上单独构建模型库可继续使用 `models` 预设，测试同样通过 MoltenVK 运行 Vulkan 计算。

```sh
cmake --preset models
cmake --build --preset models
ctest --preset models
cmake --install build/models
```

`unix` 和 `unix-python` 默认关闭可视化。设置 `SLAM_LYJ_BUILD_VIEWER=ON` 可启用 OpenCV highgui 匹配查看器。启用 `SLAM_LYJ_BUILD_UI` 会同时构建查看器和 Qt Studio。Linux 使用 `$ORIGIN`，macOS 使用 `@loader_path` 查找同一安装前缀中的动态库；macOS 安装产物还会把 `dependencies` 中的 OpenCV 与 libjpeg 目录加入 RPATH。移动安装目录时保留 `bin` 和 `lib` 的相对位置；Homebrew 提供的 Qt、MoltenVK/Vulkan、GLFW 和 GLM 仍需在系统中可用。

## Python

`SLAM_LYJ_BUILD_PYTHON` 控制扩展，`SLAM_LYJ_BUILD_PYTHON_RUNNER` 控制嵌入式解释器。两个 Python 预设都启用这两项。扩展链接 `SLAM_LYJ_src`，使用与命令行相同的算法配置和源码、预编译选项。开启 Studio 后，可通过单独的 `QT_LYJ_Py.run_studio(["--dataset", "data"])` 在主线程启动界面。

使用带开发头文件的 Python 3.9 或更高版本，在目标环境中运行 `python -m pip install pybind11 numpy`。配置时可指定 `-DPython_EXECUTABLE=...`，pybind11 的 CMake 包默认从所选解释器查找，也可指定 `-Dpybind11_DIR=...`。嵌入式解释器还需要 Python 共享库。

Windows PowerShell 下使用以下命令。

```powershell
cmake --preset python "-DPython_EXECUTABLE=$((Get-Command python).Source)"
cmake --build --preset python
ctest --preset python
cmake --install build/python --config Release
$env:PYTHONPATH = (Resolve-Path build/sdk-python/bin).Path
```

Linux 或 macOS 下使用以下命令。

```sh
cmake --preset unix-python -DPython_EXECUTABLE="$(command -v python3)"
cmake --build --preset unix-python
ctest --preset unix-python
cmake --install build/unix-python
export PYTHONPATH="$PWD/build/sdk-unix-python/bin${PYTHONPATH:+:$PYTHONPATH}"
```

完整重建调用 `run_reconstruction`，多鱼眼调用 `run_multi_fish(MultiFishOptions)`。重建失败抛出 `RuntimeError`。处理多组数据时，每组使用独立输出目录。

```python
import SLAM_LYJ_Py as slam

options = slam.ReconstructionOptions()
options.dataset_dir = "data"
options.output_dir = "result"
options.max_images = 12
options.feature_type = slam.FeatureType.SIFT
options.use_mesh = False
options.sequence_only = True
slam.run_reconstruction(options)
poses = slam.read_poses("result/globalPoses_triangle_optimized.txt")
points = slam.read_points("result/pointsAfterOptimize.txt")
```

`read_poses` 按帧编号返回形状为 `(N, 4, 4)` 的世界到相机变换矩阵。`read_points` 返回 `(N, 3)` 的 float32 数组，可用 `max_points` 限制读取数量。两个数组都拥有独立内存。`read_features` 读取 `features.txt` 中的相机参数和各帧的二维关键点。`read_matches` 读取 `rawmatches.txt`，用帧号元组索引匹配点编号数组。

需要单独执行 Studio 的某个阶段时，构造 `Pipeline`。参数在创建时复制，连续调用共享中间结果。更新配置使用 `pipeline.set_options(cfg)`，更换数据集会自动清理缓存。`run_stages` 返回最后执行的阶段，遇到失败会提前返回。完整命令行流程还执行位姿对齐等操作，如需复现命令行结果请用 `run_reconstruction`。

```python
cfg = slam.PipelineOptions()
cfg.dataset_dir = "data"
cfg.output_dir = "stages"
cfg.use_mesh = False
cfg.sequence_only = True
pipeline = slam.Pipeline(cfg)
stage = slam.PipelineStage
result = pipeline.run_stages([stage.FEATURE_EXTRACTION, stage.PAIR_GENERATION])
if not result.ok:
    raise RuntimeError(result.message)
print(result.elapsed_ms, result.metrics, result.outputs)
pipeline.reset()
```

`runPy/test.py` 提供可直接运行的示例。安装 `pybind11-stubgen` 后，执行 `python generatePyi.py <扩展所在目录>` 可为该目录中的模块生成类型提示。嵌入式程序的调用方式为 `run_python_in_venv <Python环境目录> PY_3DGS/sample_module.py join_args slam lyj`，环境应与构建时的 Python 主次版本和架构一致。Windows 下激活该环境以加载 Python DLL。

## 运行

单目数据按 `0.jpg`、`rt_0.txt`、`cam_0.txt` 从零编号，所有帧可共用 `cam_0.txt`。CPU 配置使用 `--no-mesh`。启用 Vulkan 或 CUDA 投影后，可在数据目录提供 `1.stl` 或 `1.obj` 并去掉该参数。

```powershell
.\build\dll\bin\Release\sparse_reconstruction.exe --dataset .\tex --output-dir .\build\mono --no-mesh --sequence-only --feature sift
```

默认极线优化按图像对缓存 9×9 矩阵，并按当前残差更新 Huber 权重。命令行加 `--fastmap` 可启用谱旋转初始化、旋转测地残差、同轨迹匹配补全、相对平移方向重估和极线迭代重加权（IRLS）。`--epipolar-only --fastmap` 从已有位姿开始，只做匹配补全和极线优化。两种模式均使用 KeyDrive 和标定内参。

Studio 的“FastMap 全局位姿优化”开关用于分阶段重建。C++ 和 Python 的 `PipelineOptions`、`ReconstructionOptions`、`MultiFishOptions` 都可设置 `fastmap`。分阶段流程在平移阶段结束时执行极线优化，完整命令行流程在首次轨迹对齐后执行。双鱼眼的 `--prior-pose-init` 直接使用先验位姿，跳过全局位姿估计和极线优化。

双鱼眼数据目录包含 `images/cam0`、`images/cam1`、`cams`、`Tcws` 和 `Tlr.txt`。使用 `--prior-pose-init` 从先验位姿开始三角化和联合优化。

```powershell
.\build\dll\bin\Release\sparse_reconstruction_multi_fish.exe --dataset .\rig --output-dir .\build\fish --prior-pose-init
```

C++ 调用方链接 `SLAM_LYJ_src`，通过 `pipeline/Reconstruction.h` 的 `runReconstruction` 或 `pipeline/MultiFishPipeline.h` 的 `runMultiFish` 运行。需要逐阶段执行时，使用 `pipeline/FastSfmPipeline.h` 的 `Pipeline::runStage`。图像处理脚本位于 `ImageProcess_LYJ/scripts`，重建与评估脚本位于 `SLAM_LYJ_src/scripts`。
