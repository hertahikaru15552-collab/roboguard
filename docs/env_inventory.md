# WSL2 环境清单

采样于 2026-12-06。发行实例 `Ubuntu-22.04`，系统 `Ubuntu 22.04.5 LTS`，内核 `6.18.54.1-microsoft-standard-WSL2`，架构 `x86_64`，用户 `alain`。下文路径均可直接在该实例中使用。新项目位于 `/home/alain/projects/roboguard`。

## Stage 0 构建环境

| 项目 | 实测版本 | 命令、头文件或 CMake 配置 |
|---|---|---|
| GNU C++ | 11.4.0，Ubuntu 11.4.0-1ubuntu1~22.04.3 | `/usr/bin/g++`。CMake 使用 `/usr/bin/c++`，解析至 `/usr/bin/x86_64-linux-gnu-g++-11` |
| Clang C++ | WSL PATH 未找到可执行文件 | 检查 `command -v clang++`、`/usr/bin/clang*`、`/usr`、`/opt` 及上述 Go2 Pixi 前缀 |
| CMake / CTest | 3.22.1 | `/usr/bin/cmake`、`/usr/bin/ctest` |
| 构建器 / Git | GNU Make 4.3，Git 2.34.1 | `/usr/bin/make`、`/usr/bin/git`；生成器 Unix Makefiles |
| Eigen3 | 3.4.0（deb 3.4.0-2ubuntu2） | `/usr/include/eigen3/Eigen/Core`；`/usr/share/eigen3/cmake/Eigen3Config.cmake` |
| GoogleTest | 1.11.0（deb 1.11.0-3） | `/usr/include/gtest/gtest.h`；`/usr/lib/x86_64-linux-gnu/cmake/GTest/GTestConfig.cmake`；同架构 lib 目录下 `libgtest.a` 和 `libgtest_main.a` |
| pybind11 | 2.9.1（deb 2.9.1-2） | `/usr/include/pybind11/pybind11.h`；`/usr/lib/cmake/pybind11/pybind11Config.cmake` |
| Python / C API | CPython 3.10.12，ABI `cpython-310-x86_64-linux-gnu` | `/usr/bin/python3`、`/usr/include/python3.10/Python.h`；构建和测试均使用 `/home/alain/projects/roboguard/.venv/bin/python` |
| ROS 2 | Humble，ros2cli 0.18.20 | `/opt/ros/humble/bin/ros2`；在子 shell 中加载 `/opt/ros/humble/setup.bash` 后得到 `ROS_DISTRO=humble` |

初始非交互 shell 中 `VIRTUAL_ENV`、`CONDA_PREFIX`、`ROS_DISTRO` 均为空。Stage 0 新建基于系统解释器的 venv，使用系统已安装的开发包离线编译。第三方 CMake targets 提供依赖路径；编译数据库中 Eigen 和 Python 目录为系统包含路径，GTest 与 pybind11 位于编译器默认系统目录 `/usr/include`。

## Python 环境与 MuJoCo

下表列出实测解释器所在前缀。各环境解释器为前缀后的 `/bin/python`，系统为 `/usr/bin/python3`。有 MuJoCo 的三行均用该解释器导入，并以 `mujoco.mj_versionString()` 核对实际加载的库版本。

| 前缀 | CPython | MuJoCo | 其他 |
|---|---|---|---|
| `/usr` / `/home/alain/projects/roboguard/.venv` | 3.10.12 | 未安装到此环境 | Stage 0 采用系统 pybind11 头文件 |
| `/home/alain/.venvs/ur5e-stage3-linux` | 3.14.9 | 4.0.1 | UR5e，pip 26.2.2 |
| `/home/alain/projects/Quadruped-PyMPC/.pixi/envs/humble-no-cuda` | 3.14.10 | 4.0.0 | Go2，pybind11 3.0.4，pip 26.2.2 |
| `/home/alain/miniforge3` | 3.14.9 | 未检出 | Conda base，pip 26.2.2 |
| `/home/alain/miniforge3/envs/libero` | 3.10.22 | 2.3.7 | LIBERO，pip 26.2.1 |

每个已安装 wheel 的包目录为下列绝对路径。其下均有 `include/mujoco/mujoco.h` 以及与上表版本相符的 `libmujoco.so.<版本>`。

```text
/home/alain/.venvs/ur5e-stage3-linux/lib/python3.14/site-packages/mujoco
/home/alain/projects/Quadruped-PyMPC/.pixi/envs/humble-no-cuda/lib/python3.14/site-packages/mujoco
/home/alain/miniforge3/envs/libero/lib/python3.10/site-packages/mujoco
```

独立 Linux C SDK 为 **4.0.1**，头文件 `/home/alain/opt/mujoco-4.0.1/include/mujoco/mujoco.h`，共享库 `/home/alain/opt/mujoco-4.0.1/lib/libmujoco.so.4.0.1`，链接入口 `/home/alain/opt/mujoco-4.0.1/lib/libmujoco.so`。

## 只读仓库与模型

| 既有仓库（WSL 路径） | 分支 | 验收前后 HEAD |
|---|---|---|
| `/mnt/c/Users/Administrator/Documents/GitHub/ur5e-motion-control` | main | `1915dfca13a6d4d659107a3ec5a6649773df9d77` |
| `/mnt/c/Users/Administrator/Documents/GitHub/go2-mpc-validation` | main | `df194da310bc7d7cd03a2748c64fadc81d2f8fb0` |
| `/mnt/c/Users/Administrator/Documents/GitHub/g1-delay-lab` | main | `8f1e93df5fad480c8e316366934903d3b036b9e9` |

三者均以 `GIT_OPTIONAL_LOCKS=0 git -C <路径> status --porcelain=v1 --untracked-files=all` 检查。初始和最终检查均没有已暂存、未暂存或未跟踪条目。

**UR5e**。场景通过相对路径包含 `ur5e.xml`，网格位于同级 `assets/`。使用 UR5e venv 只读加载场景，MuJoCo 返回 `nq=6, nv=6, nu=6`。

```text
/mnt/c/Users/Administrator/Documents/GitHub/ur5e-motion-control/mjctrl/universal_robots_ur5e/scene.xml
/mnt/c/Users/Administrator/Documents/GitHub/ur5e-motion-control/mjctrl/universal_robots_ur5e/ur5e.xml
```

**Go2**。`go2-mpc-validation` 是结果与补丁仓库。其 README 指向的上游提交与本地 `/home/alain/projects/Quadruped-PyMPC` 的 `5831ef2647bfaa3092a4d12ad3c4ff48989c3fb6` 一致。实际 MJCF 位于该检出的 Pixi 环境中。以下两个平地场景均已用该环境的 MuJoCo 只读加载，均得到 `nq=19, nv=18, nu=12`。浮动基座参与状态表示，执行器数为 12。

```text
/home/alain/projects/Quadruped-PyMPC/.pixi/envs/humble-no-cuda/lib/python3.14/site-packages/gym_quadruped/robot_model/go2/go2.xml
/home/alain/projects/Quadruped-PyMPC/.pixi/envs/humble-no-cuda/lib/python3.14/site-packages/gym_quadruped/robot_model/go2/scene_flat.xml
/home/alain/projects/Quadruped-PyMPC/.pixi/envs/humble-no-cuda/lib/python3.14/site-packages/gym_quadruped/utils/mujoco/assets/go2-flat.xml
```

Go2 的 stock URDF 另在 `/home/alain/.cache/robot_descriptions/unitree_ros/robots/go2_description/urdf/go2_description.urdf`。Stage 6 SIL 参考代码位于 `/home/alain/projects/qpympc-stage6/ros2/sil`，ROS 工作区源码在 `/home/alain/projects/qpympc-stage6/ros2_ws/src`（该检出 HEAD 为 `816f1569888798ab715a92d4215635b32dd0f4cb`）。另有本地检出 `/home/alain/projects/qpympc-next6`。

上述仓库、模型和环境仅供读取。新工程的配置、编译和导入均可独立完成。

## Stage 1 验收环境补记（2026-12-06）

项目 .venv 使用同一系统 CPython 3.10.12 并启用 system-site-packages。该解释器实测可导入 NumPy 1.21.5、SciPy 1.8.0 和 pytest 6.2.5。独立对拍在项目 .venv 内执行。Release 微基准主机为 Intel Core i5-14600KF、WSL2 Ubuntu 22.04，编译器为 GCC 11.4.0。
