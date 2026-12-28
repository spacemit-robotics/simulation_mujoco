# simulation/mujoco — MuJoCo 仿真模块

## 项目简介

基于 MuJoCo 物理引擎的通用人形机器人仿真模块，提供 C++ 接口。

机器人基础信息（name/num_dof/xml_path）和机器人固有属性（`default_joint_pos` / `kp` / `kd`）由调用方传入；仿真参数从调用方提供的 YAML `simulation.mujoco` 节点读取。

[机器人策略闭环评测](evaluation/README.md) 用于统计 LIBERO（Panda）、LocoManiLab（G1 + SONIC）和 RoboCasa（GR1 桌面操作）的任务成功率。K3 先用 SDK 编译 `components/model_zoo/vla`，再在本组件执行 `mm -DMUJOCO_BUILD_EVALUATION=ON`。PC 在本组件用 `./evaluation/setup_env.sh <环境>` 按需准备独立环境（`libero`、`locomanilab` 或 `robocasa`），按[PC 准备](evaluation/README.md#pc-准备)配置资源后，通过 `./evaluation/evaluate_policy.sh` 运行无头仿真、实时预览或录像。无需启动机型应用；普通 C++ 仿真默认不依赖模型库或评测服务。

## 功能特性

**支持：**
- 实时物理仿真，可选渲染窗口（x86_64 用 MuJoCo 3.4.0 官方包；riscv64/K3 用 SpaceMIT bianbu26 预编译 3.4.0）
- 悬挂保护（assist）：可动态调节高度，防止机器人摔倒损坏
- 每步回调（StepFn）允许调用方读取状态、下发控制指令，以及调用 `ReleaseEquality(name)` 解除场景中指定的等式约束。仅可在当前仿真实例的 StepFn 内调用，其他调用抛出 `std::logic_error`。名称不存在时抛出 `std::invalid_argument`。重置后恢复 XML 中的初始激活状态。
- 运行时长控制：可指定时长，也可由窗口关闭或调用方的停止条件结束
- 附属执行器：身体关节之外的执行器（灵巧手、夹爪等）按名字接入，单独给目标、单独回传状态
- 带物体的场景：场景里的门、抽屉、可移动物体可以有自己的关节，初始状态由场景 XML 的关键帧给出
- 键盘交互：悬挂高度调节、重置等
- 平台：x86_64（PC 仿真）+ riscv64（K3 板卡，板上原生编译）

**平台/渲染说明：**
- MuJoCo 渲染器用桌面 OpenGL。x86_64 直接对接系统 OpenGL；riscv64 经 [gl4es](https://github.com/ptitSeb/gl4es) 翻译到 PowerVR GLES 后执行，窗口用裸 X11 + GLX（GLFW 与 gl4es 不兼容），渲染在独立线程。gl4es 由 CMake 自动获取、打补丁（`cmake/gl4es-imgtec-stencil.patch`）并编译。
- 开启窗口时，PC 在主线程处理窗口和绘图、在工作线程运行物理仿真；物理线程不等待绘图，画面更新跟不上时可以跳帧。K3 在调用线程运行物理仿真、在独立线程绘图。
- 已知问题：启动一行 `OpenGL error 0x500` 告警可忽略。
- `simulation.mujoco.viewer: false` 为无窗口模式，不创建绘图线程或 GL 窗口。

## 快速开始

### 环境准备

系统依赖（分平台）：

```bash
# 两平台通用
sudo apt install -y libyaml-cpp-dev cmake g++
# x86_64（PC）：窗口用 GLFW
sudo apt install -y libglfw3-dev
# riscv64（K3）：窗口用裸 X11 + gl4es，不用 GLFW
sudo apt install -y libx11-dev
```

> riscv64 的 gl4es 由 `cmake/FindGL4ES.cmake` 在首次配置时自动 git clone 固定 commit、应用补丁并编译；已有现成的可用 `-DGL4ES_ROOT=/path` 指向。

MuJoCo 由 CMake 处理，**按架构自动选择预编译包来源**（包内布局一致，逻辑相同）：

| 架构 | 版本 | 来源 |
| :--- | :--- | :--- |
| x86_64 | 3.4.0 | MuJoCo 官方 GitHub release |
| riscv64（K3） | 3.4.0 | SpaceMIT bianbu26：`archive.spacemit.com/ros2/prebuilt_libs/bianbu26/opt/ext/mujoco/` |

CMake 按以下顺序查找，命中即用：

1. `-DMUJOCO_DIR=...` 编译参数
2. 环境变量 `MUJOCO_DIR`
3. `/usr/local`、`/opt/mujoco`
4. 缓存路径 `~/.cache/thirdparty/mujoco/mujoco-<版本>/`
5. 上述均未命中：从对应架构的预编译包来源拉取并解压到第 4 项缓存路径

> 离线/受限网络环境可设 `SROBOTIS_THIRDPARTY_FETCH_OFF=ON` 禁用第 5 步拉取，并通过
> `export MUJOCO_DIR=/path/to/mujoco-<版本>` 指向预先下载好的目录。

> **注意**：riscv64 官方无预编译 release，故走 SpaceMIT archive 包；K3 的 GL 渲染经 gl4es 翻译到 PowerVR 硬件 GLES，详见上方"平台/渲染说明"。

### 构建编译

**SDK 内编译（mm）**：

```bash
source ~/spacemit_robot/build/envsetup.sh
cd components/simulation/mujoco
mm
```

编译产物安装至 `output/staging/`：
- 动态库：`output/staging/lib/libmujoco_sim.so`
- 测试程序：`output/staging/bin/test_mujoco`

**独立 cmake 编译**：

```bash
cd components/simulation/mujoco
mkdir build && cd build
cmake ..
make
```

### 运行示例

```bash
cd ~/spacemit_robot
./output/staging/bin/test_mujoco application/native/humanoid_unitree_g1/config/g1.yaml g1 29 application/native/humanoid_unitree_g1 --robot-node robot_base
./output/staging/bin/test_mujoco application/native/humanoid_unitree_g1/config/g1.yaml g1 29 application/native/humanoid_unitree_g1 -d 30 --robot-node robot_base
./output/staging/bin/test_mujoco -h
```

> riscv64（K3）须在板子的桌面会话里运行（窗口显示在板载屏幕上）。

**键盘操作：**

| 按键 | 功能 |
| :--- | :--- |
| `F` | 切换悬挂保护开/关 |
| `Backspace` | 在当前场景从出生点重新开始。独立仿真器复位物理状态；启动器可接管此键重启整个仿真。 |
| `Tab` | 打开或关闭场景菜单。机型通过 `simulation.mujoco.scene_files` 列出可切换的 XML，路径相对于启动场景，菜单只列出启动时已安装的 XML。 |
| `↑/↓` | 菜单打开时选择场景，关闭时调节悬挂高度（±5 cm）。 |
| `Enter` / `Esc` | 确认切换 / 取消选择。窗口左上角显示切换结果。 |
| `R` | 重置悬挂高度到 YAML 默认值 |
| 鼠标左键拖拽 | 旋转视角 |
| 鼠标右键拖拽 | 平移视角 |
| 滚轮 | 缩放 |
| 关闭窗口 | 退出仿真 |

### CI 测试

模块自带 `test.yaml`（CI 用例清单）+ `tests/`，经 SDK 根目录的 `robot-test` 运行：

```bash
scripts/test/robot-test list components/simulation/mujoco
scripts/test/robot-test run  components/simulation/mujoco --scope pr     # 参数/配置错误路径（无需显示器）
scripts/test/robot-test run  components/simulation/mujoco --scope manual # 渲染+物理冒烟（需桌面会话/显示器）
```

PR 档覆盖错误处理和无窗口物理仿真；真实窗口测试需要桌面会话，归 manual。
PC 构建另提供无需显示器的 CTest `mujoco_render_threading`，检查绘图耗时不阻塞物理回调，并覆盖退出和异常处理。
`mujoco_scene_transfer` 覆盖支撑面校验、被动物体、动态换装、接触保护和关键帧映射。
`mujoco_auxiliary_actuators` 检查按执行器映射的身体关节、附属执行器和 `scene_init` 关键帧；`mujoco_scene_settings` 检查场景级参数，以及场景里有其他刚体时悬挂保护仍把机器人保持在 `assist_height`。

## 详细使用

### 接口说明

本模块对外接口分为数据类型、仿真配置和仿真器三大类。
各接口的详细使用范例，请参考：**[example/test_mujoco.cpp](example/test_mujoco.cpp)**

#### 数据类型

**`SimState`** — 仿真器输出的机器人状态：

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `num_dof` | `int` | 控制自由度数量 |
| `joint_pos` | `std::vector<double>` | 关节位置 |
| `joint_vel` | `std::vector<double>` | 关节速度 |
| `base_pos` | `std::array<double, 3>` | 基座位置 [x, y, z] |
| `base_quat` | `std::array<double, 4>` | 基座四元数 [w, x, y, z] |
| `base_vel` | `std::array<double, 6>` | 线速度(3) + 角速度(3) |
| `gyro` | `std::array<double, 3>` | 角速度（从 base_vel 提取） |
| `rpy` | `std::array<double, 3>` | 欧拉角（从 base_quat 计算） |
| `time` | `double` | 仿真时间（s） |
| `aux_joint_pos` / `aux_joint_vel` | `std::vector<double>` | 附属关节位置、速度，顺序同 `AuxiliaryActuators::names`；模型不含附属执行器时为空 |

**`SimControl`** — 发给仿真器的控制指令：

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `enable` | `bool` | 是否启用控制（false 时关节松力） |
| `target_pos` | `std::vector<double>` | 目标关节位置 |
| `target_vel` | `std::vector<double>` | 目标关节速度 |
| `kp` | `std::vector<double>` | 各关节 PD 刚度 |
| `kd` | `std::vector<double>` | 各关节 PD 阻尼 |
| `aux_target_pos` | `std::vector<double>` | 附属执行器的目标位置，顺序同 `AuxiliaryActuators::names`。默认空值保持原目标，启用下述换装时空值收回工具 |

**`AuxiliaryActuators`** — 身体 `num_dof` 个关节之外的执行器：

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `names` | `std::vector<std::string>` | 模型中的执行器名，决定附属关节的顺序 |
| `default_pos` | `std::vector<double>` | 初始位置，也是收到目标之前的目标；为空表示全零 |
| `kp` / `kd` | `std::vector<double>` | `motor` 执行器的 PD 增益，大小与 `names` 相同；`position` 执行器直接写入目标位置，不使用这两项 |

#### `MujocoConfig` (仿真配置)

从 YAML 文件加载 MuJoCo 仿真所需的全部参数。

| 接口名称 | 参数类型 | 返回值 | 功能说明 |
| :--- | :--- | :--- | :--- |
| `FromYaml` | `yaml_path, robot_name, num_dof, xml_path` | `MujocoConfig` | 静态工厂方法；从 YAML `simulation.mujoco` 节点读取仿真参数。机器人固有属性（`default_joint_pos` / `kp` / `kd`）不在此读取，由调用方填入 `MujocoConfig` 或通过 `Simulator` 构造函数传入 |

**配置字段：**

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `name` | `std::string` | 机器人名称（调用方传入） |
| `xml_path` | `std::string` | MuJoCo XML 场景文件绝对路径（调用方传入） |
| `num_dof` | `int` | 控制自由度数量（调用方传入） |
| `init_height` | `double` | 机器人初始释放高度（m），默认 0.85 |
| `assist_height` | `double` | 悬挂保护目标高度（m），默认 0.75 |
| `assist_kp` | `double` | 悬挂 PD 刚度，默认 500.0 |
| `assist_kd` | `double` | 悬挂 PD 阻尼，默认 100.0 |
| `sim_dt` | `double` | 仿真时间步长（s） |
| `viewer` | `bool` | 是否创建窗口并渲染，默认 true；设为 false 时仅运行物理仿真 |
| `scenes.<场景文件名>` | 参数表 | 可选：该场景对上面六个参数（`init_height`、`assist_height`、`assist_kp`、`assist_kd`、`sim_dt`、`viewer`）的覆盖，未列出的沿用公共值 |
| `kp` / `kd` | `std::vector<double>` | 各关节 PD 增益，大小 = num_dof |
| `default_joint_pos` | `std::vector<double>` | 默认关节角度（初始站立姿态），大小 = num_dof |
| `auxiliary` | `AuxiliaryActuators` | 附属执行器（调用方传入，可为空） |

#### `Simulator` (仿真器)

MuJoCo 仿真器主类，内部管理物理步进、实时同步、渲染和悬挂保护。

| 接口名称 | 参数类型 | 返回值 | 功能说明 |
| :--- | :--- | :--- | :--- |
| 构造 | `yaml_path, robot_name, num_dof, xml_path, default_joint_pos, kp={}, kd={}, assist=true, auxiliary={}` | — | 加载 `simulation.mujoco` 仿真参数并初始化 MuJoCo 场景；`default_joint_pos` 必传，`kp/kd` 为 MuJoCo 启动初始增益（可选），`auxiliary` 为附属执行器（可选） |
| `Reset` | — | `void` | 重置仿真到初始状态 |
| `SetScenePrepareCallback` | `ScenePrepareFn` | `void` | 在运行前注册，立即为初始模型准备并启用资源。切换时后台线程先准备资源，兼容性检查通过后物理线程才调用返回的启用函数。启用函数应只交换资源，避免阻塞或抛出异常。 |
| `SetOverlayCallback` | `std::function<void(void *)>` | `void` | 在渲染线程更新场景后、绘制前向 `mjvScene` 添加装饰几何体。 |
| `Run` | `step_fn, continue_fn, duration=-1` | `void` | 按实时节拍运行物理仿真，可选窗口渲染；`duration=-1` 表示持续运行 |
| `GetState` | — | `SimState` | 获取当前机器人状态 |
| `SetControl` | `const SimControl &ctrl` | `void` | 设置完整控制指令 |
| `GetConfig` | — | `const MujocoConfig &` | 获取当前仿真配置（只读） |
| `SetAssistEnabled` | `bool enabled` | `void` | 启用或禁用悬挂保护 |
| `ToggleAssist` | — | `void` | 切换悬挂保护开关 |
| `IsAssistEnabled` | — | `bool` | 查询悬挂保护是否启用 |
| `SetAssistHeight` | `double height` | `void` | 设置目标悬挂高度（m） |
| `AdjustAssistHeight` | `double delta` | `void` | 调整悬挂高度增量（m），正值上升 |
| `GetAssistHeight` | — | `double` | 获取目标悬挂高度（m） |
| `GetCurrentAssistHeight` | — | `double` | 获取当前实际悬挂高度（m），平滑过渡中可能与目标不同 |
| `IsAlive` | — | `bool` | 查询仿真是否仍在运行；headless 模式由外部停止条件或 duration 结束 |
| `GetStepCount` | — | `int` | 获取累计仿真步数 |
| `GetSimTime` | — | `double` | 获取仿真时间（s） |

**`StepFn` 回调类型：**

```cpp
using StepFn = std::function<std::optional<SimControl>(const SimState &)>;
```

每步回调传入当前状态，返回控制指令；返回 `std::nullopt` 表示本步保持上一帧指令不变。
`Run()` 传入 `nullptr` 时使用内部默认控制（保持 `default_joint_pos`）。

#### 注意事项

1. **参数传入规则**：`robot_name`、`num_dof`、`xml_path`、`default_joint_pos`、`kp`、`kd` 由调用方传入而非由本模块从 YAML 读取。`xml_path` 必须为绝对路径，`FromYaml()` 会校验文件存在性。
2. **平台支持**：x86_64 + riscv64（K3）。CMakeLists.txt 通过 `CMAKE_SYSTEM_PROCESSOR` 检测架构并选择对应预编译包来源与渲染依赖（x86 → glfw；riscv → gl4es libGL + X11 + pthread，gl4es 由 FindGL4ES 自动获取编译）；其余架构（如 aarch64）自动跳过。K3 经 gl4es 走 PowerVR 硬件 GLES，见"平台/渲染说明"。
3. **线程与回调**：PC 开窗模式须在主线程构造、运行和销毁 `Simulator`；`StepFn`、`ObserveFn`、`continue_fn` 在内部物理线程执行。K3 和无窗口模式的回调在调用 `Run()` 的线程执行。调用方跨线程共享数据时须自行同步；回调异常会传给 `Run()` 调用方。耗时回调仍会影响物理实时性。
4. **类型边界**：`SimState` / `SimControl` 是模块自有类型，不依赖任何外部数据结构。调用方负责在 SimState/SimControl 和其自身使用的数据类型之间做转换。
5. **模型排布**：机器人的前 `num_dof` 个执行器依次对应 `num_dof` 个身体关节，关节在 `qpos` 中的位置按执行器的传动关节查找，不要求连续（例如手指关节夹在两条手臂之间）。浮动基座取首个执行器所在运动链根部的 free 关节。机器人重置在世界原点、朝向 +X，场景物体围绕原点布置。
6. **附属执行器**：按 `names` 在模型中查找，须排在身体执行器之后并采用关节传动。模型一个都不含时这组执行器视为不存在（状态为空、目标被忽略），同一份机型配置可以配不带手的场景；只含一部分时构造失败。`enable=false` 时附属执行器同样松力。
   - 场景可通过 geom 名称前缀选择换装功能。`aux_idle_` 表示空闲几何，`aux_active_` 表示工具几何。启用控制且提供整组附属目标时显示工具，目标为空或关闭控制时恢复空闲外观并将工具目标置回默认值。无前缀的几何保持原样。
   - 只设置几何前缀时，两套几何共用一个物理模型。非当前组关闭碰撞和显示，当前组恢复原有掩码和透明度。
   - 若机器人 XML 声明 `<custom><text name="detachable_tool" data="equipped.xml bare.xml"/></custom>`，场景须通过 `include` 引入第一个文件，两个文件都放在场景目录。加载时用同一场景分别编译带工具和普通机器人。两者的身体执行器名称、顺序和传动关节须一致，共享关节和场景约束须具名。工具使用独立关节和排在最后的附属执行器。
   - 运行时只对当前物理模型步进。换装按关节名称迁移位置、速度、求解器初值、场景约束开关，保留时间和身体控制量。基座移动过快或工具会与外物重叠时推迟安装，工具仍有外部接触时推迟卸下。观察回调中的 `model/data` 代表实际物理模型，窗口和相机可使用固定布局的 `visual_model/visual_data` 及 `geom_alpha`。
   - 物理循环落后超过两个步长时重新安排下次唤醒，避免切回轻量场景后加速追赶。仿真步长不变，不丢弃物理步。
   - 换装场景与普通场景之间可以热切换。须先卸下工具，机器人须处在相同支撑面。此时仅迁移机器人，允许机器人关节之后有独立的被动家具关节和自由物体。
7. **场景初始状态**：场景 XML 中名为 `scene_init` 的关键帧给出场景物体的初始 `qpos`（门的开度、物体的摆放）。关键帧须写满 `nq` 个值，其中机器人基座和关节的部分在重置时被 `init_height`、`default_joint_pos` 和附属执行器的 `default_pos` 覆盖。没有该关键帧时取模型默认值。
8. **场景级参数**：`simulation.mujoco.scenes` 按场景文件名（不含目录）给出该场景专用的仿真参数，例如刚体多的场景用较大的步长保持实时。只能覆盖配置字段表中列出的六个参数，写了其他参数时构造失败。运行中切换场景时，新场景的初始高度和悬挂参数随之生效；`sim_dt` 与当前不同的场景不会切换，要在启动仿真时选择它。
9. **悬挂保护的重力前馈**：按机器人自身的质量（浮动基座所在运动树）计算，不含场景中的其他刚体。

## 常见问题

**Q：x86_64 编译报 `libglfw3-dev not found`？**
运行 `sudo apt install -y libglfw3-dev` 安装。riscv64 不用 glfw（用 gl4es + X11）。

**Q：riscv64（K3）上能编能跑吗？**
能。CMake 检测到 riscv64 会自动拉 SpaceMIT bianbu26 的 mujoco 预编译包（3.4.0）并自动获取编译 gl4es，可视化经 gl4es 翻译到 PowerVR 硬件 GLES（详见"平台/渲染说明"）。在板子的桌面会话里直接跑 `run_*.sh` 或 test_mujoco 即可。aarch64 暂不支持，自动跳过。

**Q：`xml_path` 报文件不存在？**
`xml_path` 必须为绝对路径，且指向机器人 MuJoCo XML 场景文件。确认路径正确后重试。

## 版本与发布

变更记录见 git log。

## 贡献方式

贡献者与维护者名单见：`CONTRIBUTORS.md`

## License

本组件源码文件头声明为 Apache-2.0，最终以本目录 `LICENSE` 文件为准。
