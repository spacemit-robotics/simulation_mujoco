# 机器人策略闭环评测

PC 运行仿真，按任务重置环境并统计**任务成功率**。K3 接收图像、状态和指令，返回动作序列。支持 LIBERO 的 Panda 机械臂、LocoManiLab 的 G1 移动操作和 RoboCasa 的 GR1 桌面操作，不需要启动 SDK 机型应用、实机或本仓库的 C++ 实时仿真库。

## 日常使用

首次使用先[同步 SDK](#同步-sdk)，然后分别准备 [K3](#k3-准备) 和 [PC](#pc-准备)。配置完成后，在两端的 **SDK 根目录**各运行一条命令：

### LIBERO：Panda 机械臂

**1. K3：启动策略**。看到 `smolvla ready` 后保留终端。

```bash
./output/staging/bin/start_policy.sh libero smolvla
```

**2. PC：启动仿真**。默认跑 LIBERO Spatial 第 0 题（把黑碗放到盘子上），1 个初态，每 10 步重规划。

```bash
./components/simulation/mujoco/evaluation/evaluate_policy.sh --render
```

- **换模型**：K3 按 Ctrl+C，将启动参数换为 `libero pi0`、`libero molmoact2` 或 `libero gr00t-n1.7`。PC 直连命令不变，GR00T N1.7 默认每 8 步重规划。

### LocoManiLab：G1 开冰箱

**1. K3：启动 GR00T N1.7**，看到 `gr00t_n17 ready` 后保留终端。

```bash
./output/staging/bin/start_policy.sh locomanilab gr00t-n1.7
```

**2. PC：运行 G1 场景和 SONIC v1_1**。第 40 题对应 `IThorKitchenOpenFridge_scene13`，默认 1 回合。

```bash
./components/simulation/mujoco/evaluation/evaluate_policy.sh --env locomanilab --task-ids 40 --render
```

### RoboCasa：GR1 收罐入抽屉

**1. K3：启动 GR00T N1.5**，看到 `gr00t_n15_robocasa_gr1 ready` 后保留终端。

```bash
./output/staging/bin/start_policy.sh robocasa gr00t-n1.5 --seed 42
```

**2. PC：运行 GR1 桌面任务**。第 5 题为 `PnPCanToDrawerClose`。这里指定单个场景；批量评测时按下方规则选取初态。

```bash
./components/simulation/mujoco/evaluation/evaluate_policy.sh --env robocasa --task-ids 5 --scene-seed 43 --render
```

### 通用操作

- **无头**：去掉 `--render`，仍会离屏渲染策略所需的图像。加 `--record` 保存 MP4，可与预览同时使用。
- **结果**：终端显示成功回合数和成功率，报告在 `components/simulation/mujoco/build/results/<时间>-<进程号>/`。
- **换板**：PC 临时加 `--endpoint tcp://新板IP:28659`，或修改 `evaluation/local.conf`。新板需先配置并启动服务。
- **结束**：PC 退出后 K3 仍然驻留，可依次运行多次评测。不要让多个客户端同时使用同一服务。用完在 K3 按 Ctrl+C。正式计分前重启服务，重置随机数流。

## 同步 SDK

PC 和 K3 使用同一版评测代码。已有完整 SDK 且包含 `components/model_zoo/vla` 和 `components/simulation/mujoco/evaluation` 时跳过此步。新环境安装 Git 和 repo 后，在两端分别执行：

```bash
mkdir -p ~/spacemit_robot
cd ~/spacemit_robot
repo init -u https://github.com/spacemit-robotics/manifest.git -b main -g core,simulation,model_zoo_vla
repo sync -j4
```

组选择只用于新的精简工作区；已有完整 SDK 不要重新缩减同步范围。若同名路径已是自行克隆的独立仓库，先核对本地分支和改动，勿直接覆盖。也支持[不拉 SDK 的独立构建](#可选独立构建)。

## K3 准备

### 1. 安装依赖

在 Bianbu 上按 SDK 的 `build/README.md` 配置基础构建环境。以下命令均从 SDK 根目录执行。评测服务需要 CMake 3.18 以上、C++17、ZeroMQ 和 MessagePack。

```bash
sudo apt install build-essential cmake curl nlohmann-json3-dev cppzmq-dev libzmq3-dev libmsgpack-cxx-dev libyaml-cpp-dev libx11-dev
```

还需要**支持目标模型的 SpacemiT llama.cpp 开发包**和配套的 SPERT 运行库。可用系统包 `llama.cpp-tools-spacemit`、`spacemit-runtime`，也可使用配套的离线开发包。只装了 `llama-cli` 或旧版运行库并不够。系统安装后检查：

```bash
dpkg -L llama.cpp-tools-spacemit | grep -E '/(mtmd-vla.h|libsmt-vla.a)$'
```

必须同时有 `mtmd-vla.h`、`libsmt-vla.a`，并配齐同版本的 MTMD、llama、GGML 动态库。更换静态策略库后重新编译 `libvla`。

### 2. 准备策略权重

在 **K3 的 SDK 根目录**按完整模型名下载一套权重，无需先编译：

```bash
bash components/model_zoo/vla/scripts/download_model.sh SmolVLA-LIBERO
# 或者，评测 G1 时下载：
bash components/model_zoo/vla/scripts/download_model.sh GR00T-N1.7-LocoManiLab-G1
# 或者，评测 GR1 时下载：
bash components/model_zoo/vla/scripts/download_model.sh GR00T-N1.5-RoboCasa-GR1
```

`start_policy.sh <环境> <模型标识>` 按两个参数一起选权重。不能省略环境；用 `-h` 查看当前支持的组合。

| VLA 下载用名 | 缓存子目录 | 评测启动参数 | 每次预测 | `--action-steps` |
| --- | --- | --- | --- | --- |
| `SmolVLA-LIBERO` | `smolvla_libero/` | `libero smolvla` | 50 × 7 | 1–50 |
| `Pi0-LIBERO` | `pi0_libero/` | `libero pi0` | 50 × 7 | 1–50 |
| `MolmoAct2-LIBERO` | `molmoact2_libero/` | `libero molmoact2` | 10 × 7 | 1–10 |
| `GR00T-N1.7-LIBERO` | `gr00t_n17_libero/` | `libero gr00t-n1.7` | 16 × 7 | 1–16 |
| `GR00T-N1.7-LocoManiLab-G1` | `gr00t_n17/` | `locomanilab gr00t-n1.7` | 64 × (64 + 7 + 7) | 1–64 |
| `GR00T-N1.5-RoboCasa-GR1` | `gr00t_n15_robocasa_gr1/` | `robocasa gr00t-n1.5` | 16 × 29 | 1–16 |

`start_policy.sh` 只读取本地权重。每个子目录需要来自同一检查点的 `model.gguf` 和 `mmproj.gguf`。SmolVLA Base、SO-101 和 GR00T 的 G1 权重都不适用这里的 Panda 策略。

GR00T N1.7 LIBERO 每次返回 16 步动作。客户端将夹爪输出转换为 Panda 控制量：大于 0.5 时打开（−1），小于 0.5 时闭合（+1），等于 0.5 时为 0。

下载和启动默认共用 `~/.cache/models/vla/`（设置了 `XDG_CACHE_HOME` 时替代 `~/.cache`）。可通过 `VLA_CACHE_DIR` 指定其他绝对路径。已有权重时跳过下载，启动时也可在下方配置中用 `model_root` 指定这些子目录的父目录，优先于环境变量。

### 3. 编译

```bash
source build/envsetup.sh
cd components/model_zoo/vla
mm -j2
cd ../../simulation/mujoco
mm -j2 -DMUJOCO_BUILD_EVALUATION=ON
cd "$SROBOTIS_ROOT"
```

先安装 `libvla` 到 SDK 的 `output/staging`，再由 MuJoCo 的可选目标链接该库。启动脚本和 `policy_server` 都安装到 `output/staging/bin/`。普通仿真默认不构建评测服务，无需安装 VLA；已启用过的构建目录可用 `-DMUJOCO_BUILD_EVALUATION=OFF` 关闭。

**离线引擎**：若开发包在自定义前缀（如 `/opt/llama`，内含 `include/` 和 `lib/`），两条 `mm` 命令都追加 `-DVLA_ENGINE_PREFIX=/opt/llama`，并在下方配置中设置 `engine_prefix=/opt/llama`。使用系统包时无需配置该项。

### 4. 配置策略服务

```bash
config_dir="${XDG_CONFIG_HOME:-$HOME/.config}/spacemit/mujoco"
mkdir -p "$config_dir"
cp -i output/staging/share/mujoco/evaluation/server.conf.example "$config_dir/server.conf"
```

将 `$config_dir/server.conf`（默认 `~/.config/spacemit/mujoco/server.conf`）的 `bind` 改为 **K3 自己的局域网 IPv4**。默认只监听本机。示例：

```ini
bind=192.0.2.2
port=28659
workers=8
```

只在可信局域网使用；TCP 连接未加密。可选 `allow_ip=192.0.2.10` 限定 K3 看到的 PC 源地址（虚拟机 NAT 下通常为宿主机的出口地址）。服务一次只供一个评测客户端使用，脚本仅为当前进程设置动态库路径和加速后端。

配置中的路径使用绝对路径，不展开 `~` 或变量。配置与权重不随 SDK 清理。

## PC 准备

### 1. 按需准备仿真环境

在 Linux PC 上只安装要跑的环境。下列每组命令都从 **SDK 根目录**开始。安装脚本使用 Python 自带的 venv 和 pip，仅 LIBERO 和 LocoManiLab 需要 CPU 版 PyTorch，不依赖 Conda 或 uv。已有环境会复用，无需手动激活。

| 评测 | 需要的解释器（含 venv） | SDK 内的安装位置 |
| --- | --- | --- |
| LIBERO | `python3.11` | `output/envs/mujoco-libero/` |
| LocoManiLab | `python3.10` | `output/envs/mujoco-locomanilab/` |
| RoboCasa GR1 | `python3.10` | `output/envs/mujoco-robocasa/` |

三套仿真使用不同的 MuJoCo 和 robosuite，不能混装。PC 需要 Git、EGL 和 OpenGL 运行库；预览另需 Tkinter，录像另需 FFmpeg。无需安装 llama 或编译 C++。场景与权重单独下载，已有资源可跳过。

#### LIBERO

```bash
./components/simulation/mujoco/evaluation/setup_env.sh libero
./output/envs/mujoco-libero/bin/hf download lerobot/libero-assets --repo-type dataset --local-dir "$HOME/.cache/libero/assets"
```

`hf-libero` 提供任务定义和初态，不需要训练数据集。安装脚本在环境内初始化任务路径，不读取或改写已有的 `~/.libero/config.yaml`。

#### LocoManiLab

使用 [LocoManiLab](https://github.com/Gamma-Robot/LocoManiLab/blob/306d62dc9a271f717d56a41be52fd777b244cb6d/docs/simulation.md) 的任务表、控制器和重置逻辑。先装仿真依赖，再单独准备指定版本的源码和子模块。示例将源码放在 `$HOME/LocoManiLab`：

```bash
./components/simulation/mujoco/evaluation/setup_env.sh locomanilab
sim_python="$PWD/output/envs/mujoco-locomanilab/bin/python"
git clone https://github.com/Gamma-Robot/LocoManiLab.git "$HOME/LocoManiLab"
cd "$HOME/LocoManiLab"
git switch --detach 306d62dc9a271f717d56a41be52fd777b244cb6d
"$sim_python" scripts/setup/profiles.py sim --apply
```

接着在同一终端、LocoManiLab 源码目录下载 SONIC 权重和开冰箱场景。要准备全部 50 题，将 `--task IThorKitchenOpenFridge_scene13` 改为 `--task-set atomic/seen`。不需要训练数据集或 Python 版 GR00T。

```bash
"$sim_python" external/humanoid_benchmark/robocasa/scripts/download_g1_checkpoints.py --family sonic_v1_1 --dest external/g1_backend/checkpoints
PYTHONPATH="$PWD/src" "$sim_python" scripts/hf/download.py assets --task IThorKitchenOpenFridge_scene13 --assets-dir external/humanoid_benchmark/robocasa/models/assets
pwd
```

把 `pwd` 输出填入下一步的 `locomanilab_root`。启动器只在 G1 评测进程中加载该目录里的定制 robosuite、humanoid_benchmark 和 g1_backend，无需再安装到系统 Python。

**依赖检查**：按上游仿真方案固定 `any4hdmi` 和 `mjhub` 的版本，只安装闭环评测所需的依赖。`pip check` 会报告 `any4hdmi` 的分析和可视化依赖缺失（matplotlib、pandas、scikit-learn、viser、mjviser）。其中 mjviser 要求 MuJoCo ≥ 3.6，与该仿真固定的 3.3.1 冲突，不要为此升级 MuJoCo。评测的实时预览和录像不使用这些工具。

#### RoboCasa GR1

使用 [GR1 桌面任务仓库](https://github.com/robocasa/robocasa-gr1-tabletop-tasks/tree/4840e671596f93ca03651524b9f72ffb1aadfeff)，不是通用 RoboCasa 或 G1 的场景包。先安装 Git LFS，再准备源码和场景；已有完整目录可跳过下载。

```bash
./components/simulation/mujoco/evaluation/setup_env.sh robocasa
sim_python="$PWD/output/envs/mujoco-robocasa/bin/python"
git clone https://github.com/robocasa/robocasa-gr1-tabletop-tasks.git "$HOME/robocasa-gr1-tabletop-tasks"
cd "$HOME/robocasa-gr1-tabletop-tasks"
git switch --detach 4840e671596f93ca03651524b9f72ffb1aadfeff
git lfs pull
"$sim_python" robocasa/scripts/download_tabletop_assets.py -y
pwd
```

把 `pwd` 输出填入下一步的 `robocasa_root`。PC 仅加载仿真和任务源码，无需安装 Python 版 GR00T 或 SONIC。

### 2. 指定板卡

在 `components/simulation/mujoco` 下新建 `evaluation/local.conf`，填入与 K3 的 `bind` 和 `port` 一致的地址。以下是示例，不要照抄 IP。

```ini
endpoint=tcp://192.0.2.2:28659
# 仅 LocoManiLab 需要。
locomanilab_root=/绝对路径/LocoManiLab
# 仅 RoboCasa GR1 需要。
robocasa_root=/绝对路径/robocasa-gr1-tabletop-tasks
```

启动器默认选 LIBERO，按 `--env` 选择独立环境。已有自定义环境可用 `python=`（LIBERO）、`locomanilab_python=`（G1）、`robocasa_python=`（GR1）指定解释器，删除对应配置即可恢复自动选择。未安装新版 LIBERO 时仍可使用组件下的 `.venv/bin/python`。配置只接受 `key=value`，路径用绝对路径，不加引号或 Shell 变量。

回到 SDK 根目录按[日常使用](#日常使用)启动两端。PC 主动建立 TCP 连接，K3 在同一连接上回复，无需反向访问 PC、建立隧道或配置 SSH。

## 评测选项

以下 PC 示例均在 `components/simulation/mujoco` 目录执行。

### 实时预览与录像

默认无窗口、不录像。两种功能都用 PC 上的 Pillow ≥ 10.1。预览还需要可用的图形桌面和 Python 的 Tkinter、ImageTk；录像需要 PATH 中的 FFmpeg 支持 `libx264`。维持 `MUJOCO_GL=egl`，窗口直接显示仿真观测，不另建仿真场景。

- `--render`：Panda 显示外部和腕部视角，G1、GR1 显示策略使用的头部视角。上方是任务和指令，下方是当前步数、最近一次预测耗时及已完成回合的原始成功率。等待策略返回时画面暂停，窗口不是可拖动的 3D 查看器。按 Esc 或关闭窗口会中断评测。
- `--record`：可在无桌面的 PC 上单独使用。按仿真时间（Panda、GR1 20 fps，G1 50 fps）写入每回合的初始画面和每个控制步后的画面，包含终止帧，不录制推理等待时间。视频时长不能用来衡量真实推理速度。
- 在 `episodes.jsonl` 的 `video` 字段查看相对路径，例如 `videos/0001-success.mp4`。编号按本次执行顺序从 1 开始。失败和超时也会保存；中断或编码异常时可能留下 `*-partial.mp4`，不作为已完成回合。

### 批量运行与读数

#### LocoManiLab

```bash
# atomic/seen 的全部 50 题，每题 10 个初态
./evaluation/evaluate_policy.sh --env locomanilab --task-ids all --episodes 10
```

- **任务**：仅使用 `atomic/seen`。编号从 0 开始，按上游任务表排序，指令、场景、扰动幅度和步数上限取自各题配置。可通过 `--task-ids 40,31` 选题，`--max-steps` 会覆盖各题预算。初态扰动种子为题目种子加回合索引。
- **首帧**：扰动后强制刷新观测，不额外推进仿真。与其他实现比较时同时核对任务表摘要 `tasks_sha256`、物理初态 `state_sha256` 和首次策略输入图像 `first_rgb_sha256.ego_view`，避免混用扰动前缓存图像的结果。
- **控制**：PC 发送 320 × 240 头部 RGB、43 个关节位置、投影重力和指令。K3 返回 64 步动作，每步含 64 维运动编码和左右手各 7 个关节目标。PC 上的 SONIC 以仿真时间 50 Hz 推进，默认每 20 步重规划。等待预测期间暂停仿真，不衡量实时控制能力。
- **计分**：环境的 `_check_success()` 首次为真就结束该回合。除原始成功率 `success_rate`，还报告 `genuine_success_rate`：达到各题最低步数且成功的回合数除以全部完成回合数。过早成功不会重跑，也不从分母剔除。

#### LIBERO

```bash
# Spatial 全部 10 题 × 每题前 10 个初态。脚本必须显式指定 all，Python 入口默认全部。
./evaluation/evaluate_policy.sh --task-ids all --episodes 10
```

- **任务**：默认顺序 0。可用 `--task-ids 0,3` 按指定顺序选题。每题从初态 0 开始，缺少初态或重复选题会报错，不循环填充。除 `spatial` 外还可选 `object`、`goal`、`long`（LIBERO-10）、`90`，必须显式给出 `--max-steps`，并单独确认权重适用。
- **回合**：初态恢复后先执行 10 步空动作，不计入 Spatial 默认的 280 步预算。环境以 20 Hz 仿真，推理时暂停推进。两路 256 × 256 RGB8 各旋转 180° 一次，状态为末端位置、轴角和两个夹爪关节位置。动作是 3 维平移增量、3 维旋转增量和夹爪命令。
- **初态复现**：仅恢复物理状态不能固定场景外观。构建、重置环境时用初态编号作为 `reset_seed`，与 K3 的策略种子分开。横评时逐回合对照 `state_sha256` 和 `first_rgb_sha256`（沉降后、旋转前的两幅原图）；不同渲染器也可能造成像素差异。
- **计分**：仅 `check_success()` 为真算成功。提前终止未成功、步数耗尽分别记为 `failure`、`timeout`。

#### RoboCasa GR1

```bash
# tabletop 全部 24 题，每题 10 个场景种子
./evaluation/evaluate_policy.sh --env robocasa --task-ids all --episodes 10
```

- **任务**：按[任务表](envs/robocasa.py)编号 0–23。每题从 `--scene-seed`（默认 0）开始逐回合加一，创建和重置环境时使用同一种子。该参数独立于 K3 的策略种子。可核对报告中的指令、`reset_seed` 和 `first_rgb_sha256.ego_view`。
- **控制**：以 20 Hz 推进，使用上游裁剪补边后的 256 × 256 第一视角 RGB 和原始关节角。双臂各 7 维、双手各 6 维、腰部 3 维，直接执行绝对关节目标。部分角度超出上游 Gym 标注的 [-1, 1]，不做裁剪。
- **计分**：首次 `info["success"]` 为真即成功；未成功的环境终止记为失败，达到 `--max-steps`（默认 720）记为超时。

#### 通用规则

- **重规划**：`--action-steps` 指定每次预测后执行的动作步数，LIBERO 默认 10 步（GR00T N1.7 为 8 步），LocoManiLab 默认 20 步，RoboCasa 默认 16 步，不能超过模型单次输出的步数。回合结束时丢弃剩余动作。切换回合不会重置策略随机数流，提前成功也会影响后续随机数位置。
- **有效性**：每次预测都核对服务实例标识和连续的预测序号，以检测服务重启或其他客户端插入的预测。校验失败、通信失败、动作无效或评测中断时，程序非零退出，报告为 `incomplete`，不计算成功率。使用 `--k3` 时，托管服务正常退出后才发布成功率。
- **文件**：`episodes.jsonl` 每行一个已结束回合，包含任务、初态编号及摘要、步数、结果和预测记录。`summary.json` 记录环境版本、模型目录和文件大小、种子、服务实例标识（`policy.instance_id`）、连接时累计的预测调用次数（`policy.predictions`，新服务为 0），以及分任务和总体结果。仅使用 `complete` 的报告，同条件比较还要核对任务和初态。
- **计时**：`policy.load_ms` 是加载耗时。`timing.count` 包括第一笔请求；`timing.first` 单列，剩余请求统计均值和最近秩 P95。K3 的 `predict_ms` 只计 `Policy::Predict`，PC 的 `rtt_ms` 从发送到收到回复，包含推理。动作队列命中不计入预测次数。纯推理性能使用模型库的 `vla_predict --benchmark`。

### 可选：由 PC 临时启停 K3 服务

仅在希望 PC 代为启停时使用。K3 必须已按上述步骤安装脚本和模型，且未手动启动服务。要求 SSH 已核实主机密钥、支持免交互登录，板端有 `flock`。默认从 K3 用户主目录下的 `spacemit_robot/output/staging/bin` 启动。安装位置不同时，在 PC 的 `evaluation/local.conf` 设置 `k3_prefix=/实际路径/output/staging`（指向包含 `bin/` 的目录）。直连不使用该设置。

```bash
./evaluation/evaluate_policy.sh --k3 bianbu@192.0.2.2 --env libero --model smolvla --render
```

显式 `--endpoint` 或 `--k3` 优先于本机配置，二者互斥。也可在 `local.conf` 另设 `k3=bianbu@192.0.2.2`，仅在传入 `--model` 时启用 SSH；`host_key_alias` 可选，仅用于验证该 SSH 目标的身份。自动模式用 `--k3` 的 IP 和 `--port`（默认 28659），种子 `--seed` 默认 12345。PC 调用板端同一启动脚本，限制连接来源为 SSH 客户端，不绕过 `allow_ip`。评测结束或 Ctrl+C 时只停止本次服务。

## 可选：独立构建

没有 SDK 时，两端单独克隆 `simulation_mujoco`，K3 另拉取 `model-zoo-vla`。不需要 C++ 仿真库、X11 或 yaml-cpp，推理和通信依赖不变。在 K3 执行：

```bash
git clone https://github.com/spacemit-robotics/simulation_mujoco.git
git clone https://github.com/spacemit-com/model-zoo-vla.git
bash model-zoo-vla/scripts/download_model.sh SmolVLA-LIBERO
cd simulation_mujoco
cmake -S evaluation/policies/libvla -B build/policy -DCMAKE_BUILD_TYPE=Release \
    -DVLA_SOURCE_DIR="$PWD/../model-zoo-vla" -DCMAKE_INSTALL_PREFIX="$HOME/.local"
cmake --build build/policy --target install -j2
```

K3 的配置和启动命令将 `./output/staging` 或 `output/staging` 换为 `$HOME/.local`。PC 在 `simulation_mujoco` 根目录按 [PC 准备](#pc-准备) 安装依赖：把 `./components/simulation/mujoco/evaluation/` 换成 `./evaluation/`，环境位于当前仓库的 `output/envs/`。

已有 `libvla.so`、`vla_service.h` 和权重时，可省略第二个仓库和下载步骤，在新的构建目录将 `-DVLA_SOURCE_DIR=...` 换成 `-DCMAKE_PREFIX_PATH=/已有安装前缀`。该参数只用于构建时查找库。如果 `libvla.so` 不在系统搜索路径或服务安装目录的 `lib/` 下，启动时还需指定它所在的目录：

```bash
LD_LIBRARY_PATH="/已有安装前缀/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
    "$HOME/.local/bin/start_policy.sh" libero smolvla
```

## 扩展和自测

[LIBERO](envs/libero.py)、[LocoManiLab](envs/locomanilab.py) 和 [RoboCasa](envs/robocasa.py) 分别定义任务、初态、控制方式和成功条件。[策略适配器](policies/libvla/client.py)通过控制方式检查配对，管理历史、动作队列和通信。[评测循环](evaluate.py)每步只调用一次 `policy.act(obs)`，不要求策略使用语言、远端服务或批量输出。按环境或推理接口增加实现，在命令行入口接入；不要把具体模型分支放入回合循环。

无板基础测试仅需 NumPy、pyzmq 和 msgpack。可视化测试使用 Pillow，录像集成测试另用 FFmpeg 和 ffprobe 解码计帧。缺少可选工具时对应测试会跳过。在 SDK 根目录执行，只有 G1 环境时将 `mujoco-libero` 换成 `mujoco-locomanilab`：

```bash
./output/envs/mujoco-libero/bin/python -m unittest discover -s components/simulation/mujoco/evaluation/tests -v
```
