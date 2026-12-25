/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file mujoco_sim.cpp
 * @brief MuJoCo 仿真器实现
 */

#include "mujoco_sim.h"
#include "scene_loader.h"

#if defined(__riscv)
// riscv64（K3）：裸 X11 + 老式 GLX 窗口，配合 gl4es 把桌面 GL 翻译到 PowerVR 硬件 GLES；不走 GLFW
#include <GL/glx.h>
#include <X11/Xlib.h>
#include <X11/keysym.h>
#else
#include <GLFW/glfw3.h>
#endif

#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>  // NOLINT(build/c++17)
#include <iostream>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace mujoco_sim {

namespace {
// Reject calls from other threads before touching any shared simulation state.
thread_local const Simulator *active_step = nullptr;

struct StepScope {
    explicit StepScope(const Simulator *sim) : previous(std::exchange(active_step, sim)) {}
    ~StepScope() { active_step = previous; }
    const Simulator *previous;
};
}  // namespace

// ==================== 常量定义 ====================

// 窗口配置
constexpr int kWindowWidth = 900;
constexpr int kWindowHeight = 600;

// 渲染配置
constexpr int kMaxSceneObjects = 2000;
#if !defined(__riscv)
constexpr auto kRenderPeriod = std::chrono::microseconds(16667);
#endif

// 相机默认参数
constexpr double kCameraLookatZ = 0.9;
constexpr double kCameraAzimuth = 90.0;
constexpr double kCameraElevation = -5.0;
constexpr double kCameraDistance = 3.0;

// 悬挂力限制缩放系数
constexpr double kForceScaleXY = 0.2;
constexpr double kForceScaleZ = 2.0;
constexpr double kForceScaleRot = 0.1;

// ==================== 辅助函数 ====================

static void ClipValue(double &v, double max_val) {
    v = std::clamp(v, -max_val, max_val);
}

// 从四元数 [w,x,y,z] 计算 roll/pitch/yaw
static std::array<double, 3> QuatToRpy(const std::array<double, 4> &q) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    double sinp = 2.0 * (w * y - z * x);
    return {
        std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
        std::abs(sinp) >= 1.0 ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp),
        std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
    };
}

// 从 base_vel[3:6]（MuJoCo 世界系角速度）和 base_quat 填充 gyro 和 rpy
static void ComputeImuData(SimState &state) {
    state.rpy = QuatToRpy(state.base_quat);
    state.gyro = {state.base_vel[3], state.base_vel[4], state.base_vel[5]};
}

// ==================== Impl 类定义 ====================

class Simulator::Impl {
public:
    // MuJoCo 对象
    mjModel *model = nullptr;
    mjData *data = nullptr;
    mjvCamera cam;
    mjvOption opt;
    mjvScene scn;
    mjrContext con;
#if defined(__riscv)
    // X11/GLX 窗口后端（配合 gl4es），渲染在独立线程
    Display *x_display_ = nullptr;
    Window x_window_ = 0;
    GLXContext glx_ctx_ = nullptr;
    Atom wm_delete_ = 0;
    std::atomic<bool> should_close_{false};
    std::atomic<bool> render_running_{false};
    std::thread render_thread_;
    std::mutex data_mutex_;  // 保护 mjData：物理 Step 与渲染 mjv_updateScene 互斥
#else
    GLFWwindow *window = nullptr;
    mjModel *render_model_ = nullptr;
    mjData *render_data_ = nullptr;
    mjData *render_snapshot_ = nullptr;
    std::mutex snapshot_mutex_;
    bool snapshot_ready_ = false;
    std::vector<std::pair<int, float>> snapshot_alpha_;
#endif
    int win_width_ = kWindowWidth;
    int win_height_ = kWindowHeight;
    bool gl_ready_ = false;  // GL 上下文 + 场景已创建（Cleanup 守卫）

    // 配置
    MujocoConfig config;
    bool has_floating_base_ = false;
    int base_body_id_ = 1;
    int base_qpos_adr_ = 0;  // 浮动基座 free 关节在 qpos / qvel 中的起点
    int base_dof_adr_ = 0;
    // 身体关节在 qpos / qvel 中的位置，按执行器的传动关节解析，不要求连续
    std::vector<int> joint_qpos_adr_;
    std::vector<int> joint_dof_adr_;
    // 附属执行器：模型不含时三个数组为空
    std::vector<int> aux_actuator_;
    std::vector<int> aux_qpos_adr_;
    std::vector<int> aux_dof_adr_;
    std::vector<double> aux_target_;
    // The two tools share a wrist. Preserve the compiled body tree, solver state,
    // controller mapping and scene time when switching their shapes.
    struct ToolGeom {
        int id, contype, affinity;
        float alpha;
        bool active;
    };
    std::vector<ToolGeom> tool_geoms_;
    std::vector<std::pair<int, float>> geom_alpha_;
    bool tool_active_ = false;
    std::unique_ptr<ToolModel> tool_;
    mjModel *VisualModel() const { return tool_ ? tool_->VisualModel() : model; }
    mjData *VisualData() const { return tool_ ? tool_->VisualData() : data; }

    int scene_key_ = -1;  // 名为 scene_init 的关键帧，没有时为 -1

    // 控制器状态
    std::vector<double> target_pos_;
    std::vector<double> target_vel_;
    std::vector<double> current_kp_;
    std::vector<double> current_kd_;
    bool control_enabled_ = true;
    bool is_position_actuator_ = false;

    // 悬挂控制
    // 键盘输入与物理线程 Step 并发访问悬挂参数。
    std::atomic<bool> assist_enabled_{true};
    double assist_kp_ = 500.0;
    double assist_kd_ = 100.0;
    double gravity_compensation_ = 0.0;  // 整机重力前馈，Init 时按模型总质量自动计算
    std::atomic<double> target_assist_height_{0.75};   // 目标悬挂高度
    std::atomic<double> current_assist_height_{0.75};  // 当前悬挂高度（用于平滑过渡）

    // 仿真状态
    int step_count_ = 0;
    std::atomic<bool> window_alive_{true};

    // 鼠标状态
    bool button_left_ = false;
    bool button_middle_ = false;
    bool button_right_ = false;
    double last_x_ = 0;
    double last_y_ = 0;
    ObserveFn observe_fn_;
    std::function<void(void *)> overlay_;
    ScenePrepareFn scene_prepare_;
    SceneChangedFn scene_changed_;
    std::function<void(const std::string &)> restart_;
    std::atomic<bool> respawn_{false};
    bool initial_assist_ = true;
    std::vector<std::string> scene_files_;
    std::map<std::string, MujocoConfig> scene_configs_;  // 可切换场景各自的仿真参数，按文件名索引
    std::unique_ptr<SceneLoader> loader_;
    std::unique_ptr<SceneBundle> pending_view_;
    std::string view_path_;
    std::size_t selected_scene_ = 0;
    bool show_menu_ = false;

    void DrawSceneMenu(mjrRect viewport) const {
        std::string text = show_menu_ ? "Scenes  |  Up/Down: select  Enter: load  Esc: cancel" :
            (loader_ ? "Tab: Scenes  |  Backspace: Restart" : "Backspace: Restart");
        if (show_menu_) {
            for (std::size_t i = 0; i < scene_files_.size(); ++i) {
                text += i == selected_scene_ ? "\n> " : "\n  ";
                text += scene_files_[i];
                if (scene_files_[i] == view_path_) text += "  (active)";
            }
        }
        const auto status = loader_ ? loader_->StatusText() : std::string{};
        if (!status.empty()) text += "\n" + status;
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, text.c_str(), nullptr, &con);
    }

    void ToggleSceneMenu() {
        if (!loader_) return;
        show_menu_ = !show_menu_;
        if (show_menu_) {
            const auto it = std::find(scene_files_.begin(), scene_files_.end(), view_path_);
            selected_scene_ = it == scene_files_.end() ? 0 : static_cast<std::size_t>(it - scene_files_.begin());
        }
    }
    void SelectSceneOrAdjustHeight(bool up) {
        if (!show_menu_) {
            InputAdjustAssist(up ? 0.05 : -0.05);
            return;
        }
        const auto count = scene_files_.size();
        selected_scene_ = (selected_scene_ + (up ? count - 1 : 1)) % count;
    }
    void ConfirmScene() {
        if (!show_menu_) return;
        RequestScene(selected_scene_);
        show_menu_ = false;
    }
    void InputRestart() {
        show_menu_ = false;
        if (restart_) restart_(view_path_);
        else respawn_ = true;  // Standalone viewer: apply on the physics thread.
    }

    bool RequestScene(std::size_t i) {
        if (!loader_ || i >= scene_files_.size()) return false;
        const auto path = (fs::path(config.xml_path).parent_path() / scene_files_[i]).string();
        if (!loader_->Request(path, scene_prepare_)) return false;
        std::cout << "[MuJoCo] loading scene: " << scene_files_[i] << std::endl;
        return true;
    }

    // 初始高度和悬挂参数随场景；用户调过的悬挂高度只在场景默认值变化时重设
    void ApplySceneSettings(const MujocoConfig &scene) {
        config.init_height = scene.init_height;
        assist_kp_ = config.assist_kp = scene.assist_kp;
        assist_kd_ = config.assist_kd = scene.assist_kd;
        if (scene.assist_height != config.assist_height) {
            target_assist_height_ = config.assist_height = scene.assist_height;
        }
    }

    void ApplyScene() {
        if (!loader_) return;
        auto next = loader_->Take();
        if (!next) return;
        const auto settings = scene_configs_.find(fs::path(next->path).filename().string());
        if (settings != scene_configs_.end() && settings->second.sim_dt != config.sim_dt) {
            // 步长决定控制周期和物理步数的对应关系，运行中不更换
            std::cout << "[MuJoCo] kept current scene (different sim_dt, start the simulator with it): "
                    << next->path << std::endl;
            loader_->Release(std::move(next), false, "different sim_dt, start the simulator with it");
            return;
        }
        if (next->tool && !next->tool->Matches(config.num_dof, config.auxiliary.names)) {
            loader_->Release(std::move(next), false, "tool does not match configured auxiliary joints");
            return;
        }
        if (tool_ && tool_->Attached()) {
            loader_->Release(std::move(next), false, "exit manipulation and release the tool first");
            return;
        }
        if (!next->Transfer(model, data, tool_ || next->tool)) {
            std::cout << "[MuJoCo] kept current scene (incompatible robot or changed contact): "
                    << next->path << std::endl;
            loader_->Release(std::move(next), false);
            return;
        }
        std::swap(model, next->model);
        std::swap(data, next->data);
        tool_.swap(next->tool);
        BindTools(false);
        ResolveLayout();
        if (tool_) tool_->Project(data);
        gravity_compensation_ = RobotMass() * std::abs(model->opt.gravity[2]);
        if (settings != scene_configs_.end()) ApplySceneSettings(settings->second);
        SetActuationEnabled(control_enabled_);
        if (next->activate) next->activate();
        if (scene_changed_) scene_changed_(next->path);
        std::cout << "[MuJoCo] switched scene: " << next->path << " t=" << data->time << std::endl;
        if (!config.viewer) {
            loader_->Release(std::move(next), true);
            return;
        }
#if !defined(__riscv)
        for (const auto &[id, alpha] : geom_alpha_) next->view->geom_rgba[4 * id + 3] = alpha;
        mj_copyData(next->front, VisualModel(), VisualData());
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
#endif
        pending_view_ = std::move(next);  // K3 caller already holds data_mutex_.
    }

    // GL resources are only touched by the thread owning the window. Do not
    // hold the physics/snapshot mutex during texture uploads or resource disposal.
    void RefreshView() {
        std::unique_ptr<SceneBundle> next;
        {
#if defined(__riscv)
            std::lock_guard<std::mutex> lock(data_mutex_);
#else
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
#endif
            next = std::move(pending_view_);
            if (!next) return;
            view_path_ = fs::path(next->path).filename().string();
#if !defined(__riscv)
            std::swap(render_data_, next->front);
            std::swap(render_snapshot_, next->back);
            std::swap(render_model_, next->view);
            snapshot_ready_ = false;
#endif
        }
#if defined(__riscv)
        const mjModel *view = next->view;
#else
        const mjModel *view = render_model_;
#endif
        mjv_freeScene(&scn);
        mjv_makeScene(view, &scn, kMaxSceneObjects);
        mjr_makeContext(view, &con, mjFONTSCALE_100);
#if defined(__riscv)
        scn.flags[mjRND_SHADOW] = 0;
        scn.flags[mjRND_REFLECTION] = 0;
#endif
        loader_->Release(std::move(next), true);
    }

    // 执行器总开关：兼容 position/motor 等不同 actuator 类型
    void SetActuationEnabled(bool enabled) {
        if (!model) {
            return;
        }
        if (enabled) {
            model->opt.disableflags &= ~mjDSBL_ACTUATION;
        } else {
            model->opt.disableflags |= mjDSBL_ACTUATION;
        }
    }

    // ==================== 初始化 ====================

    void Init(const std::string &yaml_path,
            const std::string &robot_name,
            int num_dof,
            const std::string &xml_path,
            const std::vector<double> &default_joint_pos,
            const std::vector<double> &kp,
            const std::vector<double> &kd,
            bool assist,
            const AuxiliaryActuators &auxiliary) {
        // 加载 mujoco 自己的仿真参数
        config = MujocoConfig::FromYaml(yaml_path, robot_name, num_dof, xml_path);
        config.xml_path = fs::absolute(xml_path).lexically_normal().string();
        // Optional scene packs may not be installed. Offer only loadable paths in the menu.
        scene_files_.clear();
        for (const auto &file : ReadSceneFiles(yaml_path)) {
            const auto path = fs::path(config.xml_path).parent_path() / file;
            if (fs::is_regular_file(path)) {
                scene_files_.push_back(file);
                scene_configs_.emplace(file,
                    MujocoConfig::FromYaml(yaml_path, robot_name, num_dof, path.string()));
            }
        }
        view_path_ = fs::path(config.xml_path).filename().string();
        if (!scene_files_.empty())
            loader_ = std::make_unique<SceneLoader>(config.viewer, config.sim_dt, config.xml_path);
        // 机器人固有属性由调用方传入
        config.default_joint_pos = default_joint_pos;
        config.kp = kp;
        config.kd = kd;
        config.auxiliary = auxiliary;
        std::cout << "[MuJoCo] 机器人: " << config.name << std::endl;

        // 加载 MuJoCo 模型
        fs::path xml_file_path(config.xml_path);
        if (!fs::exists(xml_file_path)) {
            throw std::runtime_error("XML 文件不存在: " + xml_file_path.string());
        }

        std::string old_cwd = fs::current_path().string();
        fs::path xml_dir = xml_file_path.parent_path();
        if (fs::exists(xml_dir)) {
            fs::current_path(xml_dir);
        }

        char error[1000] = "";
        model = mj_loadXML(xml_file_path.filename().string().c_str(), nullptr, error, 1000);
        if (!model) {
            fs::current_path(old_cwd);
            throw std::runtime_error(std::string("MuJoCo 加载失败: ") + error);
        }

        data = mj_makeData(model);
        model->opt.timestep = config.sim_dt;
        fs::current_path(old_cwd);
        if (!data) throw std::runtime_error("could not allocate MuJoCo simulation data");

        // 解析浮动基座、身体关节和附属执行器在模型中的位置
        ResolveLayout();
        BindTools(false);

        // 检测执行器类型
        is_position_actuator_ = (config.num_dof > 0 && model->nu > 0 &&
            model->actuator_biastype[0] == mjBIAS_AFFINE);

        // 悬挂PD增益（从YAML配置加载，不同机器人可独立配置）
        assist_kp_ = config.assist_kp;
        assist_kd_ = config.assist_kd;
        // 整机重力前馈：按机器人自身的质量抵消重力，使悬挂稳态精确停在 assist_height
        gravity_compensation_ = RobotMass() * std::abs(model->opt.gravity[2]);

        // 初始化控制器
        target_pos_ = config.default_joint_pos;
        target_vel_.assign(config.num_dof, 0.0);
        current_kp_ = config.kp;
        current_kd_ = config.kd;
        control_enabled_ = true;
        SetActuationEnabled(true);
        initial_assist_ = assist;
        assist_enabled_ = assist;
        target_assist_height_ = config.assist_height;
        current_assist_height_ = config.assist_height;

        // x86：在此建窗口+GL 上下文；riscv64：推迟到渲染线程（见 RenderLoop）。
#if !defined(__riscv)
        if (config.viewer) {
            WindowInit();
        }
#endif

        if (config.viewer) {
            // 初始化渲染（mjv_* 纯 CPU，主线程；mjr_makeContext 需 GL 上下文）
            mjv_defaultCamera(&cam);
            cam.lookat[2] = kCameraLookatZ;
            cam.azimuth = kCameraAzimuth;
            cam.elevation = kCameraElevation;
            cam.distance = kCameraDistance;

            mjv_defaultOption(&opt);
            mjv_defaultScene(&scn);
            mjr_defaultContext(&con);

#if defined(__riscv)
            // riscv64（K3 PowerVR/gl4es）：关 MSAA、阴影。
            model->vis.quality.offsamples = 0;
            model->vis.quality.shadowsize = 0;
#endif

            mjv_makeScene(model, &scn, kMaxSceneObjects);
#if !defined(__riscv)
            mjr_makeContext(VisualModel(), &con, mjFONTSCALE_100);
            gl_ready_ = true;
            // 渲染不读取物理线程会修改的 model/data。
            render_model_ = mj_copyModel(nullptr, model);
            if (!render_model_) {
                throw std::runtime_error("failed to allocate MuJoCo render model");
            }
            render_data_ = mj_makeData(render_model_);
            render_snapshot_ = mj_makeData(render_model_);
            if (!render_data_ || !render_snapshot_) {
                throw std::runtime_error("failed to allocate MuJoCo render snapshots");
            }
#else
            // riscv：mjr_makeContext 在渲染线程内调用（GL 上下文归该线程）；这里只设场景渲染标志
            scn.flags[mjRND_SHADOW] = 0;
            scn.flags[mjRND_REFLECTION] = 0;
#endif
        }

        tool_ = ToolModel::Prepare(config.xml_path, model, data);
        if (tool_) {
            if (!tool_->Matches(config.num_dof, config.auxiliary.names))
                throw std::runtime_error("detachable tool requires configured auxiliary joints");
            SwitchTool(false, true);
        }
        PrintInfo();
    }

    void PrintInfo() {
        std::cout << "[MuJoCo] 仿真频率: " << static_cast<int>(1.0 / model->opt.timestep) << " Hz"
                << std::endl;
        std::cout << "[MuJoCo] 自由度: " << config.num_dof << std::endl;
        std::cout << "[MuJoCo] 悬挂保护: " << (assist_enabled_ ? "启用" : "禁用")
                << " (高度: " << current_assist_height_ << "m)" << std::endl;
        std::cout << "[MuJoCo] 可视化: " << (config.viewer ? "启用" : "禁用") << std::endl;
        std::cout << "[MuJoCo] 按 Ctrl+C 退出" << std::endl;
        if (config.viewer) {
            std::cout << "[MuJoCo] 按 F 键切换悬挂保护" << std::endl;
            std::cout << "[MuJoCo] 按 ↑/↓ 键调节悬挂高度 (±5cm)" << std::endl;
            std::cout << "[MuJoCo] 按 R 键重置悬挂高度到默认值" << std::endl;
            if (loader_) std::cout << "[MuJoCo] Tab: scenes; Up/Down: select; Enter: load; Esc: cancel" << std::endl;
        }
    }

    // 机器人的浮动基座：首个执行器所在运动链的根部 free 关节；模型没有执行器时取首个 free 关节。
    int FindFloatingBaseJoint() const {
        if (model->nu > 0 && config.num_dof > 0 && model->actuator_trntype[0] == mjTRN_JOINT) {
            const int root = model->body_rootid[model->jnt_bodyid[model->actuator_trnid[0]]];
            if (model->body_jntnum[root] > 0 &&
                model->jnt_type[model->body_jntadr[root]] == mjJNT_FREE) {
                return model->body_jntadr[root];
            }
            return -1;
        }
        for (int i = 0; i < model->njnt; i++) {
            if (model->jnt_type[i] == mjJNT_FREE) {
                return i;
            }
        }
        return -1;
    }

    // 机器人的质量：浮动基座所在运动树的全部刚体，不含场景中的其他物体。
    double RobotMass() const {
        if (!has_floating_base_) {
            return mj_getTotalmass(model);
        }
        const int root = model->body_rootid[base_body_id_];
        double mass = 0.0;
        for (int i = 1; i < model->nbody; i++) {
            if (model->body_rootid[i] == root) {
                mass += model->body_mass[i];
            }
        }
        return mass;
    }

    void ResolveLayout() {
        const int base_joint = FindFloatingBaseJoint();
        // 没有执行器的模型沿用原判据：qpos 比关节数多即带浮动基座
        has_floating_base_ = base_joint >= 0 && (model->nu > 0 || model->nq > config.num_dof);
        base_body_id_ = has_floating_base_ ? model->jnt_bodyid[base_joint] : 1;
        base_qpos_adr_ = has_floating_base_ ? model->jnt_qposadr[base_joint] : 0;
        base_dof_adr_ = has_floating_base_ ? model->jnt_dofadr[base_joint] : 0;

        // 身体关节：前 num_dof 个执行器的传动关节；缺少执行器的关节按连续排布读取
        const int legacy_qpos = has_floating_base_ ? base_qpos_adr_ + 7 : 0;
        const int legacy_dof = has_floating_base_ ? base_dof_adr_ + 6 : 0;
        joint_qpos_adr_.resize(config.num_dof);
        joint_dof_adr_.resize(config.num_dof);
        for (int i = 0; i < config.num_dof; i++) {
            if (i < model->nu) {
                if (model->actuator_trntype[i] != mjTRN_JOINT) {
                    throw std::runtime_error("[MuJoCo] 第 " + std::to_string(i) +
                        " 个执行器不是关节传动，无法对应身体关节");
                }
                const int joint = model->actuator_trnid[2 * i];
                joint_qpos_adr_[i] = model->jnt_qposadr[joint];
                joint_dof_adr_[i] = model->jnt_dofadr[joint];
            } else {
                joint_qpos_adr_[i] = legacy_qpos + i;
                joint_dof_adr_[i] = legacy_dof + i;
            }
            if (joint_qpos_adr_[i] >= model->nq || joint_dof_adr_[i] >= model->nv) {
                throw std::runtime_error("[MuJoCo] 模型的关节数少于 num_dof");
            }
        }

        scene_key_ = mj_name2id(model, mjOBJ_KEY, "scene_init");
        ResolveAuxiliary();
    }

    void BindTools(bool active) {
        const auto *visual = VisualModel();
        tool_geoms_.clear();
        geom_alpha_.clear();
        for (int i = 0; i < visual->ngeom; ++i) {
            const char *name = mj_id2name(visual, mjOBJ_GEOM, i);
            if (!name) continue;
            const std::string_view tag(name);
            const bool attached = tag.find("aux_active_") == 0;
            if (!attached && tag.find("aux_idle_") != 0) continue;
            tool_geoms_.push_back({i, visual->geom_contype[i], visual->geom_conaffinity[i],
                visual->geom_rgba[4 * i + 3], attached});
        }
        geom_alpha_.reserve(tool_geoms_.size());
        tool_active_ = !active;
        SetTool(active);
    }

    void SetTool(bool active) {
        if (tool_active_ == active) return;
        auto *visual = VisualModel();
        tool_active_ = active;
        geom_alpha_.clear();
        for (const auto &geom : tool_geoms_) {
            const bool enabled = active == geom.active;
            const int i = geom.id;
            visual->geom_contype[i] = enabled ? geom.contype : 0;
            visual->geom_conaffinity[i] = enabled ? geom.affinity : 0;
            visual->geom_rgba[4 * i + 3] = enabled ? geom.alpha : 0.0F;
            geom_alpha_.emplace_back(i, visual->geom_rgba[4 * i + 3]);
        }
    }

    void SwitchTool(bool attach, bool reset = false) {
        if (!tool_ || tool_->Attached() == attach) return;
        if (attach && !reset && has_floating_base_ && (mju_norm3(data->qvel + base_dof_adr_) > 0.4 ||
                mju_norm3(data->qvel + base_dof_adr_ + 3) > 1.0)) return;
        if (attach) SetTool(true);
        if (!tool_->Exchange(model, data, attach, reset)) {
            if (attach) SetTool(false);
            return;
        }
        if (!attach) SetTool(false);
        ResolveLayout();
        gravity_compensation_ = RobotMass() * std::abs(model->opt.gravity[2]);
        SetActuationEnabled(control_enabled_);
        tool_->Project(data);
        std::cout << "[MuJoCo] tool " << (attach ? "attached" : "detached") << " nu=" << model->nu
            << " robot_mass=" << RobotMass() << " t=" << data->time << std::endl;
    }

    void ResolveAuxiliary() {
        auto &aux = config.auxiliary;
        const size_t count = aux.names.size();
        aux_actuator_.clear();
        aux_qpos_adr_.clear();
        aux_dof_adr_.clear();
        aux_target_.clear();
        if (count == 0) {
            return;
        }
        if (aux.default_pos.empty()) {
            aux.default_pos.assign(count, 0.0);
        }
        if (aux.default_pos.size() != count || aux.kp.size() != count || aux.kd.size() != count) {
            throw std::runtime_error("[MuJoCo] 附属执行器的 default_pos / kp / kd 大小须与 names 相同");
        }
        std::vector<int> ids(count);
        size_t found = 0;
        std::string missing;
        for (size_t i = 0; i < count; i++) {
            ids[i] = mj_name2id(model, mjOBJ_ACTUATOR, aux.names[i].c_str());
            if (ids[i] >= 0) {
                found++;
            } else if (missing.empty()) {
                missing = aux.names[i];
            }
        }
        if (found == 0) {
            if (!tool_) std::cout << "[MuJoCo] 模型不含附属执行器，附属关节不可用" << std::endl;
            return;
        }
        if (found != count) {
            throw std::runtime_error("[MuJoCo] 模型缺少附属执行器: " + missing);
        }
        for (size_t i = 0; i < count; i++) {
            if (ids[i] < config.num_dof || model->actuator_trntype[ids[i]] != mjTRN_JOINT) {
                throw std::runtime_error("[MuJoCo] 附属执行器须排在身体执行器之后并采用关节传动: " +
                    aux.names[i]);
            }
            const int joint = model->actuator_trnid[2 * ids[i]];
            aux_actuator_.push_back(ids[i]);
            aux_qpos_adr_.push_back(model->jnt_qposadr[joint]);
            aux_dof_adr_.push_back(model->jnt_dofadr[joint]);
        }
        aux_target_ = aux.default_pos;
        std::cout << "[MuJoCo] 附属执行器: " << count << std::endl;
    }

    // ==================== 窗口 / GL 后端 ====================

    // 创建窗口与桌面 GL 上下文。
    // riscv64：X11 窗口 + 老式 glXCreateContext，经 gl4es 把桌面 GL 翻译到 PowerVR GLES。
    // x86_64：GLFW。
    void WindowInit() {
#if defined(__riscv)
        // gl4es 运行时配置，须在首个 GLX 调用（下方 glXChooseVisual）前设置，gl4es 惰性初始化时读取。
        // 第三参 0：不覆盖调用方已显式设置的值。
        setenv("LIBGL_GL", "21", 0);  // gl4es 声称支持的桌面 GL 版本 = 2.1
        setenv("LIBGL_ES", "2", 0);   // gl4es 翻译目标后端 = GLES 2.0
        XInitThreads();  // 渲染线程内做 X11 调用，须先开启 Xlib 多线程支持
        x_display_ = XOpenDisplay(nullptr);
        if (!x_display_) {
            throw std::runtime_error("无法打开 X11 Display（须在带显示的桌面会话内运行，检查 DISPLAY）");
        }
        // 含 stencil（MuJoCo 渲染器需要模板缓冲，缺失会导致地面等区域渲染异常）
        int attribs[] = {GLX_RGBA, GLX_DEPTH_SIZE, 24, GLX_STENCIL_SIZE, 8, GLX_DOUBLEBUFFER, None};
        XVisualInfo *vi = glXChooseVisual(x_display_, DefaultScreen(x_display_), attribs);
        if (!vi) {
            throw std::runtime_error("glXChooseVisual 失败");
        }
        Window root = DefaultRootWindow(x_display_);
        XSetWindowAttributes swa;
        swa.colormap = XCreateColormap(x_display_, root, vi->visual, AllocNone);
        swa.event_mask = ExposureMask | KeyPressMask | ButtonPressMask | ButtonReleaseMask |
                        PointerMotionMask | StructureNotifyMask;
        x_window_ = XCreateWindow(x_display_, root, 0, 0, kWindowWidth, kWindowHeight, 0, vi->depth,
                                InputOutput, vi->visual, CWColormap | CWEventMask, &swa);
        XStoreName(x_display_, x_window_, "MuJoCo Simulator");
        wm_delete_ = XInternAtom(x_display_, "WM_DELETE_WINDOW", False);
        XSetWMProtocols(x_display_, x_window_, &wm_delete_, 1);
        XMapWindow(x_display_, x_window_);
        glx_ctx_ = glXCreateContext(x_display_, vi, nullptr, GL_TRUE);
        XFree(vi);
        if (!glx_ctx_) {
            throw std::runtime_error("glXCreateContext 失败（gl4es libGL 未生效？确认已随构建装入 staging/lib）");
        }
        glXMakeCurrent(x_display_, x_window_, glx_ctx_);
        std::cout << "[MuJoCo] 渲染后端: X11/GLX + gl4es (PowerVR 硬件 GLES)" << std::endl;
#else
        if (!glfwInit()) {
            throw std::runtime_error("GLFW 初始化失败");
        }
        window =
            glfwCreateWindow(kWindowWidth, kWindowHeight, "MuJoCo Simulator", nullptr, nullptr);
        if (!window) {
            throw std::runtime_error("GLFW 创建窗口失败");
        }
        glfwMakeContextCurrent(window);
        glfwSwapInterval(1);
#if GLFW_VERSION_MAJOR > 3 || (GLFW_VERSION_MAJOR == 3 && GLFW_VERSION_MINOR >= 2)
        glfwSetWindowAttrib(window, GLFW_FLOATING, GLFW_TRUE);
#endif
        glfwSetWindowUserPointer(window, this);
        glfwSetKeyCallback(window, KeyCallback);
        glfwSetCursorPosCallback(window, MouseMove);
        glfwSetMouseButtonCallback(window, MouseButton);
        glfwSetScrollCallback(window, Scroll);
        std::cout << "[MuJoCo] 渲染后端: GLFW" << std::endl;
#endif
    }

    // ---- 共享输入语义（GLFW 回调与 X11 事件循环共用） ----
    const mjModel *CameraModel() const {
#if defined(__riscv)
        return model;
#else
        return render_model_;
#endif
    }

    void InputToggleAssist() {
        assist_enabled_ = !assist_enabled_;
        std::cout << "\n[MuJoCo] 悬挂保护: " << (assist_enabled_ ? "启用" : "禁用") << std::endl;
    }
    void InputAdjustAssist(double delta) {
        AdjustAssistHeight(delta);
        std::cout << "\n[MuJoCo] 目标悬挂高度: " << GetAssistHeight() << "m"
                << " (当前: " << GetCurrentAssistHeight() << "m)" << std::endl;
    }
    void InputResetAssist() {
        SetAssistHeight(config.assist_height);
        std::cout << "\n[MuJoCo] 重置悬挂高度到默认值: " << GetAssistHeight() << "m" << std::endl;
    }
    void InputDrag(double dx, double dy, int height, bool shift) {
#if defined(__riscv)
        std::lock_guard<std::mutex> lock(data_mutex_);
#endif
        if (!button_left_ && !button_middle_ && !button_right_) {
            return;
        }
        if (height <= 0) {
            height = 1;
        }
        mjtMouse action;
        if (button_right_) {
            action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
        } else if (button_left_) {
            action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
        } else {
            action = mjMOUSE_ZOOM;
        }
        mjv_moveCamera(CameraModel(), action, dx / height, dy / height, &scn, &cam);
    }
    void InputScroll(double yoffset) {
#if defined(__riscv)
        std::lock_guard<std::mutex> lock(data_mutex_);
#endif
        mjv_moveCamera(CameraModel(), mjMOUSE_ZOOM, 0, 0.05 * yoffset, &scn, &cam);
    }

#if defined(__riscv)
    // 处理 X11 事件队列（替代 glfwPollEvents），分发键鼠到共享输入语义
    void ProcessX11Events() {
        while (XPending(x_display_)) {
            XEvent ev;
            XNextEvent(x_display_, &ev);
            switch (ev.type) {
                case ConfigureNotify:
                    win_width_ = ev.xconfigure.width;
                    win_height_ = ev.xconfigure.height;
                    break;
                case KeyPress: {
                    KeySym ks = XLookupKeysym(&ev.xkey, 0);
                    if (ks == XK_Tab) {
                        ToggleSceneMenu();
                    } else if (ks == XK_BackSpace) {
                        InputRestart();
                    } else if (ks == XK_Return || ks == XK_KP_Enter) {
                        ConfirmScene();
                    } else if (ks == XK_f || ks == XK_F) {
                        InputToggleAssist();
                    } else if (ks == XK_Up) {
                        SelectSceneOrAdjustHeight(true);
                    } else if (ks == XK_Down) {
                        SelectSceneOrAdjustHeight(false);
                    } else if (ks == XK_r || ks == XK_R) {
                        InputResetAssist();
                    } else if (ks == XK_Escape) {
                        if (show_menu_) show_menu_ = false;
                        else should_close_ = true;
                    }
                    break;
                }
                case ButtonPress:
                    if (ev.xbutton.button == Button1) {
                        button_left_ = true;
                    } else if (ev.xbutton.button == Button2) {
                        button_middle_ = true;
                    } else if (ev.xbutton.button == Button3) {
                        button_right_ = true;
                    } else if (ev.xbutton.button == Button4) {
                        InputScroll(1.0);
                    } else if (ev.xbutton.button == Button5) {
                        InputScroll(-1.0);
                    }
                    last_x_ = ev.xbutton.x;
                    last_y_ = ev.xbutton.y;
                    break;
                case ButtonRelease:
                    if (ev.xbutton.button == Button1) {
                        button_left_ = false;
                    } else if (ev.xbutton.button == Button2) {
                        button_middle_ = false;
                    } else if (ev.xbutton.button == Button3) {
                        button_right_ = false;
                    }
                    break;
                case MotionNotify: {
                    double x = ev.xmotion.x;
                    double y = ev.xmotion.y;
                    double dx = x - last_x_;
                    double dy = y - last_y_;
                    last_x_ = x;
                    last_y_ = y;
                    bool shift = (ev.xmotion.state & ShiftMask) != 0;
                    InputDrag(dx, dy, win_height_, shift);
                    break;
                }
                case ClientMessage:
                    if (static_cast<Atom>(ev.xclient.data.l[0]) == wm_delete_) {
                        should_close_ = true;
                    }
                    break;
                default:
                    break;
            }
        }
    }

    // 渲染线程：独占 GL 上下文（窗口/上下文/mjr_makeContext 都在本线程建立）。
    void RenderLoop() {
        try {
            WindowInit();  // 本线程创建 X11 窗口 + GLX 上下文 + glXMakeCurrent
            mjr_makeContext(VisualModel(), &con, mjFONTSCALE_100);
            gl_ready_ = true;
            while (render_running_ && !should_close_) {
                if (loader_) RefreshView();
                {
                    std::lock_guard<std::mutex> lk(data_mutex_);
                    if (pending_view_) continue;
                    mjv_updateScene(VisualModel(), VisualData(), &opt, nullptr, &cam, mjCAT_ALL, &scn);
                }
                mjrRect viewport = {0, 0, win_width_, win_height_};
                if (overlay_) overlay_(&scn);
                mjr_render(viewport, &scn, &con);
                DrawSceneMenu(viewport);
                glXSwapBuffers(x_display_, x_window_);
                ProcessX11Events();
            }
            glXMakeCurrent(x_display_, None, nullptr);  // 退出前释放上下文，便于主线程清理
        } catch (const std::exception &e) {
            std::cerr << "[MuJoCo] 渲染线程异常: " << e.what() << std::endl;
            should_close_ = true;
        }
    }

    void StartRenderThread() {
        render_running_ = true;
        render_thread_ = std::thread(&Impl::RenderLoop, this);
    }

    void StopRenderThread() {
        render_running_ = false;
        if (render_thread_.joinable()) {
            render_thread_.join();
        }
    }
#endif

    // ==================== GLFW 回调（仅 x86；riscv 走 ProcessX11Events） ====================

#if !defined(__riscv)
    static void KeyCallback(GLFWwindow *win, int key, int scancode, int act, int mods) {
        auto *impl = static_cast<Impl *>(glfwGetWindowUserPointer(win));
        if (act != GLFW_PRESS) {
            return;
        }
        if (key == GLFW_KEY_TAB) {
            impl->ToggleSceneMenu();
        } else if (key == GLFW_KEY_BACKSPACE) {
            impl->InputRestart();
        } else if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) {
            impl->ConfirmScene();
        } else if (key == GLFW_KEY_ESCAPE) {
            impl->show_menu_ = false;
        } else if (key == GLFW_KEY_F) {
            impl->InputToggleAssist();
        } else if (key == GLFW_KEY_UP) {
            impl->SelectSceneOrAdjustHeight(true);
        } else if (key == GLFW_KEY_DOWN) {
            impl->SelectSceneOrAdjustHeight(false);
        } else if (key == GLFW_KEY_R) {
            impl->InputResetAssist();
        }
    }

    static void MouseButton(GLFWwindow *win, int button, int act, int mods) {
        auto *impl = static_cast<Impl *>(glfwGetWindowUserPointer(win));
        impl->button_left_ = (glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
        impl->button_middle_ = (glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
        impl->button_right_ = (glfwGetMouseButton(win, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
        glfwGetCursorPos(win, &impl->last_x_, &impl->last_y_);
    }

    static void MouseMove(GLFWwindow *win, double xpos, double ypos) {
        auto *impl = static_cast<Impl *>(glfwGetWindowUserPointer(win));
        double dx = xpos - impl->last_x_;
        double dy = ypos - impl->last_y_;
        impl->last_x_ = xpos;
        impl->last_y_ = ypos;
        int width, height;
        glfwGetWindowSize(win, &width, &height);
        bool shift = (glfwGetKey(win, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                    glfwGetKey(win, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);
        impl->InputDrag(dx, dy, height, shift);
    }

    static void Scroll(GLFWwindow *win, double xoffset, double yoffset) {
        auto *impl = static_cast<Impl *>(glfwGetWindowUserPointer(win));
        impl->InputScroll(yoffset);
    }
#endif

    // ==================== 仿真控制 ====================

    void Reset() {
        if (tool_) SwitchTool(false, true);
        else SetTool(false);
        // 首先重置所有 qpos：场景带 scene_init 关键帧时取关键帧，否则取模型默认值
        mju_copy(data->qpos,
            scene_key_ >= 0 ? model->key_qpos + scene_key_ * model->nq : model->qpos0, model->nq);
        if (tool_) tool_->ResetPose(data);

        // 设置浮动基座位置
        if (has_floating_base_) {
            mjtNum *base = data->qpos + base_qpos_adr_;
            base[0] = 0;
            base[1] = 0;
            base[2] = config.init_height;
            base[3] = 1;  // w
            base[4] = 0;  // x
            base[5] = 0;  // y
            base[6] = 0;  // z
        }

        // 根据 actuator->joint 映射设置关节位置
        for (int i = 0; i < model->nu && i < config.num_dof; i++) {
            data->qpos[joint_qpos_adr_[i]] = config.default_joint_pos[i];
        }
        for (size_t i = 0; i < aux_actuator_.size(); i++) {
            data->qpos[aux_qpos_adr_[i]] = config.auxiliary.default_pos[i];
        }
        if (!aux_actuator_.empty()) {
            aux_target_ = config.auxiliary.default_pos;
        }

        mju_zero(data->qvel, model->nv);
        for (int i = 0; i < model->neq; ++i) data->eq_active[i] = model->eq_active0[i];
        mj_forward(model, data);
        if (tool_) tool_->Project(data);
        step_count_ = 0;
        target_pos_ = config.default_joint_pos;
        target_vel_.assign(config.num_dof, 0.0);
        current_kp_ = config.kp;
        current_kd_ = config.kd;
        control_enabled_ = true;
        SetActuationEnabled(true);
        target_assist_height_ = config.assist_height;
        current_assist_height_ = config.assist_height;
    }

    void UpdateAssistHeight() {
        if (!assist_enabled_)
            return;

        // 平滑过渡到目标悬挂高度
        double height_diff = target_assist_height_ - current_assist_height_;
        double max_change = MujocoConfig::kAssistHeightRate * model->opt.timestep;

        if (std::abs(height_diff) > max_change) {
            // 仅物理线程写 current_assist_height_；atomic<double> 在 C++17 无 += 运算符
            current_assist_height_ = current_assist_height_ + std::copysign(max_change, height_diff);
        } else {
            current_assist_height_ = target_assist_height_.load();
        }

        // 无高度限制，可以无限调节
    }

    void ApplyAssistForce() {
        if (!has_floating_base_ || !assist_enabled_) {
            if (has_floating_base_) {
                for (int i = 0; i < 6; i++) {
                    data->xfrc_applied[base_body_id_ * 6 + i] = 0;
                }
            }
            return;
        }

        // 悬挂保护力限制（根据 assist_kp_ 自适应缩放）
        const double max_force_xy = std::max(100.0, assist_kp_ * kForceScaleXY);
        const double max_force_z = std::max(1000.0, assist_kp_ * kForceScaleZ);
        const double max_force_rot = std::max(50.0, assist_kp_ * kForceScaleRot);

        const mjtNum *base_pos = data->qpos + base_qpos_adr_;
        const mjtNum *base_vel = data->qvel + base_dof_adr_;

        // 位置恢复力 (x, y)
        for (int i = 0; i < 2; i++) {
            double force = -assist_kp_ * 0.5 * base_pos[i] - assist_kd_ * 0.5 * base_vel[i];
            ClipValue(force, max_force_xy);
            data->xfrc_applied[base_body_id_ * 6 + i] = force;
        }

        // z 方向悬挂（使用当前悬挂高度）+ 重力补偿
        double force_z =
            assist_kp_ * (current_assist_height_ - base_pos[2]) - assist_kd_ * base_vel[2];
        ClipValue(force_z, max_force_z);
        data->xfrc_applied[base_body_id_ * 6 + 2] = force_z + gravity_compensation_;

        // 姿态恢复力
        const mjtNum *q = base_pos + 3;
        double roll =
            std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
        double pitch = std::asin(std::clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1.0, 1.0));
        double yaw =
            std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));

        double angles[3] = {roll, pitch, yaw};
        for (int i = 0; i < 3; i++) {
            double force = -assist_kp_ * angles[i] - assist_kd_ * base_vel[3 + i];
            ClipValue(force, max_force_rot);
            data->xfrc_applied[base_body_id_ * 6 + 3 + i] = force;
        }
    }

    void ApplyControl() {
        if (!control_enabled_) {
            // 掉电语义：完全关闭 actuator 力（兼容 position actuator）
            SetActuationEnabled(false);
            // 实现掉电：直接清零执行器控制值
            for (int i = 0; i < model->nu; i++) {
                data->ctrl[i] = 0;
            }
            return;
        }

        // 恢复 actuator 力
        SetActuationEnabled(true);

        for (int i = 0; i < model->nu && i < config.num_dof; i++) {
            const int qpos_adr = joint_qpos_adr_[i];
            const int qvel_adr = joint_dof_adr_[i];

            if (is_position_actuator_) {
                data->ctrl[i] = target_pos_[i];
            } else if (static_cast<int>(current_kp_.size()) > i &&
                static_cast<int>(current_kd_.size()) > i) {
                double pos_error = target_pos_[i] - data->qpos[qpos_adr];
                double vel_error = target_vel_[i] - data->qvel[qvel_adr];
                data->ctrl[i] = current_kp_[i] * pos_error + current_kd_[i] * vel_error;
            } else {
                data->ctrl[i] = 0.0;  // kp/kd 未配置时关节被动（assist 兜底）
            }
        }

        // 附属执行器：position 执行器写目标位置，motor 执行器按配置的 PD 计算力矩
        for (size_t i = 0; i < aux_actuator_.size(); i++) {
            const int actuator = aux_actuator_[i];
            if (model->actuator_biastype[actuator] == mjBIAS_AFFINE) {
                data->ctrl[actuator] = aux_target_[i];
            } else {
                data->ctrl[actuator] =
                    config.auxiliary.kp[i] * (aux_target_[i] - data->qpos[aux_qpos_adr_[i]]) -
                    config.auxiliary.kd[i] * data->qvel[aux_dof_adr_[i]];
            }
        }
    }

    void Step() {
        // 悬挂高度平滑过渡
        UpdateAssistHeight();

        ApplyAssistForce();
        ApplyControl();
        mj_step(model, data);
        if (tool_) tool_->Project(data);
        step_count_++;
    }

#if !defined(__riscv)
    void PublishRenderSnapshot() {
        // 画面允许丢帧；物理步进和通信不等待渲染方交换快照。
        std::unique_lock<std::mutex> lock(snapshot_mutex_, std::try_to_lock);
        if (!lock.owns_lock() || pending_view_) return;
        mj_copyData(render_snapshot_, VisualModel(), VisualData());
        snapshot_alpha_ = geom_alpha_;
        snapshot_ready_ = true;
    }

    // riscv 下渲染由 RenderLoop 在独立线程负责，不走此路径。
    void Render() {
        if (loader_) RefreshView();
        {
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            if (snapshot_ready_) {
                std::swap(render_data_, render_snapshot_);
                for (const auto &[id, alpha] : snapshot_alpha_) render_model_->geom_rgba[4 * id + 3] = alpha;
                snapshot_ready_ = false;
            }
        }
        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjv_updateScene(render_model_, render_data_, &opt, nullptr, &cam, mjCAT_ALL, &scn);
        if (overlay_) overlay_(&scn);
        mjr_render(viewport, &scn, &con);
        DrawSceneMenu(viewport);
        glfwSwapBuffers(window);
        glfwPollEvents();
        window_alive_ = !glfwWindowShouldClose(window);
    }
#endif

    bool IsAlive() const {
        if (!config.viewer) {
            return true;
        }
#if defined(__riscv)
        // 窗口在渲染线程创建，物理循环以 render_running_ 为存活依据（窗口关闭→should_close_）
        return render_running_ && !should_close_;
#else
        return window_alive_;
#endif
    }

    // 悬挂高度控制
    void SetAssistHeight(double height) {
        target_assist_height_ = height;
    }

    void AdjustAssistHeight(double delta) {
        SetAssistHeight(target_assist_height_ + delta);
    }

    double GetAssistHeight() const {
        return target_assist_height_;
    }

    double GetCurrentAssistHeight() const {
        return current_assist_height_;
    }

    SimState GetState() const {
        SimState state;
        state.num_dof = config.num_dof;
        state.joint_pos.resize(config.num_dof, 0.0);
        state.joint_vel.resize(config.num_dof, 0.0);

        // 关节状态
        for (int i = 0; i < config.num_dof; i++) {
            state.joint_pos[i] = data->qpos[joint_qpos_adr_[i]];
            state.joint_vel[i] = data->qvel[joint_dof_adr_[i]];
        }
        const size_t aux_count = aux_actuator_.size();
        state.aux_joint_pos.resize(aux_count);
        state.aux_joint_vel.resize(aux_count);
        for (size_t i = 0; i < aux_count; i++) {
            state.aux_joint_pos[i] = data->qpos[aux_qpos_adr_[i]];
            state.aux_joint_vel[i] = data->qvel[aux_dof_adr_[i]];
        }

        if (has_floating_base_) {
            const mjtNum *base_pos = data->qpos + base_qpos_adr_;
            const mjtNum *base_vel = data->qvel + base_dof_adr_;
            // 基座位置
            for (int i = 0; i < 3; i++)
                state.base_pos[i] = base_pos[i];
            // 基座姿态（四元数）
            for (int i = 0; i < 4; i++)
                state.base_quat[i] = base_pos[3 + i];
            // 基座速度（线速度 + 角速度）
            for (int i = 0; i < 6; i++)
                state.base_vel[i] = base_vel[i];

            // 更新 IMU 数据（从 base_quat 和 base_vel 计算 rpy 和 gyro）
            ComputeImuData(state);
        }
        // 无浮动基座：基座状态、rpy 和 gyro 保持默认值（零）

        state.time = data->time;
        return state;
    }

    void Observe() const {
        if (!observe_fn_) {
            return;
        }
        ObserveFrame frame;
        frame.model = model;
        frame.data = data;
        frame.base_body_id = base_body_id_;
        frame.geom_alpha = &geom_alpha_;
        frame.visual_model = VisualModel();
        frame.visual_data = VisualData();
        observe_fn_(GetState(), frame);
    }

    void Cleanup() {
#if defined(__riscv)
        // 确保渲染线程已停（正常 Run 结束时已 join；此处兜底）
        render_running_ = false;
        if (render_thread_.joinable()) {
            render_thread_.join();
        }
        // 渲染线程退出时已释放上下文；主线程取回以便释放 GL 资源
        if (gl_ready_ && x_display_ && glx_ctx_) {
            glXMakeCurrent(x_display_, x_window_, glx_ctx_);
        }
#endif
        if (gl_ready_) {
            mjv_freeScene(&scn);
            mjr_freeContext(&con);
            gl_ready_ = false;
        }
#if !defined(__riscv)
        if (render_data_) {
            mj_deleteData(render_data_);
            render_data_ = nullptr;
        }
        if (render_snapshot_) {
            mj_deleteData(render_snapshot_);
            render_snapshot_ = nullptr;
        }
        if (render_model_) {
            mj_deleteModel(render_model_);
            render_model_ = nullptr;
        }
#endif
        if (data) {
            mj_deleteData(data);
            data = nullptr;
        }
        if (model) {
            mj_deleteModel(model);
            model = nullptr;
        }
#if defined(__riscv)
        if (glx_ctx_) {
            glXMakeCurrent(x_display_, None, nullptr);
            glXDestroyContext(x_display_, glx_ctx_);
            glx_ctx_ = nullptr;
        }
        if (x_window_) {
            XDestroyWindow(x_display_, x_window_);
            x_window_ = 0;
        }
        if (x_display_) {
            XCloseDisplay(x_display_);
            x_display_ = nullptr;
        }
#else
        if (window) {
            glfwDestroyWindow(window);
            window = nullptr;
        }
        glfwTerminate();
#endif
    }
};

// ==================== Simulator 公开接口实现 ====================

Simulator::Simulator(const std::string &yaml_path,
                    const std::string &robot_name,
                    int num_dof,
                    const std::string &xml_path,
                    const std::vector<double> &default_joint_pos,
                    const std::vector<double> &kp,
                    const std::vector<double> &kd,
                    bool assist,
                    const AuxiliaryActuators &auxiliary)
    : impl_(std::make_unique<Impl>()) {
    try {
        impl_->Init(yaml_path, robot_name, num_dof, xml_path, default_joint_pos, kp, kd, assist,
            auxiliary);
    } catch (...) {
        impl_->Cleanup();
        throw;
    }
}

Simulator::~Simulator() {
    impl_->Cleanup();
}

void Simulator::ReleaseEquality(const std::string &name) {
    if (active_step != this)
        throw std::logic_error("ReleaseEquality requires this simulator's StepFn");
    const int id = mj_name2id(impl_->model, mjOBJ_EQUALITY, name.c_str());
    if (id < 0) throw std::invalid_argument("unknown MuJoCo equality: " + name);
    impl_->data->eq_active[id] = 0;
}

void Simulator::Reset() {
    impl_->Reset();
}

void Simulator::Run(StepFn step_fn, std::function<bool()> continue_fn, double duration) {
    impl_->Reset();

    auto start_time = std::chrono::steady_clock::now();
    const auto step_period = std::chrono::duration_cast<
        std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(impl_->model->opt.timestep));

    const auto run_physics = [&]() {
        auto next_step_time = start_time;
#if !defined(__riscv)
        auto next_snapshot_time = start_time;
#endif
        while (impl_->IsAlive()) {
            if (continue_fn && !continue_fn())
                break;

            if (duration > 0 && std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - start_time).count() >= duration)
                break;

            {
#if defined(__riscv)
                // K3 渲染仅在 mjv_updateScene 读取物理数据时持锁。
                std::lock_guard<std::mutex> lock(impl_->data_mutex_);
#endif
                impl_->ApplyScene();
                if (impl_->respawn_.exchange(false)) {
                    mj_resetData(impl_->model, impl_->data);
                    impl_->Reset();
                    impl_->assist_enabled_ = impl_->initial_assist_;
                }
                if (step_fn) {
                    std::optional<SimControl> cmd;
                    {
                        StepScope scope(this);
                        cmd = step_fn(impl_->GetState());
                    }
                    if (cmd.has_value()) {
                        SetControl(cmd.value());
                    }
                }
                impl_->Step();
                impl_->Observe();
            }
#if !defined(__riscv)
            const auto now = std::chrono::steady_clock::now();
            if (impl_->config.viewer && now >= next_snapshot_time) {
                impl_->PublishRenderSnapshot();
                next_snapshot_time = now + kRenderPeriod;
            }
#endif
            next_step_time += step_period;
            // A slow scene may fall far behind wall time. Never replay that backlog at
            // full CPU speed against a controller that still runs on a real-time clock.
            const auto finished = std::chrono::steady_clock::now();
            if (finished - next_step_time > 2 * step_period) next_step_time = finished;
            std::this_thread::sleep_until(next_step_time);
        }
    };

#if defined(__riscv)
    if (impl_->config.viewer) {
        impl_->StartRenderThread();
    }
    try {
        run_physics();
    } catch (...) {
        impl_->StopRenderThread();
        throw;
    }
    if (impl_->config.viewer) {
        impl_->StopRenderThread();
    }
#else
    if (impl_->config.viewer) {
        // GLFW 窗口和事件属于调用主线程；物理回调与通信在独立线程。
        impl_->window_alive_ = !glfwWindowShouldClose(impl_->window);
        impl_->PublishRenderSnapshot();
        std::atomic<bool> physics_running{true};
        std::exception_ptr physics_error;
        std::thread physics_thread([&]() {
            try {
                run_physics();
            } catch (...) {
                physics_error = std::current_exception();
            }
            physics_running = false;
        });
        try {
            while (physics_running && impl_->window_alive_) {
                const auto frame_start = std::chrono::steady_clock::now();
                impl_->Render();
                std::this_thread::sleep_until(frame_start + kRenderPeriod);
            }
        } catch (...) {
            impl_->window_alive_ = false;
            physics_thread.join();
            throw;
        }
        physics_thread.join();
        if (physics_error) std::rethrow_exception(physics_error);
    } else {
        run_physics();
    }
#endif

    double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
    std::cout << "\n[MuJoCo] 仿真结束" << std::endl;
    std::cout << "  仿真时间: " << impl_->data->time << "s" << std::endl;
    std::cout << "  实际时间: " << elapsed << "s" << std::endl;
    std::cout << "  实时率: " << impl_->data->time / elapsed << "x" << std::endl;
    std::cout << "  仿真步数: " << impl_->step_count_ << std::endl;
}

SimState Simulator::GetState() const {
    return impl_->GetState();
}

void Simulator::SetControl(const SimControl &ctrl) {
    impl_->control_enabled_ = ctrl.enable;
    if (impl_->tool_) {
        const bool requested = ctrl.enable && !ctrl.aux_target_pos.empty() &&
            ctrl.aux_target_pos.size() == impl_->config.auxiliary.names.size();
        if (!requested && impl_->tool_active_) impl_->aux_target_ = impl_->config.auxiliary.default_pos;
        impl_->SwitchTool(requested);
    } else if (!impl_->tool_geoms_.empty()) {
        if (!ctrl.enable || ctrl.aux_target_pos.empty()) {
            if (impl_->tool_active_) impl_->aux_target_ = impl_->config.auxiliary.default_pos;
            impl_->SetTool(false);
        } else if (ctrl.aux_target_pos.size() == impl_->aux_target_.size()) {
            impl_->SetTool(true);
        }
    }
    if (!impl_->control_enabled_)
        return;

    impl_->target_pos_ = ctrl.target_pos;
    impl_->target_vel_ = ctrl.target_vel;
    impl_->current_kp_ = ctrl.kp;
    impl_->current_kd_ = ctrl.kd;
    // 附属目标大小不符或模型不含附属执行器时保持上一次目标
    if (!impl_->aux_target_.empty() && ctrl.aux_target_pos.size() == impl_->aux_target_.size()) {
        impl_->aux_target_ = ctrl.aux_target_pos;
    }
}

void Simulator::SetOverlayCallback(std::function<void(void *)> fn) {
    impl_->overlay_ = std::move(fn);
}

void Simulator::SetObserveCallback(ObserveFn observe_fn) {
    impl_->observe_fn_ = std::move(observe_fn);
}

bool Simulator::RequestScene(std::size_t index) {
    return impl_->RequestScene(index);
}

void Simulator::SetScenePrepareCallback(ScenePrepareFn fn) {
    if (fn) {
        auto activate = fn(impl_->VisualModel());
        if (activate) activate();
    }
    impl_->scene_prepare_ = std::move(fn);
}

void Simulator::SetSceneChangedCallback(SceneChangedFn fn) {
    impl_->scene_changed_ = std::move(fn);
}

void Simulator::SetRestartCallback(std::function<void(const std::string &)> fn) {
    impl_->restart_ = std::move(fn);
}

const MujocoConfig &Simulator::GetConfig() const {
    return impl_->config;
}

void Simulator::SetAssistEnabled(bool enabled) {
    impl_->assist_enabled_ = enabled;
}

void Simulator::ToggleAssist() {
    impl_->assist_enabled_ = !impl_->assist_enabled_;
}

bool Simulator::IsAssistEnabled() const {
    return impl_->assist_enabled_;
}

bool Simulator::IsAlive() const {
    return impl_->step_count_;
}

double Simulator::GetSimTime() const {
    return impl_->data ? impl_->data->time : 0.0;
}

// 悬挂高度控制
void Simulator::SetAssistHeight(double height) {
    impl_->SetAssistHeight(height);
}

void Simulator::AdjustAssistHeight(double delta_height) {
    impl_->AdjustAssistHeight(delta_height);
}

double Simulator::GetAssistHeight() const {
    return impl_->GetAssistHeight();
}

double Simulator::GetCurrentAssistHeight() const {
    return impl_->GetCurrentAssistHeight();
}

}  // namespace mujoco_sim
