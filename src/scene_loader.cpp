/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file scene_loader.cpp
 * @brief Load an independent world and transfer a compatible articulated robot.
 */
#include "scene_loader.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>  // NOLINT(build/c++17)
#include <iostream>
#include <stdexcept>
#include <utility>

namespace mujoco_sim {
namespace {
bool SameName(const mjModel *a, int i, const mjModel *b, int j, mjtObj type) {
    const char *x = mj_id2name(a, type, i), *y = mj_id2name(b, type, j);
    return x && y ? std::strcmp(x, y) == 0 : x == y;
}

bool SameValues(const mjtNum *a, const mjtNum *b, int n) {
    return std::equal(a, a + n, b);
}

// Number moving bodies and their ancestors in tree order, ignoring static scenery.
struct RobotBodies {
    explicit RobotBodies(const mjModel *m, int root = -1) : index(m->nbody, -1) {
        index[0] = 0;
        for (int i = m->nbody - 1; i > 0; --i) {
            if (root >= 0 && m->body_rootid[i] != root) continue;
            if (m->body_weldid[i] || index[i] >= 0) index[i] = index[m->body_parentid[i]] = 0;
        }
        for (int i = 0; i < m->nbody; ++i) {
            if (index[i] < 0) continue;
            index[i] = static_cast<int>(ids.size());
            ids.push_back(i);
        }
    }
    std::vector<int> index, ids;
};

bool SameBodies(const mjModel *a, const RobotBodies &left, const mjModel *b, const RobotBodies &right) {
    if (left.ids.size() != right.ids.size()) return false;
    for (size_t k = 1; k < left.ids.size(); ++k) {
        const int i = left.ids[k], j = right.ids[k];
        if (left.index[a->body_parentid[i]] != right.index[b->body_parentid[j]] ||
            !SameName(a, i, b, j, mjOBJ_BODY) || a->body_jntnum[i] != b->body_jntnum[j] ||
            a->body_jntadr[i] != b->body_jntadr[j] || a->body_mass[i] != b->body_mass[j] ||
            !SameValues(a->body_pos + 3*i, b->body_pos + 3*j, 3) ||
            !SameValues(a->body_quat + 4*i, b->body_quat + 4*j, 4) ||
            !SameValues(a->body_ipos + 3*i, b->body_ipos + 3*j, 3) ||
            !SameValues(a->body_iquat + 4*i, b->body_iquat + 4*j, 4) ||
            !SameValues(a->body_inertia + 3*i, b->body_inertia + 3*j, 3)) return false;
    }
    return true;
}

// Compare actual support contacts in world coordinates, not geometry ids (the
// two maps can number the same floor differently). Side contacts also count.
bool HasContact(const mjModel *m, const mjData *d, const RobotBodies &bodies, const mjContact &other,
        int robot_body, bool other_robot_first, bool check_depth) {
    constexpr double kMinNormalDot = 0.984807753;  // cos(10 degrees)
    for (int i = 0; i < d->ncon; ++i) {
        const auto &c = d->contact[i];
        if (c.geom[0] < 0 || c.geom[1] < 0) continue;
        int a = m->geom_bodyid[c.geom[0]], b = m->geom_bodyid[c.geom[1]];
        const bool robot_first = bodies.index[a] > 0;
        if (robot_first == (bodies.index[b] > 0)) continue;
        // MuJoCo orients the normal from geom[0] to geom[1]; compare toward the robot in both maps.
        const double sign = robot_first == other_robot_first ? 1.0 : -1.0;
        if (bodies.index[robot_first ? a : b] == robot_body &&
                sign * mju_dot3(c.frame, other.frame) >= kMinNormalDot &&
                mju_dist3(c.pos, other.pos) < 0.05 && (!check_depth || other.dist >= c.dist - 0.005))
            return true;
    }
    return false;
}
bool ContactsMatch(const mjModel *a, const mjData *da, const RobotBodies &left, const mjModel *b,
        const mjData *db, const RobotBodies &right, bool check_depth) {
    for (int i = 0; i < da->ncon; ++i) {
        const auto &c = da->contact[i];
        if (c.geom[0] < 0 || c.geom[1] < 0 || c.dist > 0.001) continue;
        int x = a->geom_bodyid[c.geom[0]], y = a->geom_bodyid[c.geom[1]];
        if ((left.index[x] > 0) == (left.index[y] > 0)) continue;
        const int body = left.index[left.index[x] > 0 ? x : y];
        if (!HasContact(b, db, right, c, body, left.index[x] > 0, check_depth)) return false;
    }
    return true;
}
}  // namespace

SceneBundle::~SceneBundle() {
    if (back) mj_deleteData(back);
    if (front) mj_deleteData(front);
    if (view) mj_deleteModel(view);
    if (data) mj_deleteData(data);
    if (model) mj_deleteModel(model);
}

// A furnished scene may append independent, passive joints after the robot.
// Never permit a different robot, interleaved joints, or a second driven root.
static int RobotPrefix(const mjModel *m, int *root) {
    if (m->nu == 0 || m->actuator_trntype[0] != mjTRN_JOINT) return -1;
    *root = m->body_rootid[m->jnt_bodyid[m->actuator_trnid[0]]];
    int n = 0;
    while (n < m->njnt && m->body_rootid[m->jnt_bodyid[n]] == *root) ++n;
    for (int i = n; i < m->njnt; ++i) {
        if (m->body_rootid[m->jnt_bodyid[i]] == *root) return -1;
    }
    for (int i = 0; i < m->nu; ++i) {
        if (m->actuator_trntype[i] != mjTRN_JOINT || m->actuator_trnid[2*i] >= n) return -1;
    }
    return n;
}

bool SceneBundle::Transfer(const mjModel *old, mjData *state, bool movable_scene) {
    if (old->nu != model->nu || old->na != model->na || old->nmocap || model->nmocap ||
            old->nplugin || model->nplugin || old->neq || model->neq) return false;
    int left = -1, right = -1, joints = model->njnt;
    if (movable_scene) {
        joints = RobotPrefix(model, &right);
        if (joints <= 0 || RobotPrefix(old, &left) != joints) return false;
    } else if (old->njnt != joints) {
        return false;
    }
    const int nq = joints == model->njnt ? model->nq : model->jnt_qposadr[joints];
    const int nv = joints == model->njnt ? model->nv : model->jnt_dofadr[joints];
    if ((joints == old->njnt ? old->nq : old->jnt_qposadr[joints]) != nq ||
        (joints == old->njnt ? old->nv : old->jnt_dofadr[joints]) != nv) return false;
    const RobotBodies from(old, left), to(model, right);
    if (!SameBodies(old, from, model, to) ||
            (nq && (!SameValues(old->qpos0, model->qpos0, nq) ||
                        !SameValues(old->qpos_spring, model->qpos_spring, nq)))) return false;
    if (nv && (!SameValues(old->dof_damping, model->dof_damping, nv) ||
                    !SameValues(old->dof_armature, model->dof_armature, nv) ||
                    !SameValues(old->dof_frictionloss, model->dof_frictionloss, nv))) return false;
    for (int i = 0; i < joints; ++i) {
        if (!SameName(old, i, model, i, mjOBJ_JOINT) || old->jnt_type[i] != model->jnt_type[i] ||
                old->jnt_limited[i] != model->jnt_limited[i] || old->jnt_margin[i] != model->jnt_margin[i] ||
                old->jnt_stiffness[i] != model->jnt_stiffness[i] ||
                old->jnt_actfrclimited[i] != model->jnt_actfrclimited[i] ||
                !SameValues(old->jnt_range + 2*i, model->jnt_range + 2*i, 2) ||
                !SameValues(old->jnt_actfrcrange + 2*i, model->jnt_actfrcrange + 2*i, 2) ||
                !SameValues(old->jnt_solref + mjNREF*i, model->jnt_solref + mjNREF*i, mjNREF) ||
                !SameValues(old->jnt_solimp + mjNIMP*i, model->jnt_solimp + mjNIMP*i, mjNIMP) ||
                !SameValues(old->jnt_pos + 3*i, model->jnt_pos + 3*i, 3) ||
                !SameValues(old->jnt_axis + 3*i, model->jnt_axis + 3*i, 3) ||
                old->jnt_qposadr[i] != model->jnt_qposadr[i] ||
                old->jnt_dofadr[i] != model->jnt_dofadr[i]) return false;
    }
    for (int i = 0; i < old->nu; ++i) {
        if (!SameName(old, i, model, i, mjOBJ_ACTUATOR) ||
                old->actuator_trntype[i] != model->actuator_trntype[i] ||
                old->actuator_trnid[2*i] != model->actuator_trnid[2*i] ||
                old->actuator_trnid[2*i+1] != model->actuator_trnid[2*i+1] ||
                old->actuator_actadr[i] != model->actuator_actadr[i] ||
                old->actuator_actnum[i] != model->actuator_actnum[i] ||
                old->actuator_actearly[i] != model->actuator_actearly[i] ||
                old->actuator_ctrllimited[i] != model->actuator_ctrllimited[i] ||
                old->actuator_forcelimited[i] != model->actuator_forcelimited[i] ||
                old->actuator_actlimited[i] != model->actuator_actlimited[i] ||
                !SameValues(old->actuator_ctrlrange + 2*i, model->actuator_ctrlrange + 2*i, 2) ||
                !SameValues(old->actuator_forcerange + 2*i, model->actuator_forcerange + 2*i, 2) ||
                !SameValues(old->actuator_actrange + 2*i, model->actuator_actrange + 2*i, 2) ||
                !SameValues(old->actuator_gear + 6*i, model->actuator_gear + 6*i, 6) ||
                !SameValues(old->actuator_gainprm + mjNGAIN*i, model->actuator_gainprm + mjNGAIN*i, mjNGAIN) ||
                !SameValues(old->actuator_biasprm + mjNBIAS*i, model->actuator_biasprm + mjNBIAS*i, mjNBIAS) ||
                !SameValues(old->actuator_dynprm + mjNDYN*i, model->actuator_dynprm + mjNDYN*i, mjNDYN) ||
                old->actuator_gaintype[i] != model->actuator_gaintype[i] ||
                old->actuator_dyntype[i] != model->actuator_dyntype[i] ||
                old->actuator_biastype[i] != model->actuator_biastype[i]) return false;
    }
    mju_copy(data->qpos, state->qpos, nq);
    mju_copy(data->qvel, state->qvel, nv);
    mju_copy(data->qacc_warmstart, state->qacc_warmstart, nv);
    mju_copy(data->ctrl, state->ctrl, model->nu);
    if (model->na) mju_copy(data->act, state->act, model->na);
    data->time = state->time;
    mj_forward(model, data);
    // mj_step advances qpos after computing contacts. Compare both worlds at the transferred pose.
    mj_fwdPosition(old, state);
    return ContactsMatch(old, state, from, model, data, to, false) &&
        ContactsMatch(model, data, to, old, state, from, true);
}

SceneLoader::SceneLoader(bool viewer, double timestep, std::string active)
    : viewer_(viewer), timestep_(timestep), active_(std::move(active)), worker_(&SceneLoader::Work, this) {}
SceneLoader::~SceneLoader() {
    { std::lock_guard<std::mutex> lock(mutex_); stop_ = true; }
    cv_.notify_one();
    worker_.join();
}
bool SceneLoader::Request(const std::string &path, ScenePrepareFn prepare) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (busy_) return false;
    if (path == active_) {
        status_ = "Already active: " + std::filesystem::path(path).filename().string();
        return false;
    }
    busy_ = true;
    requested_ = path;
    prepare_ = std::move(prepare);
    status_ = "Loading: " + std::filesystem::path(path).filename().string();
    cv_.notify_one();
    return true;
}
std::unique_ptr<SceneBundle> SceneLoader::Take() {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    return lock ? std::move(ready_) : nullptr;
}
std::string SceneLoader::StatusText() {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}
void SceneLoader::Release(std::unique_ptr<SceneBundle> retired, bool switched, const std::string &reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (switched) {
        active_ = retired->path;
        status_ = "Active: " + std::filesystem::path(active_).filename().string();
    } else {
        status_ = "Kept current scene: " + reason;
    }
    retired_ = std::move(retired);
    cv_.notify_one();
}
void SceneLoader::Work() {
    for (;;) {
        std::string path;
        ScenePrepareFn prepare;
        std::unique_ptr<SceneBundle> retired;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [&] { return stop_ || retired_ || !requested_.empty(); });
            if (stop_) return;
            if (retired_) { retired = std::move(retired_); busy_ = false; }
            path.swap(requested_);
            prepare.swap(prepare_);
        }
        retired.reset();
        if (path.empty()) continue;
        try {
            auto next = std::make_unique<SceneBundle>();
            next->path = path;
            char error[1024]{};
            next->model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
            if (!next->model) throw std::runtime_error(error);
            next->model->opt.timestep = timestep_;
#if defined(__riscv)
            next->model->vis.quality.offsamples = 0;
            next->model->vis.quality.shadowsize = 0;
#endif
            next->data = mj_makeData(next->model);
            if (!next->data) throw std::bad_alloc();
            if (viewer_) {
                next->view = mj_copyModel(nullptr, next->model);
                if (!next->view) throw std::bad_alloc();
#if !defined(__riscv)
                next->front = mj_makeData(next->view);
                next->back = mj_makeData(next->view);
                if (!next->front || !next->back) throw std::bad_alloc();
#endif
            }
            if (prepare) next->activate = prepare(next->model);
            next->tool = ToolModel::Prepare(path, next->model, next->data);
            if (next->tool) {
                next->tool->Exchange(next->model, next->data, false, true);
                next->tool->ResetPose(next->data);
            }
            std::lock_guard<std::mutex> lock(mutex_);
            ready_ = std::move(next);
        } catch (const std::exception &e) {
            std::cerr << "[MuJoCo] kept current scene: " << path << ": " << e.what() << '\n';
            std::lock_guard<std::mutex> lock(mutex_);
            status_ = std::string("Load failed: ") + e.what();
            busy_ = false;
        }
    }
}
}  // namespace mujoco_sim
