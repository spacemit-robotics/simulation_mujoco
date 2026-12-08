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
    explicit RobotBodies(const mjModel *m) : index(m->nbody, -1) {
        index[0] = 0;
        for (int i = m->nbody - 1; i > 0; --i) {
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
        int robot_body, bool check_depth) {
    for (int i = 0; i < d->ncon; ++i) {
        const auto &c = d->contact[i];
        if (c.geom[0] < 0 || c.geom[1] < 0) continue;
        int a = m->geom_bodyid[c.geom[0]], b = m->geom_bodyid[c.geom[1]];
        if ((m->body_weldid[a] == 0) == (m->body_weldid[b] == 0)) continue;
        if (bodies.index[m->body_weldid[a] ? a : b] == robot_body &&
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
        if ((a->body_weldid[x] == 0) == (a->body_weldid[y] == 0)) continue;
        const int body = left.index[a->body_weldid[x] ? x : y];
        if (!HasContact(b, db, right, c, body, check_depth)) return false;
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

bool SceneBundle::Transfer(const mjModel *old, mjData *state) {
    // Only the static environment may differ. Unsupported state layouts are
    // rejected, never truncated or zeroed to make an incompatible map fit.
    if (old->nq != model->nq || old->nv != model->nv || old->njnt != model->njnt ||
            old->nu != model->nu || old->na != model->na || old->nmocap || model->nmocap ||
            old->nplugin || model->nplugin || old->neq || model->neq) return false;
    const RobotBodies from(old), to(model);
    if (!SameBodies(old, from, model, to) ||
            (old->nq && !SameValues(old->qpos0, model->qpos0, old->nq))) return false;
    for (int i = 0; i < old->njnt; ++i) {
        if (!SameName(old, i, model, i, mjOBJ_JOINT) || old->jnt_type[i] != model->jnt_type[i] ||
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
                old->actuator_dyntype[i] != model->actuator_dyntype[i] ||
                old->actuator_biastype[i] != model->actuator_biastype[i]) return false;
    }
    mju_copy(data->qpos, state->qpos, model->nq);
    mju_copy(data->qvel, state->qvel, model->nv);
    mju_copy(data->qacc_warmstart, state->qacc_warmstart, model->nv);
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
bool SceneLoader::Request(const std::string &path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (busy_) return false;
    if (path == active_) {
        status_ = "Already active: " + std::filesystem::path(path).filename().string();
        return false;
    }
    busy_ = true;
    requested_ = path;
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
void SceneLoader::Release(std::unique_ptr<SceneBundle> retired, bool switched) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (switched) {
        active_ = retired->path;
        status_ = "Active: " + std::filesystem::path(active_).filename().string();
    } else {
        status_ = "Kept current scene: different robot or changed support/contact";
    }
    retired_ = std::move(retired);
    cv_.notify_one();
}
void SceneLoader::Work() {
    for (;;) {
        std::string path;
        std::unique_ptr<SceneBundle> retired;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [&] { return stop_ || retired_ || !requested_.empty(); });
            if (stop_) return;
            if (retired_) { retired = std::move(retired_); busy_ = false; }
            path.swap(requested_);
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
