/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file tool_model.cpp
 * @brief Compile a bare robot against the same assets and transfer shared joints by name.
 */
#include "tool_model.h"

#include <algorithm>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace mujoco_sim {
namespace fs = std::filesystem;

namespace {
struct Files {
    mjVFS vfs;
    Files() { mj_defaultVFS(&vfs); }
    ~Files() { mj_deleteVFS(&vfs); }
};

mjModel *LoadBare(const std::string &path, const char *definition) {
    std::istringstream names(definition);
    std::string equipped, bare;
    if (!(names >> equipped >> bare) || fs::path(equipped).filename() != equipped ||
        fs::path(bare).filename() != bare || fs::path(bare).extension() != ".xml")
        throw std::invalid_argument("detachable_tool requires two robot XML filenames");
    std::ifstream file(fs::path(path).parent_path() / bare, std::ios::binary);
    const std::string xml{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    Files files;
    if (xml.empty() || mj_addBufferVFS(&files.vfs, equipped.c_str(), xml.data(), static_cast<int>(xml.size())))
        throw std::runtime_error("cannot load bare robot " + bare);
    char error[1024]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXML(path.c_str(), &files.vfs, error, sizeof(error)), mj_deleteSpec);
    if (!spec) throw std::runtime_error(error);
    // scene_init uses the equipped layout. Reset maps its scene joints to the bare layout.
    while (auto *key = mjs_firstElement(spec.get(), mjOBJ_KEY)) {
        if (mjs_delete(spec.get(), key)) throw std::runtime_error("cannot remove tool keyframe");
    }
    auto *model = mj_compile(spec.get(), &files.vfs);
    if (!model) throw std::runtime_error(mjs_getError(spec.get()));
    return model;
}
}  // namespace

ToolModel::~ToolModel() {
    if (parked_) mj_deleteData(parked_);
    if (other_) mj_deleteModel(other_);
}

std::unique_ptr<ToolModel> ToolModel::Prepare(const std::string &path, mjModel *full, mjData *state) {
    const int marker = mj_name2id(full, mjOBJ_TEXT, "detachable_tool");
    if (marker < 0) return nullptr;
    auto pair = std::make_unique<ToolModel>();
    pair->full_ = full;
    pair->visual_ = state;
    auto *bare = pair->other_ = LoadBare(path, full->text_data + full->text_adr[marker]);
    if (bare->nu <= 0 || bare->nu >= full->nu || bare->na || full->na || bare->nmocap || full->nmocap ||
        bare->neq != full->neq || bare->nplugin || full->nplugin ||
        full->nu - bare->nu != full->njnt - bare->njnt)
        throw std::runtime_error("unsupported detachable tool layout");
    // Some worlds weld furniture bases. Preserve runtime changes to those constraints.
    for (int i = 0; i < bare->neq; ++i) {
        const char *name = mj_id2name(bare, mjOBJ_EQUALITY, i);
        if (!name || mj_name2id(full, mjOBJ_EQUALITY, name) != i || bare->eq_type[i] != full->eq_type[i])
            throw std::runtime_error("detachable tool changed scene constraints");
    }
    for (int i = 0; i < bare->nu; ++i) {
        const char *name = mj_id2name(bare, mjOBJ_ACTUATOR, i);
        if (!name || mj_name2id(full, mjOBJ_ACTUATOR, name) != i ||
            bare->actuator_trntype[i] != mjTRN_JOINT || full->actuator_trntype[i] != mjTRN_JOINT)
            throw std::runtime_error("detachable tool changed body actuators");
        const char *joint = mj_id2name(bare, mjOBJ_JOINT, bare->actuator_trnid[2*i]);
        if (!joint || mj_name2id(full, mjOBJ_JOINT, joint) != full->actuator_trnid[2*i])
            throw std::runtime_error("detachable tool remapped a body actuator");
    }
    pair->bare_nu_ = bare->nu;
    bare->opt.timestep = full->opt.timestep;
    pair->parked_ = mj_makeData(bare);
    if (!pair->parked_) throw std::bad_alloc();
    std::vector<bool> mapped(full->njnt);
    for (int i = 0; i < bare->njnt; ++i) {
        const char *name = mj_id2name(bare, mjOBJ_JOINT, i);
        const int j = name ? mj_name2id(full, mjOBJ_JOINT, name) : -1;
        if (j < 0 || bare->jnt_type[i] != full->jnt_type[j])
            throw std::runtime_error("unmapped robot or scene joint in tool model");
        const int type = bare->jnt_type[i];
        pair->shared_.push_back({bare->jnt_qposadr[i], full->jnt_qposadr[j],
            type == mjJNT_FREE ? 7 : type == mjJNT_BALL ? 4 : 1,
            bare->jnt_dofadr[i], full->jnt_dofadr[j], type == mjJNT_FREE ? 6 : type == mjJNT_BALL ? 3 : 1});
        mapped[j] = true;
    }
    pair->root_ = full->body_rootid[full->jnt_bodyid[full->actuator_trnid[0]]];
    pair->tool_body_.resize(full->nbody);
    for (int i = bare->nu; i < full->nu; ++i) {
        const int j = full->actuator_trnid[2*i];
        if (full->actuator_trntype[i] != mjTRN_JOINT || mapped[j] ||
            full->body_rootid[full->jnt_bodyid[j]] != pair->root_)
            throw std::runtime_error("expected independent tool joints");
        mapped[j] = true;
        pair->tool_body_[full->jnt_bodyid[j]] = true;
    }
    for (int i = 0; i < full->ngeom; ++i) {
        const char *name = mj_id2name(full, mjOBJ_GEOM, i);
        if (name && std::string_view(name).find("aux_active_") == 0)
            pair->tool_body_[full->geom_bodyid[i]] = true;
    }
    return pair;
}

bool ToolModel::Matches(int body_count, const std::vector<std::string> &names) const {
    if (body_count <= 0 || full_->nu != body_count + static_cast<int>(names.size()) ||
        bare_nu_ != body_count) return false;
    std::vector<bool> found(full_->nu);
    for (const auto &name : names) {
        const int id = mj_name2id(full_, mjOBJ_ACTUATOR, name.c_str());
        if (id < body_count || found[id]) return false;
        found[id] = true;
    }
    return true;
}

void ToolModel::ResetPose(mjData *bare) const {
    const int key = mj_name2id(full_, mjOBJ_KEY, "scene_init");
    if (key < 0) return;
    const mjtNum *pose = full_->key_qpos + key * full_->nq;
    for (const auto &j : shared_) mju_copy(bare->qpos + j.bare_q, pose + j.full_q, j.nq);
}

void ToolModel::CopyShared(const mjData *from, mjData *to, bool attach) const {
    to->time = from->time;
    if (full_->neq) std::copy_n(from->eq_active, full_->neq, to->eq_active);
    for (const auto &j : shared_) {
        mju_copy(to->qpos + (attach ? j.full_q : j.bare_q), from->qpos + (attach ? j.bare_q : j.full_q), j.nq);
        const int dst = attach ? j.full_v : j.bare_v, src = attach ? j.bare_v : j.full_v;
        mju_copy(to->qvel + dst, from->qvel + src, j.nv);
        mju_copy(to->qacc_warmstart + dst, from->qacc_warmstart + src, j.nv);
    }
}

bool ToolModel::Touching(const mjData *state) const {
    for (int i = 0; i < state->ncon; ++i) {
        const auto &c = state->contact[i];
        if (c.geom[0] < 0 || c.geom[1] < 0 || c.dist > 0.001) continue;
        const int a = full_->geom_bodyid[c.geom[0]], b = full_->geom_bodyid[c.geom[1]];
        if ((tool_body_[a] && full_->body_rootid[b] != root_) ||
            (tool_body_[b] && full_->body_rootid[a] != root_)) return true;
    }
    return false;
}

bool ToolModel::Exchange(mjModel *&live, mjData *&state, bool attach, bool reset) {
    if (attach == attached_) return true;
    if (!reset && !attach) {
        // mj_step leaves contacts at the pre-integration pose.
        mj_fwdPosition(live, state);
        if (Touching(state)) return false;
    }
    mj_resetData(other_, parked_);
    CopyShared(state, parked_, attach);
    mju_copy(parked_->ctrl, state->ctrl, std::min(live->nu, other_->nu));
    mj_forward(other_, parked_);
    if (!reset && attach && Touching(parked_)) return false;
    std::swap(live, other_);
    std::swap(state, parked_);
    attached_ = attach;
    return true;
}

void ToolModel::Project(const mjData *state) const {
    if (attached_) return;
    // The display and camera workers keep one mesh layout. No dynamics run on this copy.
    CopyShared(state, visual_, true);
    mj_kinematics(full_, visual_);
    mj_comPos(full_, visual_);
    mj_camlight(full_, visual_);
    mj_comVel(full_, visual_);
}
}  // namespace mujoco_sim
