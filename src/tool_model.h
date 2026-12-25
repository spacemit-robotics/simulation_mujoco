/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file tool_model.h
 * @brief Two compiled robot variants in one world, with only one active physics state.
 */
#ifndef TOOL_MODEL_H
#define TOOL_MODEL_H

#include <mujoco/mujoco.h>

#include <memory>
#include <string>
#include <vector>

namespace mujoco_sim {

class ToolModel {
public:
    static std::unique_ptr<ToolModel> Prepare(const std::string &path, mjModel *full, mjData *state);
    ~ToolModel();
    // The caller owns the live pair. This object owns the parked pair.
    bool Exchange(mjModel *&live, mjData *&state, bool attach, bool reset = false);
    void Project(const mjData *state) const;
    void ResetPose(mjData *bare) const;
    bool Matches(int body_count, const std::vector<std::string> &names) const;
    bool Attached() const { return attached_; }
    mjModel *VisualModel() const { return full_; }
    mjData *VisualData() const { return visual_; }
private:
    struct Joint {
        int bare_q, full_q, nq;
        int bare_v, full_v, nv;
    };
    void CopyShared(const mjData *from, mjData *to, bool attach) const;
    bool Touching(const mjData *state) const;

    mjModel *full_ = nullptr, *other_ = nullptr;
    mjData *visual_ = nullptr, *parked_ = nullptr;
    bool attached_ = true;
    int root_ = -1, bare_nu_ = 0;
    std::vector<Joint> shared_;
    std::vector<bool> tool_body_;
};
}  // namespace mujoco_sim
#endif  // TOOL_MODEL_H
