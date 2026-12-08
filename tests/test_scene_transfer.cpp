/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file test_scene_transfer.cpp
 * @brief Verify state continuity and refusal to replace a robot's support.
 */
#include "scene_loader.h"

#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
using mujoco_sim::SceneBundle;
void Load(SceneBundle &s, const char *ground, const char *joint = "root") {
    const std::string xml = std::string("<mujoco><worldbody><geom type='plane' size='2 2 .1' pos='0 0 ") +
        ground + "'/><body name='base' pos='0 0 .099'><freejoint name='" + joint +
        "'/><geom type='sphere' size='.1' mass='1'/></body></worldbody></mujoco>";
    char error[256]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec) throw std::runtime_error(error);
    s.model = mj_compile(spec.get(), nullptr);
    if (!s.model) throw std::runtime_error(mjs_getError(spec.get()));
    s.data = mj_makeData(s.model);
    mj_forward(s.model, s.data);
}
}  // namespace

int main() {
    SceneBundle old, level, lower, higher, other;
    Load(old, "0");
    Load(level, "0");
    Load(lower, "-.3");
    Load(higher, ".02");
    Load(other, "0", "different");
    old.data->time = 3.25;
    old.data->qvel[0] = .41;
    if (!old.data->ncon || !level.Transfer(old.model, old.data) ||
            level.data->time != 3.25 || level.data->qvel[0] != .41 ||
            level.data->qpos[2] != old.data->qpos[2] || lower.Transfer(old.model, old.data) ||
            higher.Transfer(old.model, old.data) || other.Transfer(old.model, old.data)) {
        std::cerr << "scene transfer lost robot state or accepted incompatible contacts / joints\n";
        return 1;
    }
    // The sphere touches the floor during integration. Identical maps must
    // compare contacts at that final pose, not against the previous step.
    old.data->qpos[2] = .101;
    old.data->qvel[2] = -1.5;
    mj_step(old.model, old.data);
    if (old.data->qpos[2] >= .1 || !level.Transfer(old.model, old.data)) {
        std::cerr << "identical floor rejected on touchdown\n";
        return 1;
    }
    return 0;
}
