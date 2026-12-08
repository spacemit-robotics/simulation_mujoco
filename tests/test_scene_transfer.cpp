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
std::string Arm(const std::string &height = ".3", const std::string &mass = ".2",
        const std::string &radius = ".04", const std::string &joint = "") {
    return "<body name='arm' pos='0 0 " + height + "'><joint name='elbow' " + joint +
        "/><geom type='sphere' size='" + radius + "' mass='" + mass + "'/></body>";
}

void Load(SceneBundle &s, const char *ground, const char *joint = "root",
        const std::string &scenery = "", const std::string &extra_link = "") {
    const std::string xml = std::string("<mujoco><worldbody><geom type='plane' size='2 2 .1' pos='0 0 ") +
        ground + "'/>" + scenery + "<body pos='0 0 .099'><freejoint name='" + joint +
        "'/><geom type='sphere' size='.1' mass='1'/>" + extra_link + "</body></worldbody></mujoco>";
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
    // Inserting static scenery changes the id of the unnamed body touching the floor.
    Load(level, "0", "root", "<body name='wall' pos='4 0 1'><geom type='box' size='.1 .1 1'/></body>");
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
    const std::string mount = "<body name='mount'/>";
    SceneBundle robot;
    Load(robot, "0", "root", "", mount + Arm());
    for (const auto &changed : {mount + Arm(".4"), mount + Arm(".3", ".3"), mount + Arm(".3", ".2", ".05"),
            mount + Arm(".3", ".2", ".04", "pos='.01 0 0'"), mount + Arm(".3", ".2", ".04", "ref='10'"),
            "<body name='mount'>" + Arm() + "</body>"}) {
        SceneBundle different;
        Load(different, "0", "root", "", changed);
        if (different.Transfer(robot.model, robot.data)) {
            std::cerr << "transferred state to a structurally different arm: " << changed << '\n';
            return 1;
        }
    }
    return 0;
}
