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

void LoadXml(SceneBundle &s, const std::string &xml) {
    char error[256]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec) throw std::runtime_error(error);
    s.model = mj_compile(spec.get(), nullptr);
    if (!s.model) throw std::runtime_error(mjs_getError(spec.get()));
    s.data = mj_makeData(s.model);
    mj_forward(s.model, s.data);
}

void Load(SceneBundle &s, const char *ground, const char *joint = "root",
        const std::string &scenery = "", const std::string &extra_link = "", const std::string &actuator = "",
        const std::string &objects = "") {
    LoadXml(s, std::string("<mujoco><worldbody><geom type='plane' size='2 2 .1' pos='0 0 ") +
        ground + "'/>" + scenery + "<body pos='0 0 .099'><freejoint name='" + joint +
        "'/><geom type='sphere' size='.1' mass='1'/>" + extra_link + "</body>" +
        objects + "</worldbody>" + actuator + "</mujoco>");
}

bool CheckSupportDirection() {
    const std::string ball = "<body name='robot'><freejoint/><geom size='.01'/></body>";
    const auto surface = [](const char *z) {
        return std::string("<body pos='0 0 ") + z + "'><geom size='.01'/></body>";
    };
    const auto load = [](SceneBundle &s, const std::string &bodies) {
        LoadXml(s, "<mujoco><worldbody>" + bodies + "</worldbody></mujoco>");
    };
    SceneBundle below, reordered, above;
    load(below, surface("-.019") + ball);
    load(reordered, ball + surface("-.019"));
    load(above, surface(".019") + ball);
    // Contact positions are less than 5 cm apart and depths are identical.
    return below.data->ncon == 1 && reordered.data->ncon == 1 && above.data->ncon == 1 &&
        reordered.Transfer(below.model, below.data) && !above.Transfer(below.model, below.data);
}
bool CheckTool(const std::string &dir) {
    SceneBundle s;
    const std::string path = dir + "/tool_world.xml";
    char error[512]{};
    s.model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    if (!s.model) throw std::runtime_error(error);
    s.data = mj_makeData(s.model);
    s.tool = mujoco_sim::ToolModel::Prepare(path, s.model, s.data);
    if (!s.tool || !s.tool->Matches(2, {"finger_a", "finger_b"}) ||
        s.tool->Matches(2, {"finger_a", "finger_a"})) return false;
    auto exchange = [&](bool attach) { return s.tool->Exchange(s.model, s.data, attach); };
    // Intersect the box with finger_a. The arm alone clears the box.
    s.data->qpos[0] = 0;
    s.data->qpos[1] = .25;
    s.data->qpos[2] = .71;
    if (exchange(false) || !s.data->ncon || s.model->nu != 4) return false;
    s.data->qpos[0] = .8;
    if (!exchange(false) || s.model->nu != 2) return false;
    s.tool->ResetPose(s.data);
    if (s.data->qpos[16] != .4) return false;  // scene_init door angle, without the fingers
    mj_resetData(s.model, s.data);
    s.data->time = 2.75;
    s.data->qpos[0] = 0;
    s.data->qpos[1] = .25;
    s.data->qpos[2] = .71;
    s.data->qpos[15] = .2;
    s.data->qpos[16] = .72;
    s.data->qvel[14] = .23;
    s.data->ctrl[1] = .4;
    s.data->eq_active[0] = true;
    if (exchange(true) || s.model->nu != 2) return false;
    s.data->qpos[0] = .8;
    s.tool->Project(s.data);
    if (s.tool->VisualData()->qpos[18] != .72 || s.tool->VisualData()->geom_xpos[0] != .8 ||
        !exchange(true) || s.model->nu != 4 || !s.data->eq_active[0] ||
        s.data->qpos[16] != .2 || s.data->qpos[18] != .72 || s.data->qvel[16] != .23) return false;
    return exchange(false) && s.data->time == 2.75 && s.data->qpos[0] == .8 && s.data->qpos[15] == .2 &&
        s.data->qpos[16] == .72 && s.data->qvel[14] == .23 && s.data->ctrl[1] == .4 && s.data->eq_active[0];
}
}  // namespace

int main(int argc, char **argv) {
    if (argc != 2 || !CheckTool(argv[1])) {
        std::cerr << "tool exchange lost shared state or allowed a hand to intersect an object\n";
        return 1;
    }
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
    if (!CheckSupportDirection()) {
        std::cerr << "scene transfer did not preserve the direction of support\n";
        return 1;
    }
    const auto motor = [](const std::string &params) {
        return "<actuator><general name='drive' joint='elbow' biastype='affine' " + params + "/></actuator>";
    };
    SceneBundle driven, identical;
    Load(driven, "0", "root", "", Arm(), motor(""));
    Load(identical, "0", "root", "", Arm(), motor(""));
    if (!identical.Transfer(driven.model, driven.data)) return 1;
    SceneBundle furnished;
    Load(furnished, "0", "root", "", Arm(), motor(""),
        "<body pos='2 0 .02'><freejoint name='item'/><geom size='.021'/></body>");
    if (furnished.Transfer(driven.model, driven.data) ||
        !furnished.Transfer(driven.model, driven.data, true) ||
        !driven.Transfer(furnished.model, furnished.data, true)) {
        std::cerr << "could not enter and leave a scene with a passive object resting on the floor\n";
        return 1;
    }
    for (const char *p : {"gear='2'", "gainprm='2'", "biasprm='0 2 0'", "ctrlrange='-1 1'"}) {
        SceneBundle changed;
        Load(changed, "0", "root", "", Arm(), motor(p));
        if (changed.Transfer(driven.model, driven.data)) {
            std::cerr << "accepted changed actuator: " << p << '\n';
            return 1;
        }
    }
    for (const char *p : {"damping='1'", "range='-15 15'", "armature='.1'"}) {
        SceneBundle changed;
        Load(changed, "0", "root", "", Arm(".3", ".2", ".04", p), motor(""));
        if (changed.Transfer(driven.model, driven.data)) {
            std::cerr << "accepted changed joint: " << p << '\n';
            return 1;
        }
    }
    return 0;
}
